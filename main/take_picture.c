/**
 * ESP32-CAM: Take picture + Stream MJPEG over HTTP
 *
 * Startup sequence:
 *   1. Camera init  (ae_level = -1)
 *   2. Warm-up 2 s  — flush frames, sensor settles at low exposure
 *   3. ae_level → 2 — bump to target level
 *   4. Warm-up 2 s  — flush frames, sensor settles again
 *   5. WiFi connect
 *   6. HTTP servers start  (port 80: UI + control, port 81: MJPEG stream)
 *
 * Stream URL  : http://<IP>:81/stream
 * Control URL : http://<IP>/control?var=<param>&val=<value>
 */

#include "sdkconfig.h"

#include <string.h>
#include <esp_log.h>
#include <esp_system.h>
#include <nvs_flash.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_camera.h"
#include "index_html.h"

#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
#include "esp_camera_af.h"
#endif

// ===================== BOARD PIN CONFIG =====================
#define BOARD_ESP32S3_WROOM_1 1
#include "camera_pinout.h"

// ===================== WiFi CONFIG ==========================
#define WIFI_SSID      "TOMOTA"
#define WIFI_PASSWORD  "Tomota123"

// ===================== STATIC IP CONFIG =====================
#define STATIC_IP      "192.168.10.254"
#define STATIC_GATEWAY "192.168.10.1"
#define STATIC_NETMASK "255.255.255.0"

// ===================== STREAM CONFIG ========================
#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY =
    "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART =
    "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static const char *TAG = "esp32cam";

// ===================== WARM-UP DURATION =====================
#define WARMUP_PHASE1_MS  2000   // ae_level = -1
#define WARMUP_PHASE2_MS  2000   // ae_level = +2

// ============================================================
//  Camera config
// ============================================================
static camera_config_t camera_config = {
    .pin_pwdn     = CAM_PIN_PWDN,
    .pin_reset    = CAM_PIN_RESET,
    .pin_xclk     = CAM_PIN_XCLK,
    .pin_sccb_sda = CAM_PIN_SIOD,
    .pin_sccb_scl = CAM_PIN_SIOC,

    .pin_d7 = CAM_PIN_D7,
    .pin_d6 = CAM_PIN_D6,
    .pin_d5 = CAM_PIN_D5,
    .pin_d4 = CAM_PIN_D4,
    .pin_d3 = CAM_PIN_D3,
    .pin_d2 = CAM_PIN_D2,
    .pin_d1 = CAM_PIN_D1,
    .pin_d0 = CAM_PIN_D0,

    .pin_vsync = CAM_PIN_VSYNC,
    .pin_href  = CAM_PIN_HREF,
    .pin_pclk  = CAM_PIN_PCLK,

    .xclk_freq_hz = 10000000,
    .ledc_timer   = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,
    .frame_size   = FRAMESIZE_SXGA,
    .jpeg_quality = 12,             // 0-63 — thấp hơn = chất lượng cao hơn
    .fb_count     = 2,
    .fb_location  = CAMERA_FB_IN_PSRAM,
    .grab_mode    = CAMERA_GRAB_LATEST,
};

// ============================================================
//  Camera Init  (ae_level bắt đầu ở -1)
// ============================================================
static esp_err_t init_camera(void)
{
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: 0x%x", err);
        return err;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_brightness(s,  0);    // -2 → 2
        s->set_contrast(s,    0);    // -2 → 2
        s->set_saturation(s,  0);    // -2 → 2

        s->set_whitebal(s,    1);    // auto white balance
        s->set_awb_gain(s,    1);    // AWB gain
        s->set_wb_mode(s,     0);    // 0=auto

        s->set_exposure_ctrl(s, 1);  // auto exposure
        s->set_aec2(s,        1);    // AEC DSP
        s->set_ae_level(s,   -1);   // << phase 1: giảm exposure để tránh over

        s->set_gain_ctrl(s,   1);    // auto gain
        s->set_agc_gain(s,    0);    // 0-30

        s->set_bpc(s,         1);    // black pixel correction
        s->set_wpc(s,         1);    // white pixel correction
        s->set_raw_gma(s,     1);    // gamma correction
        s->set_lenc(s,        1);    // lens correction

        s->set_colorbar(s,    0);    // tắt test pattern
    }

    ESP_LOGI(TAG, "Camera init OK  (ae_level = -1)");
    return ESP_OK;
}

// ============================================================
//  Autofocus (nếu được hỗ trợ)
// ============================================================
#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
static void maybe_init_autofocus(void)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) { ESP_LOGW(TAG, "AF: no sensor handle"); return; }

    if (!esp_camera_af_is_supported(s)) {
        ESP_LOGI(TAG, "AF: not supported by this sensor");
        return;
    }

    esp_camera_af_config_t af_cfg = {
        .mode       = ESP_CAMERA_AF_MODE_AUTO,
        .timeout_ms = CONFIG_CAMERA_AF_DEFAULT_TIMEOUT_MS,
    };

    if (esp_camera_af_init(s, &af_cfg) != ESP_OK) {
        ESP_LOGW(TAG, "AF init failed");
        return;
    }
    ESP_LOGI(TAG, "AF initialized (AUTO mode)");
}
#endif

// ============================================================
//  Camera Warm-up  — flush frames liên tục trong duration_ms
//  Giúp AEC/AWB hội tụ nhanh hơn so với vTaskDelay đơn thuần
// ============================================================
static void camera_warmup(const char *phase_name, uint32_t duration_ms)
{
    ESP_LOGI(TAG, "Warm-up [%s]: flushing frames for %" PRIu32 " ms ...", phase_name, duration_ms);

    TickType_t start   = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(duration_ms);
    int        count   = 0;

    while ((xTaskGetTickCount() - start) < timeout) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) {
            esp_camera_fb_return(fb);
            count++;
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    ESP_LOGI(TAG, "Warm-up [%s] done — flushed %d frames", phase_name, count);
}

// ============================================================
//  HTTP Stream Handler  GET :81/stream
// ============================================================
static esp_err_t stream_handler(httpd_req_t *req)
{
    camera_fb_t *fb  = NULL;
    esp_err_t    res = ESP_OK;
    char         part_buf[64];

    res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) return res;

    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "X-Framerate", "30");

    ESP_LOGI(TAG, "Stream client connected");

    while (true) {
        fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "Camera capture failed");
            res = ESP_FAIL;
            break;
        }

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));

        if (res == ESP_OK) {
            size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, fb->len);
            res = httpd_resp_send_chunk(req, part_buf, hlen);
        }

        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }

        esp_camera_fb_return(fb);

        if (res != ESP_OK) {
            ESP_LOGW(TAG, "Stream client disconnected");
            break;
        }
    }

    return res;
}

// ============================================================
//  Index Handler  GET /
// ============================================================
static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Content-Encoding", "identity");
    return httpd_resp_send(req, INDEX_HTML, INDEX_HTML_LEN);
}

// ============================================================
//  Control Handler  GET /control?var=<param>&val=<value>
// ============================================================
static esp_err_t control_handler(httpd_req_t *req)
{
    char buf[64];
    char var[32]     = {0};
    char val_str[8]  = {0};

    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) != ESP_OK) goto bad;
    if (httpd_query_key_value(buf, "var", var,     sizeof(var))     != ESP_OK) goto bad;
    if (httpd_query_key_value(buf, "val", val_str, sizeof(val_str)) != ESP_OK) goto bad;

    int val = atoi(val_str);
    sensor_t *s = esp_camera_sensor_get();
    if (!s) goto bad;

    int res = -1;
    if      (!strcmp(var, "brightness"))    res = s->set_brightness(s, val);
    else if (!strcmp(var, "contrast"))      res = s->set_contrast(s, val);
    else if (!strcmp(var, "saturation"))    res = s->set_saturation(s, val);
    else if (!strcmp(var, "sharpness"))     res = s->set_sharpness(s, val);
    else if (!strcmp(var, "ae_level"))      res = s->set_ae_level(s, val);
    else if (!strcmp(var, "aec_value"))     res = s->set_aec_value(s, val);
    else if (!strcmp(var, "agc_gain"))      res = s->set_agc_gain(s, val);
    else if (!strcmp(var, "wb_mode"))       res = s->set_wb_mode(s, val);
    else if (!strcmp(var, "exposure_ctrl")) res = s->set_exposure_ctrl(s, val);
    else if (!strcmp(var, "aec2"))          res = s->set_aec2(s, val);
    else if (!strcmp(var, "gain_ctrl"))     res = s->set_gain_ctrl(s, val);
    else if (!strcmp(var, "whitebal"))      res = s->set_whitebal(s, val);
    else if (!strcmp(var, "awb_gain"))      res = s->set_awb_gain(s, val);
    else if (!strcmp(var, "bpc"))           res = s->set_bpc(s, val);
    else if (!strcmp(var, "wpc"))           res = s->set_wpc(s, val);
    else if (!strcmp(var, "raw_gma"))       res = s->set_raw_gma(s, val);
    else if (!strcmp(var, "lenc"))          res = s->set_lenc(s, val);
    else if (!strcmp(var, "hmirror"))       res = s->set_hmirror(s, val);
    else if (!strcmp(var, "vflip"))         res = s->set_vflip(s, val);
    else if (!strcmp(var, "colorbar"))      res = s->set_colorbar(s, val);
    else if (!strcmp(var, "jpeg_quality")) {
        camera_config.jpeg_quality = val;
        res = 0;
    }

    ESP_LOGI(TAG, "Control: %s = %d  (%s)", var, val, res == 0 ? "OK" : "FAIL");

    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    if (res == 0) {
        httpd_resp_sendstr(req, "OK");
    } else {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_sendstr(req, "FAIL");
    }
    return ESP_OK;

bad:
    httpd_resp_set_status(req, "400 Bad Request");
    httpd_resp_sendstr(req, "Bad query");
    return ESP_OK;
}

// ============================================================
//  HTTP Servers
//    Port 80 : index page + /control
//    Port 81 : MJPEG stream  (dedicated — không block port 80)
// ============================================================
static void start_servers(void)
{
    // ── Port 80 ─────────────────────────────────────────────
    {
        httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
        cfg.server_port      = 80;
        cfg.ctrl_port        = 32768;
        cfg.max_uri_handlers = 8;
        cfg.lru_purge_enable = true;

        httpd_uri_t index_uri = {
            .uri     = "/",
            .method  = HTTP_GET,
            .handler = index_handler,
        };
        httpd_uri_t control_uri = {
            .uri     = "/control",
            .method  = HTTP_GET,
            .handler = control_handler,
        };

        httpd_handle_t srv80 = NULL;
        if (httpd_start(&srv80, &cfg) == ESP_OK) {
            httpd_register_uri_handler(srv80, &index_uri);
            httpd_register_uri_handler(srv80, &control_uri);
            ESP_LOGI(TAG, "Web UI  : http://%s/",        STATIC_IP);
            ESP_LOGI(TAG, "Control : http://%s/control", STATIC_IP);
        }
    }

    // ── Port 81 ─────────────────────────────────────────────
    {
        httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
        cfg.server_port      = 81;
        cfg.ctrl_port        = 32769;
        cfg.max_uri_handlers = 2;

        httpd_uri_t stream_uri = {
            .uri     = "/stream",
            .method  = HTTP_GET,
            .handler = stream_handler,
        };

        httpd_handle_t srv81 = NULL;
        if (httpd_start(&srv81, &cfg) == ESP_OK) {
            httpd_register_uri_handler(srv81, &stream_uri);
            ESP_LOGI(TAG, "Stream  : http://%s:81/stream", STATIC_IP);
        }
    }
}

// ============================================================
//  WiFi
// ============================================================
static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT  BIT0
#define WIFI_FAIL_BIT       BIT1
#define WIFI_MAX_RETRY      10

static int s_retry_num = 0;

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();

    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < WIFI_MAX_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "Retrying WiFi... (%d/%d)", s_retry_num, WIFI_MAX_RETRY);
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
            ESP_LOGE(TAG, "WiFi connection failed");
        }

    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static esp_err_t wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();

    // Static IP — tắt DHCP client
    ESP_ERROR_CHECK(esp_netif_dhcpc_stop(netif));

    esp_netif_ip_info_t ip_info = {};
    ESP_ERROR_CHECK(esp_netif_str_to_ip4(STATIC_IP,      &ip_info.ip));
    ESP_ERROR_CHECK(esp_netif_str_to_ip4(STATIC_GATEWAY, &ip_info.gw));
    ESP_ERROR_CHECK(esp_netif_str_to_ip4(STATIC_NETMASK, &ip_info.netmask));
    ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &ip_info));
    ESP_LOGI(TAG, "Static IP: %s", STATIC_IP);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t inst_any_id;
    esp_event_handler_instance_t inst_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID,    &wifi_event_handler, NULL, &inst_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT,   IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &inst_got_ip));

    wifi_config_t wifi_cfg = {
        .sta = {
            .ssid             = WIFI_SSID,
            .password         = WIFI_PASSWORD,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE, pdFALSE,
        portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "WiFi connected: %s", WIFI_SSID);
        return ESP_OK;
    }

    ESP_LOGE(TAG, "Failed to connect to WiFi: %s", WIFI_SSID);
    return ESP_FAIL;
}

// ============================================================
//  app_main
// ============================================================
void app_main(void)
{
#if ESP_CAMERA_SUPPORTED

    // 1. NVS (WiFi cần)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // 2. Khởi động camera  (ae_level = -1)
    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "Aborting: camera init failed");
        return;
    }

#if defined(CONFIG_CAMERA_AF_SUPPORT) && CONFIG_CAMERA_AF_SUPPORT
    maybe_init_autofocus();
#endif

    // 3. Warm-up phase 1: 2 giây ở ae_level = -1
    camera_warmup("phase1 ae=-1", WARMUP_PHASE1_MS);

    // 4. Tăng ae_level lên 2
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_ae_level(s, 2);
        ESP_LOGI(TAG, "ae_level → 2");
    }

    // 5. Warm-up phase 2: 2 giây ở ae_level = +2
    camera_warmup("phase2 ae=+2", WARMUP_PHASE2_MS);
    ESP_LOGI(TAG, "Sensor stabilized — starting network");

    // 6. Kết nối WiFi
    if (wifi_init_sta() != ESP_OK) {
        ESP_LOGE(TAG, "Aborting: WiFi init failed");
        return;
    }

    // 7. Khởi động HTTP servers
    start_servers();

    // 8. Log frame size mỗi 5 giây (xoá nếu không cần)
    while (1) {
        camera_fb_t *pic = esp_camera_fb_get();
        if (pic) {
            ESP_LOGI(TAG, "Frame size: %zu bytes", pic->len);
            esp_camera_fb_return(pic);
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }

#else
    ESP_LOGE(TAG, "Camera support is not available for this chip");
#endif
}