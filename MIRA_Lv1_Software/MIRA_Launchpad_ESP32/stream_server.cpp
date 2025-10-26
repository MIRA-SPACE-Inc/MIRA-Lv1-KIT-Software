#include <Arduino.h>
#include "esp_http_server.h"
#include "esp_camera.h"

static httpd_handle_t stream_httpd = NULL;

static esp_err_t stream_handler(httpd_req_t *req)
{
  httpd_resp_set_type(req, "multipart/x-mixed-replace; boundary=frame");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  while (true)
  {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb)
      return ESP_FAIL;

    if (httpd_resp_sendstr_chunk(req, "\r\n--frame\r\n") != ESP_OK)
    {
      esp_camera_fb_return(fb);
      break;
    }

    char hdr[64];
    int n = snprintf(hdr, sizeof(hdr),
                     "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
    if (httpd_resp_send_chunk(req, hdr, n) != ESP_OK)
    {
      esp_camera_fb_return(fb);
      break;
    }

    esp_err_t r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (r != ESP_OK)
      break;

    if (httpd_resp_sendstr_chunk(req, "\r\n") != ESP_OK)
      break;

    vTaskDelay(pdMS_TO_TICKS(30)); // ~33fps
  }
  return ESP_OK;
}

void start_stream_server()
{
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 81;
  if (httpd_start(&stream_httpd, &cfg) == ESP_OK)
  {
    httpd_uri_t uri = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_handler,
        .user_ctx = NULL};
    httpd_register_uri_handler(stream_httpd, &uri);
  }
}
