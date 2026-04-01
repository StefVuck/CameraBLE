#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "driver/jpeg_encode.h"

#include "camera.h"
#include "ble_server.h"

static const char *TAG = "cam_ble";

/* ── JPEG encoder constants ───────────────────────────────────────────────── */
#define CAM_H_RES           800
#define CAM_V_RES           640
/* Quality 95 at 800×640 RGB565 typically produces 200–600 KB.
 * Allocate 800 KB to be safe. */
#define JPEG_OUT_BUF_KB     800
#define JPEG_QUALITY        95

/* ── Target frame rate ────────────────────────────────────────────────────── */
#define TARGET_FRAME_MS     3000

void app_main(void)
{
    /* ── NVS (required by NimBLE for calibration data) ──────────────────── */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* ── BLE (start early so it's advertising while camera inits) ────────── */
    ESP_ERROR_CHECK(ble_server_init());
    ESP_LOGI(TAG, "BLE server started");

    /* Give NimBLE a moment to sync and begin advertising. */
    vTaskDelay(pdMS_TO_TICKS(500));

    /* ── Camera pipeline ─────────────────────────────────────────────────── */
    ESP_ERROR_CHECK(camera_init());

    /* ── JPEG encoder ────────────────────────────────────────────────────── */
    jpeg_encode_engine_cfg_t enc_eng_cfg = {
        .timeout_ms = 2000, /* generous; 800×640 encodes in <100 ms in HW */
    };
    jpeg_encoder_handle_t jpeg_enc = NULL;
    ESP_ERROR_CHECK(jpeg_new_encoder_engine(&enc_eng_cfg, &jpeg_enc));

    /* Allocate JPEG output buffer using the driver's helper (ensures correct
     * alignment and memory type for the HW encoder). */
    jpeg_encode_memory_alloc_cfg_t jpeg_mem_cfg = {
        .buffer_direction = JPEG_ENC_ALLOC_OUTPUT_BUFFER,
    };
    size_t jpeg_buf_alloc_size = 0;
    uint8_t *jpeg_buf = jpeg_alloc_encoder_mem(
                            JPEG_OUT_BUF_KB * 1024, &jpeg_mem_cfg,
                            &jpeg_buf_alloc_size);
    if (!jpeg_buf) {
        ESP_LOGE(TAG, "Failed to allocate JPEG output buffer");
        return;
    }
    ESP_LOGI(TAG, "JPEG encoder ready (out buf %zu bytes, quality=%d)",
             jpeg_buf_alloc_size, JPEG_QUALITY);

    /* ── Main capture / encode / transmit loop ───────────────────────────── */
    uint16_t frame_id    = 0;
    TickType_t last_tick = xTaskGetTickCount();

    while (1) {
        /* Wait until TARGET_FRAME_MS has elapsed since the last frame. */
        TickType_t elapsed = xTaskGetTickCount() - last_tick;
        if (elapsed < pdMS_TO_TICKS(TARGET_FRAME_MS)) {
            vTaskDelay(pdMS_TO_TICKS(TARGET_FRAME_MS) - elapsed);
        }
        last_tick = xTaskGetTickCount();

        /* ── Capture ─────────────────────────────────────────────────────── */
        const uint8_t *frame_buf = NULL;
        size_t         frame_size = 0;
        ret = camera_capture_frame(&frame_buf, &frame_size);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Capture error: %s", esp_err_to_name(ret));
            continue;
        }

        /* ── JPEG encode ─────────────────────────────────────────────────── */
        jpeg_encode_cfg_t enc_cfg = {
            .src_type      = JPEG_ENCODE_IN_FORMAT_RGB565,
            .sub_sample    = JPEG_DOWN_SAMPLING_YUV420,
            .image_quality = JPEG_QUALITY,
            .width         = CAM_H_RES,
            .height        = CAM_V_RES,
        };
        uint32_t jpeg_out_size = 0;
        ret = jpeg_encoder_process(jpeg_enc, &enc_cfg,
                                   frame_buf, (uint32_t)frame_size,
                                   jpeg_buf,  (uint32_t)jpeg_buf_alloc_size,
                                   &jpeg_out_size);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "JPEG encode error: %s", esp_err_to_name(ret));
            continue;
        }
        ESP_LOGI(TAG, "Frame %u encoded: %lu bytes", frame_id, (unsigned long)jpeg_out_size);

        /* ── BLE transmit ────────────────────────────────────────────────── */
        if (ble_server_is_subscribed()) {
            ret = ble_server_send_jpeg(jpeg_buf, jpeg_out_size, frame_id);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "BLE send failed: %s", esp_err_to_name(ret));
            }
        } else {
            ESP_LOGD(TAG, "No subscriber – frame %u dropped", frame_id);
        }

        frame_id++;
    }

    /* Unreachable, but clean up if ever reached. */
    jpeg_del_encoder_engine(jpeg_enc);
}
