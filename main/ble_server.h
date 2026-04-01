#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Initialise the NimBLE stack and register the camera GATT service.
 * Call once before any other ble_* functions.
 */
esp_err_t ble_server_init(void);

/**
 * Returns true when a central is connected and has subscribed (enabled
 * notifications) on the JPEG data characteristic.
 */
bool ble_server_is_subscribed(void);

/**
 * Send a complete JPEG image over BLE notifications.
 *
 * The image is split into chunks that fit within the negotiated ATT MTU.
 * Each chunk carries a 6-byte header so the receiver can reassemble:
 *
 *   [frame_id  : uint16 LE]
 *   [chunk_idx : uint16 LE]
 *   [total_chunks : uint16 LE]
 *   [jpeg data ...]
 *
 * @param data      Pointer to JPEG buffer.
 * @param len       JPEG buffer length in bytes.
 * @param frame_id  Monotonically increasing frame identifier.
 *
 * Returns ESP_OK when all chunks have been queued, or an error code.
 */
esp_err_t ble_server_send_jpeg(const uint8_t *data, size_t len, uint16_t frame_id);

#ifdef __cplusplus
}
#endif
