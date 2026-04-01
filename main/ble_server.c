#include "ble_server.h"

#include <string.h>
#include <assert.h>
#include "esp_log.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* NimBLE */
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "ble_server";

/* ── Custom 128-bit UUIDs ─────────────────────────────────────────────────── */
/* Service: "ESP32 Camera Stream"
 * Char  : JPEG data (notify) */
static const ble_uuid128_t s_svc_uuid =
    BLE_UUID128_INIT(0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00,
                     0x80, 0x00, 0x00, 0x80, 0x5f, 0x9b, 0x34, 0xfb);

static const ble_uuid128_t s_jpeg_chr_uuid =
    BLE_UUID128_INIT(0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00,
                     0x80, 0x00, 0x00, 0x80, 0x5f, 0x9b, 0x34, 0xfb);

static int gap_event(struct ble_gap_event *event, void *arg);

/* ── Runtime state ────────────────────────────────────────────────────────── */
static uint16_t s_conn_handle      = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_jpeg_chr_handle  = 0;
static bool     s_subscribed       = false;
static uint8_t  s_addr_type        = 0;

#define DEVICE_NAME  "ESP32-CAM"

/* ── GATT access callback (notify-only char needs no read handler) ─────────── */
static int jpeg_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    /* Client will not read this characteristic directly; notifications only. */
    return BLE_ATT_ERR_READ_NOT_PERMITTED;
}

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid       = &s_jpeg_chr_uuid.u,
                .access_cb  = jpeg_chr_access,
                .val_handle = &s_jpeg_chr_handle,
                .flags      = BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 }, /* end of characteristics */
        },
    },
    { 0 }, /* end of services */
};

/* ── Advertising ──────────────────────────────────────────────────────────── */
static void start_advertising(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags           = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name            = (uint8_t *)DEVICE_NAME;
    fields.name_len        = strlen(DEVICE_NAME);
    fields.name_is_complete = 1;
    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl      = BLE_HS_ADV_TX_PWR_LVL_AUTO;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv set fields failed: %d", rc);
        return;
    }

    struct ble_gap_adv_params adv_params = {0};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv start failed: %d", rc);
    } else {
        ESP_LOGI(TAG, "Advertising as \"%s\"", DEVICE_NAME);
    }
}

/* ── GAP event handler ────────────────────────────────────────────────────── */
static int gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "Connected, conn_handle=%d", s_conn_handle);
            /* Request larger MTU immediately after connection. */
            ble_att_set_preferred_mtu(512);
            ble_gattc_exchange_mtu(s_conn_handle, NULL, NULL);
        } else {
            ESP_LOGW(TAG, "Connection failed (status=%d), resuming advertising",
                     event->connect.status);
            start_advertising();
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Disconnected (reason=0x%02x)", event->disconnect.reason);
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_subscribed  = false;
        start_advertising();
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_jpeg_chr_handle) {
            s_subscribed = (event->subscribe.cur_notify != 0);
            ESP_LOGI(TAG, "JPEG notifications %s",
                     s_subscribed ? "ENABLED" : "DISABLED");
        }
        break;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU updated: conn=%d mtu=%d",
                 event->mtu.conn_handle, event->mtu.value);
        break;

    default:
        break;
    }
    return 0;
}

/* Called once NimBLE host is synchronised with controller. */
static void on_sync(void)
{
    int rc = ble_hs_id_infer_auto(0, &s_addr_type);
    assert(rc == 0);

    uint8_t addr[6] = {0};
    ble_hs_id_copy_addr(s_addr_type, addr, NULL);
    ESP_LOGI(TAG, "BLE address: %02x:%02x:%02x:%02x:%02x:%02x",
             addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);

    start_advertising();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "BLE host reset (reason=%d)", reason);
    s_subscribed = false;
}

static void nimble_host_task(void *arg)
{
    nimble_port_run(); /* blocks until nimble_port_stop() */
    nimble_port_freertos_deinit();
}

/* ── Public API ───────────────────────────────────────────────────────────── */

esp_err_t ble_server_init(void)
{
    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ble_hs_cfg.sync_cb  = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    /* Also register the gap event handler here so we catch connect/subscribe. */
    ble_hs_cfg.gatts_register_cb = NULL; /* optional */

    ble_svc_gap_init();
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) { return ESP_FAIL; }
    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) { return ESP_FAIL; }

    rc = ble_svc_gap_device_name_set(DEVICE_NAME);
    assert(rc == 0);

    nimble_port_freertos_init(nimble_host_task);

    ESP_LOGI(TAG, "NimBLE stack initialised");
    return ESP_OK;
}

bool ble_server_is_subscribed(void)
{
    return s_subscribed && (s_conn_handle != BLE_HS_CONN_HANDLE_NONE);
}

/* ── JPEG notification sender ─────────────────────────────────────────────── */

/*
 * Packet header layout (6 bytes, little-endian):
 *   [0..1] frame_id       – wraps at 0xFFFF
 *   [2..3] chunk_idx      – 0-based
 *   [4..5] total_chunks   – total number of chunks in this frame
 *   [6..]  JPEG payload
 */
#define CHUNK_HDR_LEN  6

esp_err_t ble_server_send_jpeg(const uint8_t *data, size_t len, uint16_t frame_id)
{
    if (!ble_server_is_subscribed()) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Determine payload bytes per notification. */
    uint16_t mtu        = ble_att_mtu(s_conn_handle);
    uint16_t chunk_data = mtu - 3 /* ATT header */ - CHUNK_HDR_LEN;
    if (chunk_data == 0 || mtu < (3 + CHUNK_HDR_LEN + 1)) {
        ESP_LOGW(TAG, "MTU too small (%d), cannot send", mtu);
        return ESP_ERR_INVALID_SIZE;
    }

    uint16_t total_chunks = (uint16_t)((len + chunk_data - 1) / chunk_data);
    ESP_LOGI(TAG, "Sending JPEG frame %u: %zu bytes, %u chunks (MTU=%u, chunk_data=%u)",
             frame_id, len, total_chunks, mtu, chunk_data);

    size_t offset = 0;
    for (uint16_t idx = 0; idx < total_chunks; idx++) {
        size_t payload = len - offset;
        if (payload > chunk_data) { payload = chunk_data; }

        /* Build a flat buffer: header + payload. */
        uint8_t buf[CHUNK_HDR_LEN + 512]; /* 512 > max realistic chunk_data */
        buf[0] = (uint8_t)(frame_id & 0xFF);
        buf[1] = (uint8_t)(frame_id >> 8);
        buf[2] = (uint8_t)(idx & 0xFF);
        buf[3] = (uint8_t)(idx >> 8);
        buf[4] = (uint8_t)(total_chunks & 0xFF);
        buf[5] = (uint8_t)(total_chunks >> 8);
        memcpy(buf + CHUNK_HDR_LEN, data + offset, payload);

        /* Allocate mbuf – retry with backoff if the pool is temporarily dry. */
        struct os_mbuf *om = NULL;
        for (int alloc_try = 0; alloc_try < 20 && !om; alloc_try++) {
            om = ble_hs_mbuf_from_flat(buf, CHUNK_HDR_LEN + payload);
            if (!om) { vTaskDelay(pdMS_TO_TICKS(10)); }
        }
        if (!om) {
            ESP_LOGE(TAG, "mbuf alloc failed at chunk %u (pool exhausted)", idx);
            return ESP_ERR_NO_MEM;
        }

        int rc;
        /* Retry on busy – the NimBLE TX queue can fill up at high rates. */
        do {
            rc = ble_gatts_notify_custom(s_conn_handle, s_jpeg_chr_handle, om);
            if (rc == BLE_HS_EBUSY || rc == BLE_HS_ENOMEM) {
                vTaskDelay(pdMS_TO_TICKS(10));
                om = ble_hs_mbuf_from_flat(buf, CHUNK_HDR_LEN + payload);
                if (!om) { return ESP_ERR_NO_MEM; }
            }
        } while (rc == BLE_HS_EBUSY || rc == BLE_HS_ENOMEM);

        if (rc != 0) {
            ESP_LOGE(TAG, "notify failed at chunk %u: rc=%d", idx, rc);
            return ESP_FAIL;
        }

        offset += payload;

        /* Yield every 4 chunks to let the BLE stack drain its TX queue. */
        if ((idx & 0x03) == 0x03) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    ESP_LOGI(TAG, "Frame %u sent (%u chunks)", frame_id, total_chunks);
    return ESP_OK;
}
