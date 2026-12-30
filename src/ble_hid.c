#include "app_shared.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/task.h"
#include "host/ble_att.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"

static const ble_uuid16_t hid_service_uuid = BLE_UUID16_INIT(0x1812);
static const ble_uuid16_t hid_information_uuid = BLE_UUID16_INIT(0x2A4A);
static const ble_uuid16_t hid_report_map_uuid = BLE_UUID16_INIT(0x2A4B);
static const ble_uuid16_t hid_control_point_uuid = BLE_UUID16_INIT(0x2A4C);
static const ble_uuid16_t hid_report_uuid = BLE_UUID16_INIT(0x2A4D);
static const ble_uuid16_t hid_protocol_mode_uuid = BLE_UUID16_INIT(0x2A4E);
static const ble_uuid16_t hid_boot_input_uuid = BLE_UUID16_INIT(0x2A22);
static const ble_uuid16_t hid_boot_output_uuid = BLE_UUID16_INIT(0x2A32);
static const ble_uuid16_t hid_report_reference_uuid = BLE_UUID16_INIT(0x2908);

static const uint8_t hid_information[] = {0x11, 0x01, 0x00, 0x02};
static const uint8_t hid_report_map[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,
    0x85, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7,
    0x15, 0x00, 0x25, 0x01, 0x75, 0x01,
    0x95, 0x08, 0x81, 0x02, 0x95, 0x01,
    0x75, 0x08, 0x81, 0x03,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08,
    0x19, 0x01, 0x29, 0x05, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x03,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00,
    0x25, 0x65, 0x05, 0x07, 0x19, 0x00,
    0x29, 0x65, 0x81, 0x00, 0xC0
};
static uint8_t hid_input_report_reference[] = {0x01, 0x01};
static uint8_t hid_output_report_reference[] = {0x01, 0x02};

static uint16_t hid_report_handle;
static uint16_t hid_output_report_handle;
static uint16_t hid_boot_input_handle;
static uint16_t hid_boot_output_handle;
static uint16_t hid_report_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t hid_boot_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static bool hid_report_notify;
static bool hid_boot_notify;
static bool hid_initialized;
static bool hid_suspended;
static uint8_t hid_protocol_mode = 1;
static uint8_t last_report[8];
static uint8_t hid_output_report;
static uint8_t hid_boot_output_report;

QueueHandle_t ble_hid_key_queue;

static struct ble_gatt_dsc_def hid_input_report_descriptors[] = {
    {
        .uuid = &hid_report_reference_uuid.u,
        .att_flags = BLE_ATT_F_READ,
        .access_cb = ble_hid_gatt_access_cb,
        .arg = hid_input_report_reference,
    },
    {0}
};

static struct ble_gatt_dsc_def hid_output_report_descriptors[] = {
    {
        .uuid = &hid_report_reference_uuid.u,
        .att_flags = BLE_ATT_F_READ,
        .access_cb = ble_hid_gatt_access_cb,
        .arg = hid_output_report_reference,
    },
    {0}
};

static const struct ble_gatt_svc_def hid_gatt_service[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &hid_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &hid_information_uuid.u,
                .access_cb = ble_hid_gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
            },
            {
                .uuid = &hid_report_map_uuid.u,
                .access_cb = ble_hid_gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
            },
            {
                .uuid = &hid_control_point_uuid.u,
                .access_cb = ble_hid_gatt_access_cb,
                .flags = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC,
            },
            {
                .uuid = &hid_report_uuid.u,
                .access_cb = ble_hid_gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC |
                         BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC,
                .val_handle = &hid_report_handle,
                .descriptors = hid_input_report_descriptors,
            },
            {
                .uuid = &hid_report_uuid.u,
                .access_cb = ble_hid_gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC |
                         BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP |
                         BLE_GATT_CHR_F_WRITE_ENC,
                .val_handle = &hid_output_report_handle,
                .descriptors = hid_output_report_descriptors,
            },
            {
                .uuid = &hid_protocol_mode_uuid.u,
                .access_cb = ble_hid_gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC |
                         BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC,
            },
            {
                .uuid = &hid_boot_input_uuid.u,
                .access_cb = ble_hid_gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC |
                         BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC,
                .val_handle = &hid_boot_input_handle,
            },
            {
                .uuid = &hid_boot_output_uuid.u,
                .access_cb = ble_hid_gatt_access_cb,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC |
                         BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP |
                         BLE_GATT_CHR_F_WRITE_ENC,
                .val_handle = &hid_boot_output_handle,
            },
            {0}
        },
    },
    {0}
};

static esp_err_t hid_notify_key(uint8_t keycode, bool pressed)
{
    uint16_t conn_handle;
    uint16_t attr_handle;

    if (hid_suspended) {
        return ESP_ERR_INVALID_STATE;
    }

    if (hid_protocol_mode == 0) {
        conn_handle = hid_boot_conn_handle;
        attr_handle = hid_boot_input_handle;
        if (!hid_boot_notify) {
            return ESP_ERR_INVALID_STATE;
        }
    } else {
        conn_handle = hid_report_conn_handle;
        attr_handle = hid_report_handle;
        if (!hid_report_notify) {
            return ESP_ERR_INVALID_STATE;
        }
    }

    memset(last_report, 0, sizeof(last_report));
    if (pressed) {
        last_report[2] = keycode;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(last_report, sizeof(last_report));
    if (om == NULL) {
        return ESP_ERR_NO_MEM;
    }

    int rc = ble_gatts_notify_custom(conn_handle, attr_handle, om);
    if (rc != 0) {
        ESP_LOGW(TAG, "[BLE HID] Keyboard notification failed: rc=%d", rc);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t ble_hid_press_key(uint8_t keycode)
{
    if (!ble_hid_connected()) {
        ESP_LOGW(TAG, "[BLE HID] Keyboard is not subscribed");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = hid_notify_key(keycode, true);
    if (err != ESP_OK) {
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(50));
    return hid_notify_key(keycode, false);
}

static void ble_hid_key_task(void *arg)
{
    (void)arg;
    uint8_t keycode;

    while (true) {
        if (xQueueReceive(ble_hid_key_queue, &keycode, portMAX_DELAY) == pdTRUE) {
            esp_err_t err = ble_hid_press_key(keycode);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "[BLE HID] Key 0x%02X failed: %s",
                         keycode, esp_err_to_name(err));
            }
        }
    }
}

esp_err_t ble_hid_init(void)
{
    if (hid_initialized) {
        return ESP_OK;
    }

    ble_hid_key_queue = xQueueCreate(10, sizeof(uint8_t));
    if (ble_hid_key_queue == NULL) {
        ESP_LOGE(TAG, "[BLE HID] Key queue creation failed");
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(ble_hid_key_task, "ble_hid_key", 3072, NULL, 5, NULL) != pdPASS) {
        vQueueDelete(ble_hid_key_queue);
        ble_hid_key_queue = NULL;
        ESP_LOGE(TAG, "[BLE HID] Key task creation failed");
        return ESP_FAIL;
    }

    hid_initialized = true;
    ESP_LOGI(TAG, "[BLE HID] Keyboard initialized");
    return ESP_OK;
}

const struct ble_gatt_svc_def *ble_hid_gatt_service(void)
{
    return hid_gatt_service;
}

bool ble_hid_connected(void)
{
    return hid_initialized && !hid_suspended &&
           (hid_protocol_mode == 0 ? hid_boot_notify : hid_report_notify);
}

bool ble_hid_queue_key(uint8_t keycode)
{
    return ble_hid_key_queue != NULL &&
           xQueueSend(ble_hid_key_queue, &keycode, 0) == pdTRUE;
}

void ble_hid_on_subscribe(uint16_t conn_handle, uint16_t attr_handle, bool enabled)
{
    if (attr_handle == hid_report_handle) {
        hid_report_conn_handle = enabled ? conn_handle : BLE_HS_CONN_HANDLE_NONE;
        hid_report_notify = enabled;
    } else if (attr_handle == hid_boot_input_handle) {
        hid_boot_conn_handle = enabled ? conn_handle : BLE_HS_CONN_HANDLE_NONE;
        hid_boot_notify = enabled;
    }
}

void ble_hid_on_disconnect(uint16_t conn_handle)
{
    if (hid_report_conn_handle == conn_handle) {
        hid_report_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        hid_report_notify = false;
    }
    if (hid_boot_conn_handle == conn_handle) {
        hid_boot_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        hid_boot_notify = false;
    }
}

int ble_hid_gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_DSC &&
        ble_uuid_cmp(ctxt->dsc->uuid, &hid_report_reference_uuid.u) == 0) {
        return arg != NULL &&
                       os_mbuf_append(ctxt->om, arg, sizeof(hid_input_report_reference)) == 0
                   ? 0
                   : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        if (attr_handle == hid_output_report_handle) {
            return os_mbuf_append(ctxt->om, &hid_output_report,
                                  sizeof(hid_output_report)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (attr_handle == hid_boot_output_handle) {
            return os_mbuf_append(ctxt->om, &hid_boot_output_report,
                                  sizeof(hid_boot_output_report)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &hid_report_uuid.u) == 0 ||
            ble_uuid_cmp(ctxt->chr->uuid, &hid_boot_input_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, last_report, sizeof(last_report)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &hid_information_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, hid_information, sizeof(hid_information)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &hid_report_map_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, hid_report_map, sizeof(hid_report_map)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &hid_protocol_mode_uuid.u) == 0) {
            return os_mbuf_append(ctxt->om, &hid_protocol_mode,
                                  sizeof(hid_protocol_mode)) == 0
                       ? 0
                       : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t value;
        uint16_t value_len;
        int rc = ble_hs_mbuf_to_flat(ctxt->om, &value, sizeof(value), &value_len);
        if (rc != 0 || value_len != sizeof(value)) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        if (attr_handle == hid_output_report_handle) {
            hid_output_report = value;
            return 0;
        }
        if (attr_handle == hid_boot_output_handle) {
            hid_boot_output_report = value;
            return 0;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &hid_protocol_mode_uuid.u) == 0) {
            if (value > 1) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            hid_protocol_mode = value;
            return 0;
        }
        if (ble_uuid_cmp(ctxt->chr->uuid, &hid_control_point_uuid.u) == 0) {
            if (value > 1) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            hid_suspended = value == 0;
            return 0;
        }
    }

    return BLE_ATT_ERR_UNLIKELY;
}
