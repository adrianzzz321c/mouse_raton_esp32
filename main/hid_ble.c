/**
 * @file hid_ble.c
 * @brief Implementacion del modulo BLE HID Mouse (Bluedroid + tarea FreeRTOS).
 */

#include "hid_ble.h"
#include "esp_hidd_prf_api.h"
#include "hid_dev.h"

#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_defs.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_defs.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "freertos/task.h"

static const char *TAG = "HID_BLE";

#define ADV_CONFIG_FLAG       (1U << 0)
#define SCAN_RSP_CONFIG_FLAG  (1U << 1)

static uint16_t s_hid_conn_id = 0;
static volatile bool s_sec_conn = false;
static uint8_t s_adv_config_done = 0;
static QueueHandle_t s_q_reports = NULL;
static EventGroupHandle_t s_evg_sys = NULL;
static hid_ble_conn_cb_t s_conn_cb = NULL;

static uint8_t s_hidd_service_uuid128[] = {
    /* UUID de servicio HID 0x1812 en formato 128-bit LSB -> MSB */
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0x12, 0x18, 0x00, 0x00,
};

/* ADV principal (29 bytes <= 31 bytes): Flags + Appearance Mouse + UUID16 0x1812 + Nombre */
static esp_ble_adv_data_t s_hidd_adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = false,
    .min_interval = 0,
    .max_interval = 0,
    .appearance = 0x03C2,   /* HID Mouse */
    .manufacturer_len = 0,
    .p_manufacturer_data = NULL,
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = sizeof(s_hidd_service_uuid128),
    .p_service_uuid = s_hidd_service_uuid128,
    .flag = 0x06,
};

/* Scan Response: intervalo de conexion preferido y potencia TX */
static esp_ble_adv_data_t s_hidd_scan_rsp_data = {
    .set_scan_rsp = true,
    .include_name = false,
    .include_txpower = true,
    .min_interval = ESP_BLE_GAP_CONN_ITVL_MS(7.5),
    .max_interval = ESP_BLE_GAP_CONN_ITVL_MS(15),
    .appearance = 0,
    .manufacturer_len = 0,
    .p_manufacturer_data = NULL,
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = 0,
    .p_service_uuid = NULL,
    .flag = 0,
};

static esp_ble_adv_params_t s_hidd_adv_params = {
    .adv_int_min        = ESP_BLE_GAP_ADV_ITVL_MS(20),
    .adv_int_max        = ESP_BLE_GAP_ADV_ITVL_MS(30),
    .adv_type           = ADV_TYPE_IND,
    .own_addr_type      = BLE_ADDR_TYPE_PUBLIC,
    .channel_map        = ADV_CHNL_ALL,
    .adv_filter_policy  = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static void notify_connection_state(bool connected)
{
    s_sec_conn = connected;
    if (s_evg_sys != NULL) {
        if (connected) {
            xEventGroupSetBits(s_evg_sys, SYS_BIT_BLE_CONNECTED);
        } else {
            xEventGroupClearBits(s_evg_sys, SYS_BIT_BLE_CONNECTED);
        }
    }
    if (s_conn_cb != NULL) {
        s_conn_cb(connected);
    }
}

static void hidd_event_callback(esp_hidd_cb_event_t event, esp_hidd_cb_param_t *param)
{
    switch (event) {
        case ESP_HIDD_EVENT_REG_FINISH:
            if (param->init_finish.state == ESP_HIDD_INIT_OK) {
                esp_ble_gap_set_device_name(HID_BLE_DEVICE_NAME);
                s_adv_config_done = ADV_CONFIG_FLAG | SCAN_RSP_CONFIG_FLAG;
                esp_ble_gap_config_adv_data(&s_hidd_adv_data);
                esp_ble_gap_config_adv_data(&s_hidd_scan_rsp_data);
            }
            break;

        case ESP_HIDD_EVENT_BLE_CONNECT:
            ESP_LOGI(TAG, "BLE conectado (conn_id=%u)", param->connect.conn_id);
            s_hid_conn_id = param->connect.conn_id;
            break;

        case ESP_HIDD_EVENT_BLE_DISCONNECT:
            ESP_LOGW(TAG, "BLE desconectado. Reiniciando advertising...");
            notify_connection_state(false);
            esp_ble_gap_start_advertising(&s_hidd_adv_params);
            break;

        default:
            break;
    }
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
        case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
            s_adv_config_done &= (~ADV_CONFIG_FLAG);
            if (s_adv_config_done == 0) {
                ESP_LOGI(TAG, "Anunciando por Bluetooth como \"%s\"...", HID_BLE_DEVICE_NAME);
                esp_ble_gap_start_advertising(&s_hidd_adv_params);
            }
            break;

        case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
            s_adv_config_done &= (~SCAN_RSP_CONFIG_FLAG);
            if (s_adv_config_done == 0) {
                ESP_LOGI(TAG, "Anunciando por Bluetooth como \"%s\"...", HID_BLE_DEVICE_NAME);
                esp_ble_gap_start_advertising(&s_hidd_adv_params);
            }
            break;

        case ESP_GAP_BLE_SEC_REQ_EVT:
            esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
            break;

        case ESP_GAP_BLE_AUTH_CMPL_EVT:
            if (param->ble_security.auth_cmpl.success) {
                ESP_LOGI(TAG, "Conexion BLE segura establecida.");
                notify_connection_state(true);
            } else {
                ESP_LOGE(TAG, "Fallo de emparejamiento BLE (motivo=0x%x)",
                         param->ble_security.auth_cmpl.fail_reason);
                notify_connection_state(false);
            }
            break;

        default:
            break;
    }
}

static void task_hid_ble(void *pvParameters)
{
    (void)pvParameters;
    hid_mouse_report_t rpt;

    while (1) {
        if (xQueueReceive(s_q_reports, &rpt, portMAX_DELAY) == pdTRUE) {
            if (s_sec_conn) {
                esp_hidd_send_mouse_value(s_hid_conn_id, rpt.buttons, rpt.dx, rpt.dy);
            }
        }
    }
}

esp_err_t hid_ble_init(QueueHandle_t q_reports, EventGroupHandle_t evg_sys, hid_ble_conn_cb_t conn_cb)
{
    if (q_reports == NULL || evg_sys == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_q_reports = q_reports;
    s_evg_sys = evg_sys;
    s_conn_cb = conn_cb;

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) return ret;

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    if ((ret = esp_bt_controller_init(&bt_cfg)) != ESP_OK) {
        ESP_LOGE(TAG, "Error inicializando controlador BT: %s", esp_err_to_name(ret));
        return ret;
    }
    if ((ret = esp_bt_controller_enable(ESP_BT_MODE_BLE)) != ESP_OK) {
        ESP_LOGE(TAG, "Error habilitando BLE: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    if ((ret = esp_bluedroid_init_with_cfg(&bluedroid_cfg)) != ESP_OK) {
        ESP_LOGE(TAG, "Error inicializando Bluedroid: %s", esp_err_to_name(ret));
        return ret;
    }
    if ((ret = esp_bluedroid_enable()) != ESP_OK) {
        ESP_LOGE(TAG, "Error habilitando Bluedroid: %s", esp_err_to_name(ret));
        return ret;
    }
    if ((ret = esp_hidd_profile_init()) != ESP_OK) {
        ESP_LOGE(TAG, "Error inicializando perfil HID: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_ble_gap_register_callback(gap_event_handler);
    esp_hidd_register_callbacks(hidd_event_callback);

    /* Seguridad Just Works + Bonding (compatible con Windows 10/11 sin PIN) */
    esp_ble_auth_req_t auth_req = ESP_LE_AUTH_BOND;
    esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;
    uint8_t key_size = 16;
    uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    uint8_t rsp_key  = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;

    esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(uint8_t));

    return ESP_OK;
}

bool hid_ble_is_connected(void)
{
    return s_sec_conn;
}

bool hid_ble_send_report(uint8_t buttons, int8_t dx, int8_t dy)
{
    if (s_q_reports == NULL || !s_sec_conn) {
        return false;
    }
    hid_mouse_report_t rpt = {
        .buttons = buttons,
        .dx = dx,
        .dy = dy,
    };
    return (xQueueSend(s_q_reports, &rpt, 0) == pdTRUE);
}

BaseType_t hid_ble_start_task(void)
{
    return xTaskCreate(task_hid_ble, "task_hid_ble", 3072, NULL, 5, NULL);
}
