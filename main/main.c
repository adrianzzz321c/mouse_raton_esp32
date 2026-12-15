/**
 * @file main.c
 * @brief Punto de entrada del Air Mouse BLE HID modular con FreeRTOS y FSM explicita.
 *
 * Arquitectura modular:
 *  - `mpu6500`       : Driver I2C propio del sensor inercial MPU-6500 (ESP-IDF v6.1)
 *  - `botones`       : Lectura periodica (100 Hz), antirrebote y gestos de los 3 pulsadores
 *  - `procesamiento` : Desacoplamiento 2D (+10.8 deg), EMA, zona muerta, estabilizador y Auto-Zero
 *  - `hid_ble`       : Transporte BLE HID Mouse sobre Bluedroid con tarea dedicada
 *  - `app_fsm`       : Maquina de estados (INICIO -> CALIBRACION -> ESPERA_CONEXION ->
 *                      ACTIVO <-> ESTABILIZADO + ERROR) y adquisicion periodica IMU (50 Hz)
 */

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_log.h"

#include "hid_ble.h"
#include "botones.h"
#include "app_fsm.h"

static const char *TAG = "MAIN";

/* Adaptador de eventos BLE -> cola de la FSM */
static void on_ble_connection_change(bool connected)
{
    fsm_event_t evt = {
        .type = connected ? FSM_EVT_BLE_CONNECTED : FSM_EVT_BLE_DISCONNECTED,
        .click_mask = 0,
        .force_hard_reset = false,
    };
    app_fsm_post_event(&evt);
}

/* Adaptador de eventos de botones -> cola de la FSM */
static void on_button_event(const btn_event_t *btn_evt)
{
    fsm_event_t evt = {
        .click_mask = btn_evt->click_mask,
        .force_hard_reset = false,
    };

    switch (btn_evt->type) {
        case BTN_EVT_CLICK_STATE_CHANGED: evt.type = FSM_EVT_BTN_CLICK;        break;
        case BTN_EVT_STAB_PRESSED:        evt.type = FSM_EVT_BTN_STAB_PRESSED; break;
        case BTN_EVT_STAB_RELEASED:       evt.type = FSM_EVT_BTN_STAB_RELEASED;break;
        case BTN_EVT_STAB_SHORT_PRESS:    evt.type = FSM_EVT_BTN_STAB_SHORT;   break;
        case BTN_EVT_STAB_DOUBLE_PRESS:   evt.type = FSM_EVT_BTN_STAB_DOUBLE;  break;
        case BTN_EVT_STAB_LONG_PRESS:     evt.type = FSM_EVT_BTN_STAB_LONG;    break;
        default: return;
    }
    app_fsm_post_event(&evt);
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== Iniciando Air Mouse BLE HID Modular (ESP32-C3 + MPU-6500 + FreeRTOS) ===");

    /* 1. Crear primitivas de sincronizacion y comunicacion FreeRTOS */
    QueueHandle_t      q_fsm_events  = xQueueCreate(12, sizeof(fsm_event_t));
    QueueHandle_t      q_imu_samples = xQueueCreate(4,  sizeof(imu_sample_t));
    QueueHandle_t      q_hid_reports = xQueueCreate(8,  sizeof(hid_mouse_report_t));
    SemaphoreHandle_t  mtx_i2c_mpu   = xSemaphoreCreateMutex();
    EventGroupHandle_t evg_system    = xEventGroupCreate();

    if (!q_fsm_events || !q_imu_samples || !q_hid_reports || !mtx_i2c_mpu || !evg_system) {
        ESP_LOGE(TAG, "Error critico creando colas/mutex/event_group de FreeRTOS.");
        return;
    }

    /* 2. Inicializar modulos */
    ESP_ERROR_CHECK(app_fsm_init(q_fsm_events, q_imu_samples, mtx_i2c_mpu, evg_system));
    ESP_ERROR_CHECK(botones_init(on_button_event));
    ESP_ERROR_CHECK(hid_ble_init(q_hid_reports, evg_system, on_ble_connection_change));

    /* 3. Arrancar las 4 tareas FreeRTOS de la aplicacion */
    if (hid_ble_start_task() != pdPASS ||
        botones_start_task() != pdPASS ||
        app_fsm_start_tasks() != pdPASS) {
        ESP_LOGE(TAG, "Error creando las tareas de FreeRTOS.");
        return;
    }

    ESP_LOGI(TAG, "Sistema iniciado: 4 tareas FreeRTOS activas (task_sensor_imu, task_botones, task_app_fsm, task_hid_ble).");
}
