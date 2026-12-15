/**
 * @file hid_ble.h
 * @brief Modulo de transporte Bluetooth Low Energy (BLE HID Mouse) sobre Bluedroid.
 *
 * Encapsula la inicializacion del controlador BT, stack Bluedroid, perfil HID,
 * seguridad Just Works + Bonding, publicidad sin truncamiento (ADV + Scan Response)
 * y la tarea FreeRTOS dedicada al envio desacoplado de reportes de mouse.
 */

#ifndef HID_BLE_H
#define HID_BLE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HID_BLE_DEVICE_NAME     "ESP32C3-AirMouse"

#define MOUSE_BTN_LEFT          (1U << 0)
#define MOUSE_BTN_RIGHT         (1U << 1)

/* Bit de EventGroup indicando conexion BLE segura y lista para enviar reportes */
#define SYS_BIT_BLE_CONNECTED   (1U << 0)

/**
 * @brief Reporte HID de mouse enviado a traves de la cola `q_hid_reports`.
 */
typedef struct {
    uint8_t buttons;    /**< Bit 0: Clic Izquierdo, Bit 1: Clic Derecho */
    int8_t  dx;         /**< Desplazamiento relativo X [-127, 127] */
    int8_t  dy;         /**< Desplazamiento relativo Y [-127, 127] */
} hid_mouse_report_t;

/**
 * @brief Callback opcional para notificar a la FSM cambios de conexion BLE.
 */
typedef void (*hid_ble_conn_cb_t)(bool connected);

/**
 * @brief Inicializa NVS, controlador BLE, Bluedroid, perfil HID y advertising.
 *
 * @param[in] q_reports   Cola FreeRTOS de entrada con estructuras `hid_mouse_report_t`.
 * @param[in] evg_sys     EventGroup del sistema (gestiona `SYS_BIT_BLE_CONNECTED`).
 * @param[in] conn_cb     Callback invocado al establecer o perder conexion segura BLE.
 * @return `ESP_OK` si la inicializacion fue exitosa.
 */
esp_err_t hid_ble_init(QueueHandle_t q_reports, EventGroupHandle_t evg_sys, hid_ble_conn_cb_t conn_cb);

/**
 * @brief Indica si existe una conexion BLE autenticada activa.
 */
bool hid_ble_is_connected(void);

/**
 * @brief Encola un reporte de mouse para su transmision asincrona por `task_hid_ble`.
 */
bool hid_ble_send_report(uint8_t buttons, int8_t dx, int8_t dy);

/**
 * @brief Crea y arranca la tarea FreeRTOS `task_hid_ble`.
 */
BaseType_t hid_ble_start_task(void);

#ifdef __cplusplus
}
#endif

#endif /* HID_BLE_H */
