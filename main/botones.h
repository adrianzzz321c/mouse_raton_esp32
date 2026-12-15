/**
 * @file botones.h
 * @brief Modulo de lectura, antirrebote y deteccion de gestos de los 3 botones fisicos.
 *
 * Asignacion de pines (ESP32-C3 SuperMini, pull-up interno -> conectar pulsador a GND):
 *  - Boton 1 (Clic Izquierdo)  : GPIO 4 (+ respaldo en boton BOOT integrado GPIO 9)
 *  - Boton 2 (Clic Derecho)    : GPIO 3
 *  - Boton 3 (Estabilizador /  : GPIO 1
 *    Regulacion / Rescate MPU)   * Toque corto  : alterna ACTIVO <-> ESTABILIZADO
 *                                * Doble toque  : cambia perfil de velocidad (0.7x / 1.0x / 1.4x)
 *                                * Mantener >=2s: fuerza rescate Hard Reset MPU + I2C
 */

#ifndef BOTONES_H
#define BOTONES_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BTN_LEFT_EXT_GPIO       GPIO_NUM_4
#define BTN_LEFT_BOOT_GPIO      GPIO_NUM_9
#define BTN_RIGHT_CLICK_GPIO    GPIO_NUM_3
#define BTN_STAB_REG_GPIO       GPIO_NUM_1

#define BTN_SCAN_PERIOD_MS      10          /* Muestreo periodico a 100 Hz */
#define BTN_DEBOUNCE_TICKS      3           /* 3 * 10 ms = 30 ms antirrebote */
#define BTN_LONG_PRESS_MS       2000        /* >= 2.0 s -> Rescate Hard Reset MPU */
#define BTN_DOUBLE_CLICK_MS     350         /* Ventana 350 ms para doble toque */

typedef enum {
    BTN_EVT_CLICK_STATE_CHANGED = 0,  /**< Cambio en mascara de clics (izq/der) */
    BTN_EVT_STAB_PRESSED,             /**< Flanco de bajada de Boton 3 (congelar cursor) */
    BTN_EVT_STAB_SHORT_PRESS,         /**< 1 toque corto: alternar ACTIVO <-> ESTABILIZADO */
    BTN_EVT_STAB_DOUBLE_PRESS,        /**< 2 toques rapidos: cambiar perfil de velocidad */
    BTN_EVT_STAB_LONG_PRESS,          /**< Mantener >= 2 s: rescate Hard Reset MPU + I2C */
    BTN_EVT_STAB_RELEASED             /**< Flanco de subida de Boton 3 */
} btn_event_type_t;

typedef struct {
    btn_event_type_t type;
    uint8_t click_mask;               /**< Bit 0: Izq, Bit 1: Der */
} btn_event_t;

typedef void (*btn_event_cb_t)(const btn_event_t *evt);

/**
 * @brief Configura los GPIOs de los 3 botones con pull-up interno y registra callback.
 */
esp_err_t botones_init(btn_event_cb_t cb);

/**
 * @brief Imprime diagnostico inicial de pines para detectar pulsadores en corto a GND.
 */
void botones_log_diagnostic(void);

/**
 * @brief Devuelve la mascara actual antirrebote de clic izquierdo/derecho.
 */
uint8_t botones_get_click_mask(void);

/**
 * @brief Indica si el boton de estabilizacion/regulacion (GPIO 1) esta presionado.
 */
bool botones_is_stab_pressed(void);

/**
 * @brief Crea y arranca la tarea periodica FreeRTOS `task_botones` (100 Hz).
 */
BaseType_t botones_start_task(void);

#ifdef __cplusplus
}
#endif

#endif /* BOTONES_H */
