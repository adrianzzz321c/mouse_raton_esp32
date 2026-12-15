/**
 * @file app_fsm.h
 * @brief Maquina de Estados Finitos (FSM) y orquestacion de tareas FreeRTOS del Air Mouse.
 *
 * Estados explicitos:
 *   ST_INICIO -> ST_CALIBRACION -> ST_ESPERA_CONEXION -> ST_ACTIVO <-> ST_ESTABILIZADO
 *   + ST_ERROR (recuperacion automatica o manual sin desconectar BLE)
 */

#ifndef APP_FSM_H
#define APP_FSM_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "mpu6500.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Pines I2C y LED integrado del ESP32-C3 SuperMini */
#define APP_I2C_PORT            I2C_NUM_0
#define APP_I2C_SDA_GPIO        6
#define APP_I2C_SCL_GPIO        7
#define APP_I2C_FREQ_HZ         400000
#define APP_I2C_TIMEOUT_MS      50
#define APP_LED_GPIO            GPIO_NUM_8   /* LED azul integrado (activo en BAJO) */

/* Parametros de muestreo y watchdog de salud del MPU-6500 */
#define APP_IMU_PERIOD_MS       20           /* 50 Hz exactos con vTaskDelayUntil */
#define APP_CALIB_SAMPLES       80           /* 80 * 10 ms = 0.8 s en reposo */
#define APP_CALIB_DELAY_MS      10
#define APP_CALIB_MAX_SPREAD    3.0f         /* deg/s maximo durante calibracion */
#define APP_HEALTH_CHECK_TICKS  150          /* Chequeo de registros cada 3.0 s */
#define APP_MAX_I2C_ERRORS      5            /* 5 errores I2C -> ST_ERROR */
#define APP_MAX_ZERO_STUCK      15           /* 15 lecturas 0,0,0 -> ST_ERROR */

/* Habilitar telemetria CSV a 50 Hz para capturas experimentales (1=ON, 0=OFF) */
#define APP_ENABLE_CSV_LOG      0

typedef enum {
    ST_INICIO = 0,
    ST_CALIBRACION,
    ST_ESPERA_CONEXION,
    ST_ACTIVO,
    ST_ESTABILIZADO,
    ST_ERROR
} app_state_t;

typedef enum {
    FSM_EVT_BLE_CONNECTED = 0,
    FSM_EVT_BLE_DISCONNECTED,
    FSM_EVT_BTN_CLICK,
    FSM_EVT_BTN_STAB_PRESSED,
    FSM_EVT_BTN_STAB_RELEASED,
    FSM_EVT_BTN_STAB_SHORT,
    FSM_EVT_BTN_STAB_DOUBLE,
    FSM_EVT_BTN_STAB_LONG,
    FSM_EVT_MPU_FAULT
} fsm_event_type_t;

typedef struct {
    fsm_event_type_t type;
    uint8_t click_mask;
    bool force_hard_reset;
} fsm_event_t;

typedef struct {
    mpu6500_gyro_data_t  gyro;
    mpu6500_accel_data_t accel;
    int64_t              timestamp_us;
    uint32_t             i2c_read_us;
} imu_sample_t;

/**
 * @brief Devuelve el nombre legible del estado actual de la FSM.
 */
const char *app_fsm_state_name(app_state_t st);

/**
 * @brief Inicializa recursos de la FSM (LED, colas, mutex I2C y contexto de procesamiento).
 */
esp_err_t app_fsm_init(QueueHandle_t q_events,
                       QueueHandle_t q_imu,
                       SemaphoreHandle_t mtx_i2c,
                       EventGroupHandle_t evg_sys);

/**
 * @brief Envia un evento asincrono a la cola `q_fsm_events`.
 */
bool app_fsm_post_event(const fsm_event_t *evt);

/**
 * @brief Crea y arranca las tareas FreeRTOS `task_sensor_imu` y `task_app_fsm`.
 */
BaseType_t app_fsm_start_tasks(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_FSM_H */
