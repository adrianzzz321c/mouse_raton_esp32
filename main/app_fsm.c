/**
 * @file app_fsm.c
 * @brief Implementacion de la Maquina de Estados Finitos y la tarea periodica del IMU.
 */

#include "app_fsm.h"
#include "botones.h"
#include "procesamiento.h"
#include "hid_ble.h"

#include <stdio.h>
#include <math.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"

static const char *TAG = "APP_FSM";

static QueueHandle_t      s_q_events = NULL;
static QueueHandle_t      s_q_imu    = NULL;
static SemaphoreHandle_t  s_mtx_i2c  = NULL;
static EventGroupHandle_t s_evg_sys  = NULL;

static volatile app_state_t s_state = ST_INICIO;
static volatile bool s_force_hard_reset = false;

static mpu6500_config_t s_mpu_cfg = {
    .i2c_port     = APP_I2C_PORT,
    .sda_io_num   = APP_I2C_SDA_GPIO,
    .scl_io_num   = APP_I2C_SCL_GPIO,
    .dev_addr     = MPU6500_I2C_ADDR_AD0_LOW,
    .scl_speed_hz = APP_I2C_FREQ_HZ,
    .accel_fs     = MPU6500_ACCEL_FS_2G,
    .gyro_fs      = MPU6500_GYRO_FS_500DPS,
    .timeout_ms   = APP_I2C_TIMEOUT_MS,
};

static mpu6500_handle_t s_mpu_dev = {0};
static proc_ctx_t       s_proc;

/* =========================================================================
 * UTILIDADES DE LED Y NOMBRES DE ESTADO
 * ========================================================================= */
const char *app_fsm_state_name(app_state_t st)
{
    switch (st) {
        case ST_INICIO:          return "INICIO";
        case ST_CALIBRACION:     return "CALIBRACION";
        case ST_ESPERA_CONEXION: return "ESPERA_CONEXION";
        case ST_ACTIVO:          return "ACTIVO";
        case ST_ESTABILIZADO:    return "ESTABILIZADO";
        case ST_ERROR:           return "ERROR";
        default:                 return "DESCONOCIDO";
    }
}

static void led_set(bool on)
{
    /* LED azul del ESP32-C3 SuperMini en GPIO 8 es activo en nivel BAJO */
    gpio_set_level(APP_LED_GPIO, on ? 0 : 1);
}

static void led_blink_times(int count, uint32_t on_ms, uint32_t off_ms)
{
    for (int i = 0; i < count; i++) {
        led_set(true);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        led_set(false);
        vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
}

static void led_update_for_state(app_state_t st, uint32_t tick_ms)
{
    switch (st) {
        case ST_INICIO:
            led_set(false);
            break;
        case ST_CALIBRACION:
            led_set(((tick_ms / 80U) % 2U) == 0U);
            break;
        case ST_ESPERA_CONEXION:
            led_set(((tick_ms / 500U) % 2U) == 0U);
            break;
        case ST_ACTIVO:
            led_set(true);
            break;
        case ST_ESTABILIZADO: {
            /* Patron doble destello cada 1.2 s (distingue claramente ESTABILIZADO de ACTIVO) */
            uint32_t phase = tick_ms % 1200U;
            bool on = (phase < 120U) || (phase >= 240U && phase < 360U);
            led_set(on);
            break;
        }
        case ST_ERROR:
            led_set(((tick_ms / 60U) % 2U) == 0U);
            break;
    }
}

static void transition_to(app_state_t next_state, const char *reason)
{
    if (s_state != next_state) {
        ESP_LOGI(TAG, "FSM: %s -> %s (%s)",
                 app_fsm_state_name(s_state),
                 app_fsm_state_name(next_state),
                 reason);
        s_state = next_state;
    }
}

/* =========================================================================
 * OPERACIONES SOBRE EL MPU-6500 PROTEGIDAS POR MUTEX I2C
 * ========================================================================= */
static bool run_gyro_calibration(void)
{
    ESP_LOGW(TAG, ">>> [%s] Calibrando cero del giroscopio (manten quieto ~0.8 s)...",
             app_fsm_state_name(s_state));

    if (xSemaphoreTake(s_mtx_i2c, pdMS_TO_TICKS(500)) != pdTRUE) {
        return false;
    }

    /* Descartar 250 ms iniciales tras encendido/rescate para estabilizar regulador MB102/3.3V */
    vTaskDelay(pdMS_TO_TICKS(250));

    s_mpu_dev.gyro_bias.bias_x_dps = 0.0f;
    s_mpu_dev.gyro_bias.bias_y_dps = 0.0f;
    s_mpu_dev.gyro_bias.bias_z_dps = 0.0f;

    bool ok = false;
    /* Reintentar hasta 12 veces si la mano se mueve al enchufar la bateria, evitando guardar un bias corrupto */
    for (int attempt = 0; attempt < 12; attempt++) {
        double sx = 0.0, sy = 0.0, sz = 0.0;
        float min_x = 1e9f, max_x = -1e9f;
        float min_y = 1e9f, max_y = -1e9f;
        float min_z = 1e9f, max_z = -1e9f;
        size_t valid = 0;

        for (size_t i = 0; i < APP_CALIB_SAMPLES; i++) {
            led_set((i / 5U) % 2U == 0U);
            mpu6500_gyro_data_t g;
            if (mpu6500_read_gyro(&s_mpu_dev, &g) == ESP_OK) {
                sx += g.gx_dps; sy += g.gy_dps; sz += g.gz_dps;
                if (g.gx_dps < min_x) min_x = g.gx_dps;
                if (g.gx_dps > max_x) max_x = g.gx_dps;
                if (g.gy_dps < min_y) min_y = g.gy_dps;
                if (g.gy_dps > max_y) max_y = g.gy_dps;
                if (g.gz_dps < min_z) min_z = g.gz_dps;
                if (g.gz_dps > max_z) max_z = g.gz_dps;
                valid++;
            }
            vTaskDelay(pdMS_TO_TICKS(APP_CALIB_DELAY_MS));
        }

        if (valid < (APP_CALIB_SAMPLES / 2U)) {
            ESP_LOGE(TAG, "Fallo I2C durante calibracion (solo %u muestras validas).", (unsigned)valid);
            ok = false;
            break;
        }

        float sp_x = max_x - min_x;
        float sp_y = max_y - min_y;
        float sp_z = max_z - min_z;

        /* En intentos avanzados (tras ~5 s), relajar ligeramente a 5.0 deg/s para mano en el aire */
        float max_sp = (attempt >= 6) ? 5.0f : APP_CALIB_MAX_SPREAD;

        if ((sp_x <= max_sp &&
             sp_y <= max_sp &&
             sp_z <= max_sp) || attempt == 11) {
            s_mpu_dev.gyro_bias.bias_x_dps = (float)(sx / (double)valid);
            s_mpu_dev.gyro_bias.bias_y_dps = (float)(sy / (double)valid);
            s_mpu_dev.gyro_bias.bias_z_dps = (float)(sz / (double)valid);
            ESP_LOGI(TAG, "Calibracion OK (intento %d, spread=%.2f/%.2f/%.2f) -> Bias X:%+.2f Y:%+.2f Z:%+.2f",
                     attempt + 1, sp_x, sp_y, sp_z,
                     s_mpu_dev.gyro_bias.bias_x_dps,
                     s_mpu_dev.gyro_bias.bias_y_dps,
                     s_mpu_dev.gyro_bias.bias_z_dps);
            ok = true;
            break;
        }

        ESP_LOGW(TAG, "Movimiento detectado en calibracion (spread %.1f/%.1f/%.1f), reintentando...",
                 sp_x, sp_y, sp_z);
    }

    xSemaphoreGive(s_mtx_i2c);
    led_set(false);
    return ok;
}

static bool run_mpu_recovery(bool force_hard)
{
    int64_t t0 = esp_timer_get_time();
    ESP_LOGW(TAG, ">>> [ERROR] Ejecutando rescate del MPU-6500 (%s)...",
             force_hard ? "Hard Reset + reinicio bus I2C" : "Soft Reset + verificacion");

    if (xSemaphoreTake(s_mtx_i2c, pdMS_TO_TICKS(500)) != pdTRUE) {
        return false;
    }

    bool ok = false;
    if (!force_hard && s_mpu_dev.initialized) {
        if (mpu6500_soft_reset(&s_mpu_dev) == ESP_OK &&
            mpu6500_check_health(&s_mpu_dev) == ESP_OK) {
            ok = true;
        }
    }

    if (!ok) {
        if (s_mpu_dev.initialized) {
            (void)mpu6500_soft_reset(&s_mpu_dev);
        }
        mpu6500_deinit(&s_mpu_dev);
        vTaskDelay(pdMS_TO_TICKS(60));
        if (mpu6500_init(&s_mpu_cfg, &s_mpu_dev) == ESP_OK) {
            ok = true;
        }
    }

    xSemaphoreGive(s_mtx_i2c);

    if (ok) {
        int64_t dt_ms = (esp_timer_get_time() - t0) / 1000LL;
        ESP_LOGI(TAG, "Rescate MPU-6500 exitoso en %lld ms (BLE sin desconexion).", dt_ms);
    } else {
        ESP_LOGE(TAG, "Rescate MPU-6500 fallo. Revisa cables SDA=GPIO%d / SCL=GPIO%d / 3V3 / GND.",
                 APP_I2C_SDA_GPIO, APP_I2C_SCL_GPIO);
    }
    return ok;
}

/* =========================================================================
 * TAREA FREERTOS 1: ADQUISICION PERIODICA DEL IMU A 50 Hz + WATCHDOG
 * ========================================================================= */
static void task_sensor_imu(void *pvParameters)
{
    (void)pvParameters;
    uint32_t i2c_err_count = 0;
    uint32_t zero_stuck_count = 0;
    uint32_t health_ticks = 0;

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        app_state_t st = s_state;

        /* Solo muestrea activamente cuando la FSM no esta calibrando ni en recuperacion */
        if (st == ST_ESPERA_CONEXION || st == ST_ACTIVO || st == ST_ESTABILIZADO) {
            if (xSemaphoreTake(s_mtx_i2c, pdMS_TO_TICKS(15)) == pdTRUE) {
                int64_t t_start = esp_timer_get_time();
                mpu6500_gyro_data_t g;
                mpu6500_accel_data_t a;
                esp_err_t eg = mpu6500_read_gyro(&s_mpu_dev, &g);
                esp_err_t ea = (eg == ESP_OK) ? mpu6500_read_accel(&s_mpu_dev, &a) : eg;
                int64_t t_end = esp_timer_get_time();

                bool health_ok = true;
                health_ticks++;
                if (ea == ESP_OK && (health_ticks % APP_HEALTH_CHECK_TICKS) == 0U) {
                    health_ok = (mpu6500_check_health(&s_mpu_dev) == ESP_OK);
                }
                xSemaphoreGive(s_mtx_i2c);

                if (!health_ok) {
                    fsm_event_t evt = { .type = FSM_EVT_MPU_FAULT, .force_hard_reset = false };
                    app_fsm_post_event(&evt);
                } else if (ea == ESP_OK) {
                    i2c_err_count = 0;
                    if (g.raw_x == 0 && g.raw_y == 0 && g.raw_z == 0 &&
                        a.raw_x == 0 && a.raw_y == 0 && a.raw_z == 0) {
                        zero_stuck_count++;
                        if (zero_stuck_count >= APP_MAX_ZERO_STUCK) {
                            zero_stuck_count = 0;
                            ESP_LOGW(TAG, "Watchdog IMU: 15 lecturas congeladas en 0 (chip dormido).");
                            fsm_event_t evt = { .type = FSM_EVT_MPU_FAULT, .force_hard_reset = false };
                            app_fsm_post_event(&evt);
                        }
                    } else {
                        zero_stuck_count = 0;
                        imu_sample_t sample = {
                            .gyro = g,
                            .accel = a,
                            .timestamp_us = t_end,
                            .i2c_read_us = (uint32_t)(t_end - t_start),
                        };
                        (void)xQueueSend(s_q_imu, &sample, 0);
                    }
                } else {
                    i2c_err_count++;
                    if (i2c_err_count >= APP_MAX_I2C_ERRORS) {
                        i2c_err_count = 0;
                        ESP_LOGE(TAG, "Watchdog IMU: %d errores I2C consecutivos.", APP_MAX_I2C_ERRORS);
                        fsm_event_t evt = { .type = FSM_EVT_MPU_FAULT, .force_hard_reset = true };
                        app_fsm_post_event(&evt);
                    }
                }
            }
        } else {
            i2c_err_count = 0;
            zero_stuck_count = 0;
            health_ticks = 0;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(APP_IMU_PERIOD_MS));
    }
}

/* =========================================================================
 * TAREA FREERTOS 2: MAQUINA DE ESTADOS FINITOS (ORQUESTADOR CENTRAL)
 * ========================================================================= */
static void task_app_fsm(void *pvParameters)
{
    (void)pvParameters;

    /* Breve espera inicial para estabilizar USB Serial/JTAG al abrir el monitor */
    vTaskDelay(pdMS_TO_TICKS(800));

    uint8_t active_clicks = 0;
    uint8_t last_sent_clicks = 0;
    bool cursor_paused = false;
    int64_t prev_sample_us = esp_timer_get_time();
    uint32_t log_counter = 0;

    while (1) {
        /* 1. Drenar todos los eventos pendientes en q_fsm_events (alta prioridad) */
        fsm_event_t evt;
        while (xQueueReceive(s_q_events, &evt, 0) == pdTRUE) {
            switch (evt.type) {
                case FSM_EVT_BLE_CONNECTED:
                    if (s_state == ST_ESPERA_CONEXION) {
                        proc_reset_filters(&s_proc);
                        transition_to(ST_ACTIVO, "BLE autenticado");
                    }
                    break;

                case FSM_EVT_BLE_DISCONNECTED:
                    active_clicks = 0;
                    last_sent_clicks = 0;
                    if (s_state == ST_ACTIVO || s_state == ST_ESTABILIZADO) {
                        transition_to(ST_ESPERA_CONEXION, "BLE desconectado");
                    }
                    break;

                case FSM_EVT_BTN_CLICK:
                    active_clicks = evt.click_mask;
                    /* Los clics operan como eventos validos en ACTIVO y ESTABILIZADO */
                    if ((s_state == ST_ACTIVO || s_state == ST_ESTABILIZADO) && !cursor_paused) {
                        if (active_clicks != last_sent_clicks) {
                            hid_ble_send_report(active_clicks, 0, 0);
                            last_sent_clicks = active_clicks;
                        }
                    }
                    break;

                case FSM_EVT_BTN_STAB_PRESSED:
                    /* Congela el cursor mientras se presiona Boton 3 para evitar saltos */
                    cursor_paused = true;
                    proc_reset_filters(&s_proc);
                    if (last_sent_clicks != 0) {
                        hid_ble_send_report(0, 0, 0);
                        last_sent_clicks = 0;
                    }
                    break;

                case FSM_EVT_BTN_STAB_RELEASED:
                    cursor_paused = false;
                    prev_sample_us = esp_timer_get_time();
                    break;

                case FSM_EVT_BTN_STAB_SHORT:
                    /* Alterna ACTIVO <-> ESTABILIZADO con verificacion de salud del MPU */
                    if (s_state == ST_ACTIVO) {
                        bool healthy = false;
                        if (xSemaphoreTake(s_mtx_i2c, pdMS_TO_TICKS(100)) == pdTRUE) {
                            healthy = (mpu6500_check_health(&s_mpu_dev) == ESP_OK);
                            xSemaphoreGive(s_mtx_i2c);
                        }
                        if (!healthy) {
                            s_force_hard_reset = false;
                            transition_to(ST_ERROR, "Fallo de salud al activar estabilizador");
                        } else {
                            proc_reset_filters(&s_proc);
                            transition_to(ST_ESTABILIZADO, "Boton estabilizador activado");
                        }
                    } else if (s_state == ST_ESTABILIZADO) {
                        proc_reset_filters(&s_proc);
                        transition_to(ST_ACTIVO, "Boton estabilizador desactivado");
                    }
                    break;

                case FSM_EVT_BTN_STAB_DOUBLE:
                    if (s_state == ST_ACTIVO || s_state == ST_ESTABILIZADO) {
                        int lvl = proc_cycle_speed_level(&s_proc);
                        ESP_LOGI(TAG, "Perfil de velocidad cambiado a: %s", proc_get_speed_name(&s_proc));
                        led_blink_times(lvl + 1, 110, 90);
                    }
                    break;

                case FSM_EVT_BTN_STAB_LONG:
                    /* Rescate forzado por usuario (mantener Boton 3 >= 2 s) */
                    s_force_hard_reset = true;
                    cursor_paused = false;
                    if (last_sent_clicks != 0) {
                        hid_ble_send_report(0, 0, 0);
                        last_sent_clicks = 0;
                    }
                    transition_to(ST_ERROR, "Rescate manual solicitado (Boton 3 >= 2 s)");
                    break;

                case FSM_EVT_MPU_FAULT:
                    s_force_hard_reset = evt.force_hard_reset;
                    if (last_sent_clicks != 0) {
                        hid_ble_send_report(0, 0, 0);
                        last_sent_clicks = 0;
                    }
                    transition_to(ST_ERROR, "Fallo detectado por watchdog del MPU-6500");
                    break;
            }
        }

        /* 2. Ejecutar logica del estado actual */
        switch (s_state) {
            case ST_INICIO: {
                botones_log_diagnostic();
                bool init_ok = false;
                if (xSemaphoreTake(s_mtx_i2c, pdMS_TO_TICKS(500)) == pdTRUE) {
                    init_ok = (mpu6500_init(&s_mpu_cfg, &s_mpu_dev) == ESP_OK);
                    xSemaphoreGive(s_mtx_i2c);
                }
                if (init_ok) {
                    transition_to(ST_CALIBRACION, "MPU-6500 inicializado (WHO_AM_I=0x70)");
                } else {
                    s_force_hard_reset = true;
                    transition_to(ST_ERROR, "MPU-6500 no responde al iniciar");
                }
                break;
            }

            case ST_CALIBRACION: {
                xQueueReset(s_q_imu);
                if (run_gyro_calibration()) {
                    proc_reset_filters(&s_proc);
                    prev_sample_us = esp_timer_get_time();
                    if (hid_ble_is_connected()) {
                        transition_to(ST_ACTIVO, "Calibracion completada (BLE ya conectado)");
                    } else {
                        transition_to(ST_ESPERA_CONEXION, "Calibracion completada, esperando laptop");
                    }
                } else {
                    s_force_hard_reset = true;
                    transition_to(ST_ERROR, "Error I2C durante calibracion");
                }
                break;
            }

            case ST_ESPERA_CONEXION:
            case ST_ACTIVO:
            case ST_ESTABILIZADO: {
                /* Verificar por seguridad si BLE conecto antes de entrar a ESPERA_CONEXION */
                if (s_state == ST_ESPERA_CONEXION && hid_ble_is_connected()) {
                    proc_reset_filters(&s_proc);
                    transition_to(ST_ACTIVO, "BLE ya conectado");
                    break;
                }

                imu_sample_t sample;
                if (xQueueReceive(s_q_imu, &sample, pdMS_TO_TICKS(25)) == pdTRUE) {
                    float dt_s = (float)(sample.timestamp_us - prev_sample_us) * 1e-6f;
                    prev_sample_us = sample.timestamp_us;

                    if (!cursor_paused) {
                        int64_t t_proc0 = esp_timer_get_time();
                        proc_output_t out;
                        bool is_stab = (s_state == ST_ESTABILIZADO);

                        /* Proteger actualizacion de gyro_bias con mutex I2C */
                        if (xSemaphoreTake(s_mtx_i2c, pdMS_TO_TICKS(10)) == pdTRUE) {
                            proc_update(&s_proc, &s_mpu_dev, &sample.gyro, &sample.accel, dt_s, is_stab, &out);
                            xSemaphoreGive(s_mtx_i2c);
                        } else {
                            out.dx = 0; out.dy = 0;
                        }
                        uint32_t proc_us = (uint32_t)(esp_timer_get_time() - t_proc0);

                        if ((s_state == ST_ACTIVO || s_state == ST_ESTABILIZADO) &&
                            (out.dx != 0 || out.dy != 0 || active_clicks != last_sent_clicks)) {
                            hid_ble_send_report(active_clicks, out.dx, out.dy);
                            last_sent_clicks = active_clicks;
                        }

                        log_counter++;
#if APP_ENABLE_CSV_LOG
                        printf("CSV,%lld,%s,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%d,%d,%lu,%lu\n",
                               (long long)(sample.timestamp_us / 1000LL),
                               app_fsm_state_name(s_state),
                               sample.gyro.gx_dps, sample.gyro.gy_dps, sample.gyro.gz_dps,
                               sample.accel.ax_g, sample.accel.ay_g, sample.accel.az_g,
                               (int)out.dx, (int)out.dy,
                               (unsigned long)sample.i2c_read_us,
                               (unsigned long)proc_us);
#else
                        if ((log_counter % 50U) == 0U) {
                            ESP_LOGI(TAG, "FSM:%-15s | BLE:%s | BTN:0x%02X | SPD:%.1fx | Lat(I2C:%luus DSP:%luus) | Gyro X:%+5.1f Y:%+5.1f Z:%+5.1f | dx:%+3d dy:%+3d",
                                     app_fsm_state_name(s_state),
                                     hid_ble_is_connected() ? "OK  " : "WAIT",
                                     active_clicks,
                                     proc_get_speed_multiplier(&s_proc),
                                     (unsigned long)sample.i2c_read_us,
                                     (unsigned long)proc_us,
                                     sample.gyro.gx_dps, sample.gyro.gy_dps, sample.gyro.gz_dps,
                                     (int)out.dx, (int)out.dy);
                        }
#endif
                    }
                }
                break;
            }

            case ST_ERROR: {
                led_blink_times(3, 60, 60);
                bool hard = s_force_hard_reset;
                s_force_hard_reset = false;
                if (run_mpu_recovery(hard)) {
                    led_blink_times(2, 100, 80);
                    transition_to(ST_CALIBRACION, "MPU-6500 recuperado");
                } else {
                    s_force_hard_reset = true;
                    vTaskDelay(pdMS_TO_TICKS(500));
                }
                break;
            }
        }

        /* 3. Actualizar patron visual del LED azul segun estado actual */
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
        led_update_for_state(s_state, now_ms);
    }
}

/* =========================================================================
 * API PUBLICA DEL MODULO APP_FSM
 * ========================================================================= */
esp_err_t app_fsm_init(QueueHandle_t q_events,
                       QueueHandle_t q_imu,
                       SemaphoreHandle_t mtx_i2c,
                       EventGroupHandle_t evg_sys)
{
    if (q_events == NULL || q_imu == NULL || mtx_i2c == NULL || evg_sys == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    s_q_events = q_events;
    s_q_imu    = q_imu;
    s_mtx_i2c  = mtx_i2c;
    s_evg_sys  = evg_sys;
    s_state    = ST_INICIO;

    proc_init(&s_proc);

    gpio_config_t led_cfg = {
        .pin_bit_mask = (1ULL << APP_LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&led_cfg);
    led_set(false);
    return err;
}

bool app_fsm_post_event(const fsm_event_t *evt)
{
    if (s_q_events == NULL || evt == NULL) {
        return false;
    }
    return (xQueueSend(s_q_events, evt, 0) == pdTRUE);
}

BaseType_t app_fsm_start_tasks(void)
{
    BaseType_t r1 = xTaskCreate(task_sensor_imu, "task_sensor_imu", 4096, NULL, 5, NULL);
    BaseType_t r2 = xTaskCreate(task_app_fsm,    "task_app_fsm",    4096, NULL, 6, NULL);
    return (r1 == pdPASS && r2 == pdPASS) ? pdPASS : pdFAIL;
}
