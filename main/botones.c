/**
 * @file botones.c
 * @brief Implementacion de lectura, antirrebote por contador y gestos de botones.
 */

#include "botones.h"
#include "hid_ble.h"
#include "esp_log.h"
#include "freertos/task.h"

static const char *TAG = "BOTONES";

static btn_event_cb_t s_cb = NULL;
static volatile uint8_t s_click_mask = 0;
static volatile bool s_stab_pressed = false;

typedef struct {
    bool stable_state;
    uint8_t counter;
} debounce_t;

static bool debounce_update(debounce_t *d, bool raw_state)
{
    if (raw_state == d->stable_state) {
        d->counter = 0;
        return false;
    }
    d->counter++;
    if (d->counter >= BTN_DEBOUNCE_TICKS) {
        d->stable_state = raw_state;
        d->counter = 0;
        return true;
    }
    return false;
}

static void emit_event(btn_event_type_t type, uint8_t click_mask)
{
    if (s_cb != NULL) {
        btn_event_t evt = {
            .type = type,
            .click_mask = click_mask,
        };
        s_cb(&evt);
    }
}

static void task_botones(void *pvParameters)
{
    (void)pvParameters;

    debounce_t db_left  = { .stable_state = false, .counter = 0 };
    debounce_t db_right = { .stable_state = false, .counter = 0 };
    debounce_t db_stab  = { .stable_state = false, .counter = 0 };

    uint32_t stab_hold_ms = 0;
    bool stab_long_sent = false;
    int stab_pending_clicks = 0;
    uint32_t stab_release_elapsed_ms = 0;

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        bool raw_left  = (gpio_get_level(BTN_LEFT_EXT_GPIO) == 0) ||
                         (gpio_get_level(BTN_LEFT_BOOT_GPIO) == 0);
        bool raw_right = (gpio_get_level(BTN_RIGHT_CLICK_GPIO) == 0);
        bool raw_stab  = (gpio_get_level(BTN_STAB_REG_GPIO) == 0);

        bool ch_left  = debounce_update(&db_left, raw_left);
        bool ch_right = debounce_update(&db_right, raw_right);
        bool ch_stab  = debounce_update(&db_stab, raw_stab);

        /* 1. Eventos de clic izquierdo y derecho */
        if (ch_left || ch_right) {
            uint8_t mask = 0;
            if (db_left.stable_state)  mask |= MOUSE_BTN_LEFT;
            if (db_right.stable_state) mask |= MOUSE_BTN_RIGHT;
            s_click_mask = mask;
            emit_event(BTN_EVT_CLICK_STATE_CHANGED, mask);
        }

        /* 2. Maquina de gestos del Boton 3 (Estabilizador / Regulacion / Rescate) */
        s_stab_pressed = db_stab.stable_state;

        if (ch_stab && db_stab.stable_state) {
            /* Flanco de bajada: presionado */
            stab_hold_ms = 0;
            stab_long_sent = false;
            emit_event(BTN_EVT_STAB_PRESSED, s_click_mask);
        } else if (db_stab.stable_state) {
            /* Mantenido presionado */
            stab_hold_ms += BTN_SCAN_PERIOD_MS;
            if (stab_hold_ms >= BTN_LONG_PRESS_MS && !stab_long_sent) {
                stab_long_sent = true;
                stab_pending_clicks = 0;
                emit_event(BTN_EVT_STAB_LONG_PRESS, s_click_mask);
            } else if (stab_long_sent && (stab_hold_ms % 2000U == 0U)) {
                ESP_LOGW(TAG, "GPIO 1 (Boton 3) sigue en LOW (0) tras >2 s; verifica que no este en corto a GND.");
            }
        } else if (ch_stab && !db_stab.stable_state) {
            /* Flanco de subida: soltado */
            emit_event(BTN_EVT_STAB_RELEASED, s_click_mask);
            if (!stab_long_sent) {
                stab_pending_clicks++;
                stab_release_elapsed_ms = 0;
            }
        }

        /* Resolucion de 1 toque corto vs 2 toques rapidos */
        if (!db_stab.stable_state && stab_pending_clicks > 0) {
            if (stab_pending_clicks >= 2) {
                stab_pending_clicks = 0;
                emit_event(BTN_EVT_STAB_DOUBLE_PRESS, s_click_mask);
            } else {
                stab_release_elapsed_ms += BTN_SCAN_PERIOD_MS;
                if (stab_release_elapsed_ms >= BTN_DOUBLE_CLICK_MS) {
                    stab_pending_clicks = 0;
                    emit_event(BTN_EVT_STAB_SHORT_PRESS, s_click_mask);
                }
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BTN_SCAN_PERIOD_MS));
    }
}

esp_err_t botones_init(btn_event_cb_t cb)
{
    s_cb = cb;

    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << BTN_LEFT_EXT_GPIO) |
                        (1ULL << BTN_LEFT_BOOT_GPIO) |
                        (1ULL << BTN_RIGHT_CLICK_GPIO) |
                        (1ULL << BTN_STAB_REG_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    return gpio_config(&btn_cfg);
}

void botones_log_diagnostic(void)
{
    int b_left  = gpio_get_level(BTN_LEFT_EXT_GPIO);
    int b_right = gpio_get_level(BTN_RIGHT_CLICK_GPIO);
    int b_stab  = gpio_get_level(BTN_STAB_REG_GPIO);
    int b_boot  = gpio_get_level(BTN_LEFT_BOOT_GPIO);

    ESP_LOGI(TAG, "Estado inicial botones (1=libre, 0=presionado/corto): "
                  "GPIO4(Izq)=%d | GPIO3(Der)=%d | GPIO1(Estab/Reg)=%d | GPIO9(BOOT)=%d",
             b_left, b_right, b_stab, b_boot);

    if (b_left == 0 || b_right == 0 || b_stab == 0) {
        ESP_LOGE(TAG, "ATENCION HARDWARE: boton en LOW (0) al arrancar. "
                      "Verifica que los pulsadores crucen la ranura central (f/e).");
    }
}

uint8_t botones_get_click_mask(void)
{
    return s_click_mask;
}

bool botones_is_stab_pressed(void)
{
    return s_stab_pressed;
}

BaseType_t botones_start_task(void)
{
    return xTaskCreate(task_botones, "task_botones", 3072, NULL, 4, NULL);
}
