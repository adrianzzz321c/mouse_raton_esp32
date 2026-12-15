/**
 * @file procesamiento.h
 * @brief Modulo de procesamiento de senal inercial para Air Mouse en el dorso de la mano.
 *
 * Implementa:
 *  - Desacoplamiento 2D (+10.8 deg) en el plano (GZ, GX) descartando GY (roll/temblor)
 *  - Filtro pasa-bajos exponencial (EMA) adaptable segun modo ACTIVO vs ESTABILIZADO
 *  - Zona muerta suave independiente por eje calibrada al temblor real en el aire
 *  - Curva de aceleracion progresiva (en modo ACTIVO) y precision lineal (en modo ESTABILIZADO)
 *  - Acumulador sub-pixel con dt real y limitacion int8 [-127, 127]
 *  - Detector de reposo real (gyro + acelerometro) con Auto-Zero dinamico
 */

#ifndef PROCESAMIENTO_H
#define PROCESAMIENTO_H

#include <stdint.h>
#include <stdbool.h>
#include "mpu6500.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Parametros calibrados experimentalmente para el anillo definitivo (PCB Esp_MPU):
 *  - Chip MPU-6500 hacia arriba (+Z arriba), pines a la derecha (+X hacia el pulgar, +Y hacia USB-C/muñeca)
 *  - USB-C del ESP32-C3 apuntando hacia el dorsal de la mano (rotado 180° en Z respecto al prototipo inicial)
 *  - Giro derecha -> gz < 0 -> dx > 0 (PROC_SIGN_X = -1.0f)
 *  - Subir dedos  -> gx < 0 -> dy < 0 (PROC_SIGN_Y = +1.0f)
 *  - Angulo anatomico reflejado por rotacion 180° en Z: -10.8 deg
 */
#define PROC_SIGN_X                 (-1.0f)
#define PROC_SIGN_Y                 (+1.0f)
#define PROC_HAND_ROTATION_DEG      (-10.8f)

/* Modo ACTIVO (operacion normal fluida) */
#define PROC_ACTIVE_PPD_X           34.0f   /* Pixeles por grado en X */
#define PROC_ACTIVE_PPD_Y           22.0f   /* Pixeles por grado en Y */
#define PROC_ACTIVE_EMA_ALPHA       0.35f   /* Filtro EMA a 50 Hz */
#define PROC_ACTIVE_DEADZONE_X      2.8f    /* deg/s */
#define PROC_ACTIVE_DEADZONE_Y      4.2f    /* deg/s */
#define PROC_ACCEL_DIV_DPS          180.0f
#define PROC_ACCEL_MAX_EXTRA        0.75f   /* Hasta 1.75x en movimientos amplios */

/* Modo ESTABILIZADO (precision quirurgica anti-temblor) */
#define PROC_STAB_SCALE             0.45f   /* Reduce velocidad a 45% sin aceleracion brusca */
#define PROC_STAB_EMA_ALPHA         0.18f   /* Filtrado fuerte anti-temblor */
#define PROC_STAB_DEADZONE_X        4.5f    /* deg/s */
#define PROC_STAB_DEADZONE_Y        6.2f    /* deg/s */

/* Auto-Zero dinamico (calibrado para uso inalambrico en el dedo y deriva por voltaje/temperatura) */
#define PROC_STILL_GYRO_TOL_DPS     2.5f    /* Tolera micro-temblor en la mano y rizado de bateria 9V */
#define PROC_STILL_ACCEL_TOL_G      0.065f  /* Confirma que la mano no esta rotando respecto a gravedad */
#define PROC_STILL_TICKS_REQ        35      /* 35 * 20 ms = 0.7 s en reposo relativo */

typedef struct {
    float rot_cos;
    float rot_sin;
    float filt_x;
    float filt_y;
    float rem_x;
    float rem_y;

    /* Perfiles de sensibilidad seleccionables con doble toque */
    int speed_level;            /* 0: 0.7x, 1: 1.0x, 2: 1.4x */

    /* Estado del detector de reposo (Auto-Zero dinamico) */
    float ref_gx, ref_gy, ref_gz;
    float ref_ax, ref_ay, ref_az;
    double still_sum_x, still_sum_y, still_sum_z;
    uint32_t still_ticks;
    bool ref_init;
} proc_ctx_t;

typedef struct {
    int8_t dx;
    int8_t dy;
    bool auto_zero_applied;
} proc_output_t;

void proc_init(proc_ctx_t *ctx);
void proc_reset_filters(proc_ctx_t *ctx);
int  proc_cycle_speed_level(proc_ctx_t *ctx);
float proc_get_speed_multiplier(const proc_ctx_t *ctx);
const char *proc_get_speed_name(const proc_ctx_t *ctx);

/**
 * @brief Actualiza Auto-Zero dinamico y calcula desplazamiento (dx, dy) del cursor.
 *
 * @param[in,out] ctx         Contexto del procesador de senal.
 * @param[in,out] mpu         Handle del sensor (para leer sensibilidad y actualizar gyro_bias).
 * @param[in,out] g           Lectura del giroscopio (se recalcula si se aplico Auto-Zero).
 * @param[in]     a           Lectura del acelerometro (para confirmar reposo real).
 * @param[in]     dt_s        Intervalo real de muestreo en segundos.
 * @param[in]     stabilized  `true` para modo ESTABILIZADO, `false` para modo ACTIVO.
 * @param[out]    out         Desplazamiento cuantizado (dx, dy) listo para HID Mouse.
 */
void proc_update(proc_ctx_t *ctx,
                 mpu6500_handle_t *mpu,
                 mpu6500_gyro_data_t *g,
                 const mpu6500_accel_data_t *a,
                 float dt_s,
                 bool stabilized,
                 proc_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* PROCESAMIENTO_H */
