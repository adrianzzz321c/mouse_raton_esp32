/**
 * @file procesamiento.c
 * @brief Implementacion del pipeline de procesamiento de senal del Air Mouse.
 */

#include "procesamiento.h"
#include <math.h>
#include <string.h>
#include "esp_log.h"

static const char *TAG = "PROCESAMIENTO";

static const float s_speed_levels[3] = { 0.70f, 1.00f, 1.40f };
static const char *s_speed_names[3]  = { "PRECISION (0.7x)", "NORMAL (1.0x)", "RAPIDO (1.4x)" };

static int8_t clamp_i8(int32_t value)
{
    if (value > 127)  return 127;
    if (value < -127) return -127;
    return (int8_t)value;
}

static float apply_soft_deadzone(float v, float deadzone)
{
    if (v > deadzone)  return v - deadzone;
    if (v < -deadzone) return v + deadzone;
    return 0.0f;
}

void proc_init(proc_ctx_t *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
    float rad = PROC_HAND_ROTATION_DEG * (3.14159265f / 180.0f);
    ctx->rot_cos = cosf(rad);
    ctx->rot_sin = sinf(rad);
    ctx->speed_level = 1; /* NORMAL (1.0x) */
}

void proc_reset_filters(proc_ctx_t *ctx)
{
    ctx->filt_x = 0.0f;
    ctx->filt_y = 0.0f;
    ctx->rem_x = 0.0f;
    ctx->rem_y = 0.0f;
    ctx->still_ticks = 0;
    ctx->ref_init = false;
}

int proc_cycle_speed_level(proc_ctx_t *ctx)
{
    ctx->speed_level = (ctx->speed_level + 1) % 3;
    return ctx->speed_level;
}

float proc_get_speed_multiplier(const proc_ctx_t *ctx)
{
    return s_speed_levels[ctx->speed_level % 3];
}

const char *proc_get_speed_name(const proc_ctx_t *ctx)
{
    return s_speed_names[ctx->speed_level % 3];
}

void proc_update(proc_ctx_t *ctx,
                 mpu6500_handle_t *mpu,
                 mpu6500_gyro_data_t *g,
                 const mpu6500_accel_data_t *a,
                 float dt_s,
                 bool stabilized,
                 proc_output_t *out)
{
    out->dx = 0;
    out->dy = 0;
    out->auto_zero_applied = false;

    if (dt_s < 0.005f) dt_s = 0.005f;
    if (dt_s > 0.050f) dt_s = 0.050f;

    /* 1. Detector de reposo real (gyro + acelerometro) y Auto-Zero dinamico */
    float uncal_gx = (float)g->raw_x / mpu->gyro_sensitivity;
    float uncal_gy = (float)g->raw_y / mpu->gyro_sensitivity;
    float uncal_gz = (float)g->raw_z / mpu->gyro_sensitivity;

    if (!ctx->ref_init) {
        ctx->ref_gx = uncal_gx; ctx->ref_gy = uncal_gy; ctx->ref_gz = uncal_gz;
        ctx->ref_ax = a->ax_g;  ctx->ref_ay = a->ay_g;  ctx->ref_az = a->az_g;
        ctx->still_sum_x = uncal_gx;
        ctx->still_sum_y = uncal_gy;
        ctx->still_sum_z = uncal_gz;
        ctx->still_ticks = 1;
        ctx->ref_init = true;
    } else {
        bool is_still =
            (fabsf(uncal_gx - ctx->ref_gx) <= PROC_STILL_GYRO_TOL_DPS) &&
            (fabsf(uncal_gy - ctx->ref_gy) <= PROC_STILL_GYRO_TOL_DPS) &&
            (fabsf(uncal_gz - ctx->ref_gz) <= PROC_STILL_GYRO_TOL_DPS) &&
            (fabsf(a->ax_g - ctx->ref_ax) <= PROC_STILL_ACCEL_TOL_G) &&
            (fabsf(a->ay_g - ctx->ref_ay) <= PROC_STILL_ACCEL_TOL_G) &&
            (fabsf(a->az_g - ctx->ref_az) <= PROC_STILL_ACCEL_TOL_G);

        if (is_still) {
            ctx->still_sum_x += uncal_gx;
            ctx->still_sum_y += uncal_gy;
            ctx->still_sum_z += uncal_gz;
            ctx->still_ticks++;

            if (ctx->still_ticks >= PROC_STILL_TICKS_REQ) {
                float avg_x = (float)(ctx->still_sum_x / (double)ctx->still_ticks);
                float avg_y = (float)(ctx->still_sum_y / (double)ctx->still_ticks);
                float avg_z = (float)(ctx->still_sum_z / (double)ctx->still_ticks);

                float err_x = fabsf(avg_x - mpu->gyro_bias.bias_x_dps);
                float err_y = fabsf(avg_y - mpu->gyro_bias.bias_y_dps);
                float err_z = fabsf(avg_z - mpu->gyro_bias.bias_z_dps);

                if (err_x > 0.8f || err_y > 0.8f || err_z > 0.8f) {
                    mpu->gyro_bias.bias_x_dps = avg_x;
                    mpu->gyro_bias.bias_y_dps = avg_y;
                    mpu->gyro_bias.bias_z_dps = avg_z;
                    ctx->filt_x = 0.0f; ctx->filt_y = 0.0f;
                    ctx->rem_x = 0.0f;  ctx->rem_y = 0.0f;
                    out->auto_zero_applied = true;
                    ESP_LOGI(TAG, "Auto-Zero aplicado -> Bias X:%+.2f Y:%+.2f Z:%+.2f",
                             avg_x, avg_y, avg_z);
                } else {
                    mpu->gyro_bias.bias_x_dps += 0.35f * (avg_x - mpu->gyro_bias.bias_x_dps);
                    mpu->gyro_bias.bias_y_dps += 0.35f * (avg_y - mpu->gyro_bias.bias_y_dps);
                    mpu->gyro_bias.bias_z_dps += 0.35f * (avg_z - mpu->gyro_bias.bias_z_dps);
                }

                g->gx_dps = uncal_gx - mpu->gyro_bias.bias_x_dps;
                g->gy_dps = uncal_gy - mpu->gyro_bias.bias_y_dps;
                g->gz_dps = uncal_gz - mpu->gyro_bias.bias_z_dps;

                ctx->ref_gx = uncal_gx; ctx->ref_gy = uncal_gy; ctx->ref_gz = uncal_gz;
                ctx->ref_ax = a->ax_g;  ctx->ref_ay = a->ay_g;  ctx->ref_az = a->az_g;
                ctx->still_sum_x = 0.0; ctx->still_sum_y = 0.0; ctx->still_sum_z = 0.0;
                ctx->still_ticks = 0;
            }
        } else {
            ctx->ref_gx = uncal_gx; ctx->ref_gy = uncal_gy; ctx->ref_gz = uncal_gz;
            ctx->ref_ax = a->ax_g;  ctx->ref_ay = a->ay_g;  ctx->ref_az = a->az_g;
            ctx->still_sum_x = uncal_gx;
            ctx->still_sum_y = uncal_gy;
            ctx->still_sum_z = uncal_gz;
            ctx->still_ticks = 1;
        }
    }

    /* 2. Desacoplamiento 2D (+10.8 deg) en el plano (GZ, GX), ignorando GY (roll) */
    float raw_vx = (ctx->rot_cos * g->gz_dps - ctx->rot_sin * g->gx_dps) * PROC_SIGN_X;
    float raw_vy = (ctx->rot_sin * g->gz_dps + ctx->rot_cos * g->gx_dps) * PROC_SIGN_Y;

    /* 3. Parametros diferenciados segun estado ACTIVO vs ESTABILIZADO */
    float alpha = stabilized ? PROC_STAB_EMA_ALPHA    : PROC_ACTIVE_EMA_ALPHA;
    float dz_x  = stabilized ? PROC_STAB_DEADZONE_X   : PROC_ACTIVE_DEADZONE_X;
    float dz_y  = stabilized ? PROC_STAB_DEADZONE_Y   : PROC_ACTIVE_DEADZONE_Y;

    /* 4. Filtro pasa-bajos EMA */
    ctx->filt_x = alpha * raw_vx + (1.0f - alpha) * ctx->filt_x;
    ctx->filt_y = alpha * raw_vy + (1.0f - alpha) * ctx->filt_y;

    /* 5. Zona muerta suave independiente por eje */
    float vx = apply_soft_deadzone(ctx->filt_x, dz_x);
    float vy = apply_soft_deadzone(ctx->filt_y, dz_y);

    if (vx == 0.0f) ctx->rem_x = 0.0f;
    if (vy == 0.0f) ctx->rem_y = 0.0f;

    /* 6. Ganancia y aceleracion progresiva */
    float mult = proc_get_speed_multiplier(ctx);
    if (stabilized) {
        /* En modo ESTABILIZADO: respuesta lineal de alta precision sin saltos */
        mult *= PROC_STAB_SCALE;
    } else {
        float speed_dps = sqrtf(vx * vx + vy * vy);
        float extra = speed_dps / PROC_ACCEL_DIV_DPS;
        if (extra > PROC_ACCEL_MAX_EXTRA) extra = PROC_ACCEL_MAX_EXTRA;
        mult *= (1.0f + extra);
    }

    /* 7. Acumulador sub-pixel con dt real */
    ctx->rem_x += vx * dt_s * PROC_ACTIVE_PPD_X * mult;
    ctx->rem_y += vy * dt_s * PROC_ACTIVE_PPD_Y * mult;

    int32_t step_x = (int32_t)truncf(ctx->rem_x);
    int32_t step_y = (int32_t)truncf(ctx->rem_y);
    ctx->rem_x -= (float)step_x;
    ctx->rem_y -= (float)step_y;

    out->dx = clamp_i8(step_x);
    out->dy = clamp_i8(step_y);
}
