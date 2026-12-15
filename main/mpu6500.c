/**
 * @file mpu6500.c
 * @brief Implementacion del driver I2C para MPU-6500 (acelerometro + giroscopio).
 */

#include "mpu6500.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MPU6500_DRV";

static float mpu6500_get_accel_sensitivity(mpu6500_accel_fs_t fs)
{
    switch (fs) {
        case MPU6500_ACCEL_FS_2G:  return MPU6500_ACCEL_SENS_2G;
        case MPU6500_ACCEL_FS_4G:  return MPU6500_ACCEL_SENS_4G;
        case MPU6500_ACCEL_FS_8G:  return MPU6500_ACCEL_SENS_8G;
        case MPU6500_ACCEL_FS_16G: return MPU6500_ACCEL_SENS_16G;
        default:                   return MPU6500_ACCEL_SENS_2G;
    }
}

static float mpu6500_get_gyro_sensitivity(mpu6500_gyro_fs_t fs)
{
    switch (fs) {
        case MPU6500_GYRO_FS_250DPS:  return MPU6500_GYRO_SENS_250DPS;
        case MPU6500_GYRO_FS_500DPS:  return MPU6500_GYRO_SENS_500DPS;
        case MPU6500_GYRO_FS_1000DPS: return MPU6500_GYRO_SENS_1000DPS;
        case MPU6500_GYRO_FS_2000DPS: return MPU6500_GYRO_SENS_2000DPS;
        default:                      return MPU6500_GYRO_SENS_500DPS;
    }
}

esp_err_t mpu6500_write_reg(mpu6500_handle_t *handle, uint8_t reg_addr, uint8_t data)
{
    if (handle == NULL || handle->dev_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t write_buf[2] = { reg_addr, data };
    esp_err_t err = i2c_master_transmit(
        handle->dev_handle,
        write_buf,
        sizeof(write_buf),
        handle->timeout_ms
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error I2C al escribir Reg 0x%02X (Dato 0x%02X): %s",
                 reg_addr, data, esp_err_to_name(err));
    }
    return err;
}

esp_err_t mpu6500_read_regs(mpu6500_handle_t *handle, uint8_t reg_addr, uint8_t *data_buf, size_t len)
{
    if (handle == NULL || handle->dev_handle == NULL || data_buf == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = i2c_master_transmit_receive(
        handle->dev_handle,
        &reg_addr,
        1,
        data_buf,
        len,
        handle->timeout_ms
    );

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error I2C al leer %u byte(s) desde Reg 0x%02X: %s",
                 (unsigned)len, reg_addr, esp_err_to_name(err));
    }
    return err;
}

esp_err_t mpu6500_get_device_id(mpu6500_handle_t *handle, uint8_t *who_am_i)
{
    if (who_am_i == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return mpu6500_read_regs(handle, MPU6500_REG_WHO_AM_I, who_am_i, 1);
}

esp_err_t mpu6500_init(const mpu6500_config_t *config, mpu6500_handle_t *handle)
{
    if (config == NULL || handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err;
    handle->bus_handle = NULL;
    handle->dev_handle = NULL;
    handle->dev_addr = config->dev_addr;
    handle->timeout_ms = (config->timeout_ms > 0) ? config->timeout_ms : 100;
    handle->accel_fs = config->accel_fs;
    handle->gyro_fs = config->gyro_fs;
    handle->accel_sensitivity = mpu6500_get_accel_sensitivity(config->accel_fs);
    handle->gyro_sensitivity = mpu6500_get_gyro_sensitivity(config->gyro_fs);
    handle->gyro_bias.bias_x_dps = 0.0f;
    handle->gyro_bias.bias_y_dps = 0.0f;
    handle->gyro_bias.bias_z_dps = 0.0f;
    handle->initialized = false;

    /* 1. Configurar bus maestro I2C */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = config->i2c_port,
        .sda_io_num = config->sda_io_num,
        .scl_io_num = config->scl_io_num,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    err = i2c_new_master_bus(&bus_cfg, &handle->bus_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Fallo al crear el bus maestro I2C: %s", esp_err_to_name(err));
        return err;
    }

    /* 2. Verificar presencia fisica en el bus */
    err = i2c_master_probe(handle->bus_handle, config->dev_addr, handle->timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se detecto ACK en la direccion I2C 0x%02X: %s",
                 config->dev_addr, esp_err_to_name(err));
        i2c_del_master_bus(handle->bus_handle);
        handle->bus_handle = NULL;
        return ESP_ERR_NOT_FOUND;
    }

    /* 3. Registrar dispositivo esclavo */
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->dev_addr,
        .scl_speed_hz = config->scl_speed_hz,
    };

    err = i2c_master_bus_add_device(handle->bus_handle, &dev_cfg, &handle->dev_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Fallo al agregar dispositivo al bus I2C: %s", esp_err_to_name(err));
        i2c_del_master_bus(handle->bus_handle);
        handle->bus_handle = NULL;
        return err;
    }

    /* 4. Verificar WHO_AM_I (0x75) */
    uint8_t id = 0;
    err = mpu6500_get_device_id(handle, &id);
    if (err != ESP_OK) {
        mpu6500_deinit(handle);
        return err;
    }

    ESP_LOGI(TAG, "Registro WHO_AM_I (0x75) leido: 0x%02X", id);
    if (id != MPU6500_WHO_AM_I_VAL) {
        ESP_LOGE(TAG, "ID inesperado (0x%02X). Se esperaba 0x%02X para MPU-6500.",
                 id, MPU6500_WHO_AM_I_VAL);
        mpu6500_deinit(handle);
        return ESP_ERR_INVALID_RESPONSE;
    }

    /* 5. Despertar sensor y seleccionar PLL (PWR_MGMT_1 = 0x01) */
    err = mpu6500_write_reg(handle, MPU6500_REG_PWR_MGMT_1, MPU6500_PWR1_CLKSEL_PLL);
    if (err != ESP_OK) {
        mpu6500_deinit(handle);
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    /* 6. Filtro pasa-bajos digital (DLPF) del giroscopio: ~41 Hz (CONFIG = 0x03) */
    err = mpu6500_write_reg(handle, MPU6500_REG_CONFIG, 0x03);
    if (err != ESP_OK) {
        mpu6500_deinit(handle);
        return err;
    }

    /* 7. Tasa de muestreo interna: 1 kHz / (1 + 9) = 100 Hz */
    err = mpu6500_write_reg(handle, MPU6500_REG_SMPLRT_DIV, 0x09);
    if (err != ESP_OK) {
        mpu6500_deinit(handle);
        return err;
    }

    /* 8. Rango del giroscopio (GYRO_CONFIG = 0x1B) */
    err = mpu6500_write_reg(handle, MPU6500_REG_GYRO_CONFIG, (uint8_t)config->gyro_fs);
    if (err != ESP_OK) {
        mpu6500_deinit(handle);
        return err;
    }

    /* 9. Rango y DLPF del acelerometro */
    err = mpu6500_write_reg(handle, MPU6500_REG_ACCEL_CONFIG, (uint8_t)config->accel_fs);
    if (err != ESP_OK) {
        mpu6500_deinit(handle);
        return err;
    }
    err = mpu6500_write_reg(handle, MPU6500_REG_ACCEL_CONFIG_2, 0x03);
    if (err != ESP_OK) {
        mpu6500_deinit(handle);
        return err;
    }

    handle->initialized = true;
    ESP_LOGI(TAG, "MPU-6500 listo en 0x%02X (Gyro: %.1f LSB/dps | Accel: %.0f LSB/g)",
             handle->dev_addr, handle->gyro_sensitivity, handle->accel_sensitivity);

    return ESP_OK;
}

esp_err_t mpu6500_read_accel(mpu6500_handle_t *handle, mpu6500_accel_data_t *accel)
{
    if (handle == NULL || !handle->initialized || accel == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t raw_buf[6] = {0};
    esp_err_t err = mpu6500_read_regs(handle, MPU6500_REG_ACCEL_XOUT_H, raw_buf, sizeof(raw_buf));
    if (err != ESP_OK) {
        return err;
    }

    accel->raw_x = (int16_t)((raw_buf[0] << 8) | raw_buf[1]);
    accel->raw_y = (int16_t)((raw_buf[2] << 8) | raw_buf[3]);
    accel->raw_z = (int16_t)((raw_buf[4] << 8) | raw_buf[5]);

    accel->ax_g = (float)accel->raw_x / handle->accel_sensitivity;
    accel->ay_g = (float)accel->raw_y / handle->accel_sensitivity;
    accel->az_g = (float)accel->raw_z / handle->accel_sensitivity;

    return ESP_OK;
}

esp_err_t mpu6500_read_gyro(mpu6500_handle_t *handle, mpu6500_gyro_data_t *gyro)
{
    if (handle == NULL || !handle->initialized || gyro == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t raw_buf[6] = {0};
    esp_err_t err = mpu6500_read_regs(handle, MPU6500_REG_GYRO_XOUT_H, raw_buf, sizeof(raw_buf));
    if (err != ESP_OK) {
        return err;
    }

    gyro->raw_x = (int16_t)((raw_buf[0] << 8) | raw_buf[1]);
    gyro->raw_y = (int16_t)((raw_buf[2] << 8) | raw_buf[3]);
    gyro->raw_z = (int16_t)((raw_buf[4] << 8) | raw_buf[5]);

    gyro->gx_dps = ((float)gyro->raw_x / handle->gyro_sensitivity) - handle->gyro_bias.bias_x_dps;
    gyro->gy_dps = ((float)gyro->raw_y / handle->gyro_sensitivity) - handle->gyro_bias.bias_y_dps;
    gyro->gz_dps = ((float)gyro->raw_z / handle->gyro_sensitivity) - handle->gyro_bias.bias_z_dps;

    return ESP_OK;
}

esp_err_t mpu6500_calibrate_gyro(mpu6500_handle_t *handle, size_t samples, uint32_t delay_ms)
{
    if (handle == NULL || !handle->initialized || samples == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Reiniciar bias previo para medir el offset real */
    handle->gyro_bias.bias_x_dps = 0.0f;
    handle->gyro_bias.bias_y_dps = 0.0f;
    handle->gyro_bias.bias_z_dps = 0.0f;

    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    size_t valid = 0;

    for (size_t i = 0; i < samples; i++) {
        mpu6500_gyro_data_t g;
        if (mpu6500_read_gyro(handle, &g) == ESP_OK) {
            sum_x += g.gx_dps;
            sum_y += g.gy_dps;
            sum_z += g.gz_dps;
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }

    if (valid == 0) {
        return ESP_FAIL;
    }

    handle->gyro_bias.bias_x_dps = (float)(sum_x / (double)valid);
    handle->gyro_bias.bias_y_dps = (float)(sum_y / (double)valid);
    handle->gyro_bias.bias_z_dps = (float)(sum_z / (double)valid);

    ESP_LOGI(TAG, "Calibracion giroscopio OK (%u muestras) -> Bias(dps) X:%+.2f Y:%+.2f Z:%+.2f",
             (unsigned)valid,
             handle->gyro_bias.bias_x_dps,
             handle->gyro_bias.bias_y_dps,
             handle->gyro_bias.bias_z_dps);

    return ESP_OK;
}

esp_err_t mpu6500_check_health(mpu6500_handle_t *handle)
{
    if (handle == NULL || !handle->initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t who = 0, pwr1 = 0, gcfg = 0;
    esp_err_t err = mpu6500_read_regs(handle, MPU6500_REG_WHO_AM_I, &who, 1);
    if (err != ESP_OK) return err;
    if (who != MPU6500_WHO_AM_I_VAL) {
        ESP_LOGW(TAG, "Salud MPU-6500 fallo: WHO_AM_I=0x%02X (esperado 0x%02X)", who, MPU6500_WHO_AM_I_VAL);
        return ESP_ERR_INVALID_RESPONSE;
    }

    err = mpu6500_read_regs(handle, MPU6500_REG_PWR_MGMT_1, &pwr1, 1);
    if (err != ESP_OK) return err;
    if (pwr1 & MPU6500_PWR1_SLEEP) {
        ESP_LOGW(TAG, "Salud MPU-6500 fallo: chip en modo SLEEP (PWR_MGMT_1=0x%02X, posible falso contacto)", pwr1);
        return ESP_ERR_INVALID_STATE;
    }

    err = mpu6500_read_regs(handle, MPU6500_REG_GYRO_CONFIG, &gcfg, 1);
    if (err != ESP_OK) return err;
    if ((gcfg & 0x18) != ((uint8_t)handle->gyro_fs & 0x18)) {
        ESP_LOGW(TAG, "Salud MPU-6500 fallo: GYRO_CONFIG=0x%02X (esperado 0x%02X)", gcfg, (uint8_t)handle->gyro_fs);
        return ESP_ERR_INVALID_STATE;
    }

    return ESP_OK;
}

esp_err_t mpu6500_soft_reset(mpu6500_handle_t *handle)
{
    if (handle == NULL || handle->dev_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Reset interno de todos los registros del chip */
    esp_err_t err = mpu6500_write_reg(handle, MPU6500_REG_PWR_MGMT_1, MPU6500_PWR1_DEVICE_RESET);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(100));

    /* Despertar y volver a aplicar toda la configuracion */
    if ((err = mpu6500_write_reg(handle, MPU6500_REG_PWR_MGMT_1, MPU6500_PWR1_CLKSEL_PLL)) != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(20));
    if ((err = mpu6500_write_reg(handle, MPU6500_REG_CONFIG, 0x03)) != ESP_OK) return err;
    if ((err = mpu6500_write_reg(handle, MPU6500_REG_SMPLRT_DIV, 0x09)) != ESP_OK) return err;
    if ((err = mpu6500_write_reg(handle, MPU6500_REG_GYRO_CONFIG, (uint8_t)handle->gyro_fs)) != ESP_OK) return err;
    if ((err = mpu6500_write_reg(handle, MPU6500_REG_ACCEL_CONFIG, (uint8_t)handle->accel_fs)) != ESP_OK) return err;
    if ((err = mpu6500_write_reg(handle, MPU6500_REG_ACCEL_CONFIG_2, 0x03)) != ESP_OK) return err;

    ESP_LOGI(TAG, "Soft reset y reconfiguracion del MPU-6500 completados.");
    return ESP_OK;
}

esp_err_t mpu6500_read_temperature(mpu6500_handle_t *handle, float *temp_c)
{
    if (handle == NULL || !handle->initialized || temp_c == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t raw_buf[2] = {0};
    esp_err_t err = mpu6500_read_regs(handle, MPU6500_REG_TEMP_OUT_H, raw_buf, sizeof(raw_buf));
    if (err != ESP_OK) {
        return err;
    }

    int16_t raw_temp = (int16_t)((raw_buf[0] << 8) | raw_buf[1]);
    *temp_c = ((float)raw_temp / 333.87f) + 21.0f;
    return ESP_OK;
}

esp_err_t mpu6500_deinit(mpu6500_handle_t *handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (handle->dev_handle != NULL) {
        i2c_master_bus_rm_device(handle->dev_handle);
        handle->dev_handle = NULL;
    }
    if (handle->bus_handle != NULL) {
        i2c_del_master_bus(handle->bus_handle);
        handle->bus_handle = NULL;
    }
    handle->initialized = false;
    return ESP_OK;
}
