/**
 * @file mpu6500.h
 * @brief Driver I2C para el sensor inercial MPU-6500 (acelerometro + giroscopio) en ESP-IDF v6.1.
 *
 * Extiende el driver propio de Sistemas Embebidos I (IMT-222) añadiendo soporte
 * completo del giroscopio (configuracion de rango, DLPF, lectura burst y calibracion de bias)
 * para aplicacion de Air Mouse BLE HID en ESP32-C3 SuperMini.
 */

#ifndef MPU6500_H
#define MPU6500_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. DIRECCIONES I2C DEL DISPOSITIVO
 * ========================================================================= */
#define MPU6500_I2C_ADDR_AD0_LOW     0x68  /**< AD0 = GND */
#define MPU6500_I2C_ADDR_AD0_HIGH    0x69  /**< AD0 = VCC */

/* =========================================================================
 * 2. MAPA DE REGISTROS (MPU-6500 Register Map Rev 2.1)
 * ========================================================================= */
#define MPU6500_REG_SMPLRT_DIV       0x19  /**< Divisor de frecuencia de muestreo */
#define MPU6500_REG_CONFIG           0x1A  /**< Configuracion DLPF del giroscopio */
#define MPU6500_REG_GYRO_CONFIG      0x1B  /**< Configuracion de rango del giroscopio */
#define MPU6500_REG_ACCEL_CONFIG     0x1C  /**< Configuracion de rango del acelerometro */
#define MPU6500_REG_ACCEL_CONFIG_2   0x1D  /**< DLPF del acelerometro */

/* Salida del acelerometro (6 bytes, 16-bit signed Big-Endian) */
#define MPU6500_REG_ACCEL_XOUT_H     0x3B
#define MPU6500_REG_ACCEL_XOUT_L     0x3C
#define MPU6500_REG_ACCEL_YOUT_H     0x3D
#define MPU6500_REG_ACCEL_YOUT_L     0x3E
#define MPU6500_REG_ACCEL_ZOUT_H     0x3F
#define MPU6500_REG_ACCEL_ZOUT_L     0x40

/* Salida de temperatura interna */
#define MPU6500_REG_TEMP_OUT_H       0x41
#define MPU6500_REG_TEMP_OUT_L       0x42

/* Salida del giroscopio (6 bytes, 16-bit signed Big-Endian) */
#define MPU6500_REG_GYRO_XOUT_H      0x43
#define MPU6500_REG_GYRO_XOUT_L      0x44
#define MPU6500_REG_GYRO_YOUT_H      0x45
#define MPU6500_REG_GYRO_YOUT_L      0x46
#define MPU6500_REG_GYRO_ZOUT_H      0x47
#define MPU6500_REG_GYRO_ZOUT_L      0x48

/* Gestion de energia e identificacion */
#define MPU6500_REG_PWR_MGMT_1       0x6B
#define MPU6500_REG_WHO_AM_I         0x75

/* =========================================================================
 * 3. CONSTANTES Y SENSIBILIDADES
 * ========================================================================= */
#define MPU6500_WHO_AM_I_VAL         0x70

#define MPU6500_PWR1_DEVICE_RESET    (1 << 7)
#define MPU6500_PWR1_SLEEP           (1 << 6)
#define MPU6500_PWR1_CLKSEL_PLL      0x01

/* Sensibilidad del acelerometro en LSB/g */
#define MPU6500_ACCEL_SENS_2G        16384.0f
#define MPU6500_ACCEL_SENS_4G        8192.0f
#define MPU6500_ACCEL_SENS_8G        4096.0f
#define MPU6500_ACCEL_SENS_16G       2048.0f

/* Sensibilidad del giroscopio en LSB/(deg/s) */
#define MPU6500_GYRO_SENS_250DPS     131.0f
#define MPU6500_GYRO_SENS_500DPS     65.5f
#define MPU6500_GYRO_SENS_1000DPS    32.8f
#define MPU6500_GYRO_SENS_2000DPS    16.4f

/* =========================================================================
 * 4. TIPOS Y ESTRUCTURAS
 * ========================================================================= */
typedef enum {
    MPU6500_ACCEL_FS_2G  = 0x00,
    MPU6500_ACCEL_FS_4G  = 0x08,
    MPU6500_ACCEL_FS_8G  = 0x10,
    MPU6500_ACCEL_FS_16G = 0x18
} mpu6500_accel_fs_t;

typedef enum {
    MPU6500_GYRO_FS_250DPS  = 0x00,
    MPU6500_GYRO_FS_500DPS  = 0x08,
    MPU6500_GYRO_FS_1000DPS = 0x10,
    MPU6500_GYRO_FS_2000DPS = 0x18
} mpu6500_gyro_fs_t;

typedef struct {
    i2c_port_num_t i2c_port;
    int sda_io_num;
    int scl_io_num;
    uint8_t dev_addr;
    uint32_t scl_speed_hz;
    mpu6500_accel_fs_t accel_fs;
    mpu6500_gyro_fs_t gyro_fs;
    uint32_t timeout_ms;
} mpu6500_config_t;

typedef struct {
    float bias_x_dps;
    float bias_y_dps;
    float bias_z_dps;
} mpu6500_gyro_bias_t;

typedef struct {
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    uint8_t dev_addr;
    uint32_t timeout_ms;
    mpu6500_accel_fs_t accel_fs;
    mpu6500_gyro_fs_t gyro_fs;
    float accel_sensitivity;
    float gyro_sensitivity;
    mpu6500_gyro_bias_t gyro_bias;
    bool initialized;
} mpu6500_handle_t;

typedef struct {
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    float ax_g;
    float ay_g;
    float az_g;
} mpu6500_accel_data_t;

typedef struct {
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;
    float gx_dps;   /**< Velocidad angular X en grados/segundo (ya sin bias) */
    float gy_dps;   /**< Velocidad angular Y en grados/segundo (ya sin bias) */
    float gz_dps;   /**< Velocidad angular Z en grados/segundo (ya sin bias) */
} mpu6500_gyro_data_t;

/* =========================================================================
 * 5. PROTOTIPOS PUBLICOS
 * ========================================================================= */
esp_err_t mpu6500_init(const mpu6500_config_t *config, mpu6500_handle_t *handle);
esp_err_t mpu6500_write_reg(mpu6500_handle_t *handle, uint8_t reg_addr, uint8_t data);
esp_err_t mpu6500_read_regs(mpu6500_handle_t *handle, uint8_t reg_addr, uint8_t *data_buf, size_t len);
esp_err_t mpu6500_get_device_id(mpu6500_handle_t *handle, uint8_t *who_am_i);
esp_err_t mpu6500_read_accel(mpu6500_handle_t *handle, mpu6500_accel_data_t *accel);
esp_err_t mpu6500_read_gyro(mpu6500_handle_t *handle, mpu6500_gyro_data_t *gyro);
esp_err_t mpu6500_calibrate_gyro(mpu6500_handle_t *handle, size_t samples, uint32_t delay_ms);
esp_err_t mpu6500_check_health(mpu6500_handle_t *handle);
esp_err_t mpu6500_soft_reset(mpu6500_handle_t *handle);
esp_err_t mpu6500_read_temperature(mpu6500_handle_t *handle, float *temp_c);
esp_err_t mpu6500_deinit(mpu6500_handle_t *handle);

#ifdef __cplusplus
}
#endif

#endif /* MPU6500_H */
