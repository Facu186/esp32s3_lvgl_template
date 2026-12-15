#include "bsp_imu.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "bsp_imu";

/* Registros del QMI8658 (hoja de datos) */
#define QMI_WHO_AM_I     0x00   /* debe valer 0x05 */
#define QMI_CTRL1        0x02   /* bit6: auto-incremento de direccion */
#define QMI_CTRL2        0x03   /* acelerometro: rango [6:4] y frecuencia [3:0] */
#define QMI_CTRL7        0x08   /* bit0: habilita acelerometro */
#define QMI_AX_L         0x35   /* AX_L, AX_H, AY_L, AY_H, AZ_L, AZ_H */
#define QMI_RESET        0x60   /* escribir 0xB0 = reset por software */

#define QMI_ID           0x05
#define QMI_CTRL2_4G_117HZ  0x16   /* rango +-4 g (001), ODR ~117 Hz (0110) */
#define QMI_LSB_POR_G       8192.0f /* +-4 g -> 8192 LSB/g */

#define I2C_TIMEOUT_MS   50

static i2c_master_dev_handle_t s_dev = NULL;
static bool s_ok = false;

static esp_err_t escribir(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t leer(uint8_t reg, uint8_t *datos, size_t n)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, datos, n, I2C_TIMEOUT_MS);
}

esp_err_t bsp_imu_init(i2c_master_bus_handle_t bus_handle)
{
    const uint8_t direcciones[] = { 0x6B, 0x6A };
    uint8_t dir = 0;
    for (int i = 0; i < 2; i++) {
        if (i2c_master_probe(bus_handle, direcciones[i], I2C_TIMEOUT_MS) == ESP_OK) {
            dir = direcciones[i];
            break;
        }
    }
    if (dir == 0) {
        ESP_LOGW(TAG, "QMI8658 no encontrado en 0x6B ni 0x6A");
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = dir,
        .scl_speed_hz = 400000,
    };
    esp_err_t err = i2c_master_bus_add_device(bus_handle, &cfg, &s_dev);
    if (err != ESP_OK) return err;

    uint8_t id = 0;
    err = leer(QMI_WHO_AM_I, &id, 1);
    if (err != ESP_OK || id != QMI_ID) {
        ESP_LOGW(TAG, "WHO_AM_I = 0x%02X (se esperaba 0x05)", id);
        return ESP_ERR_INVALID_RESPONSE;
    }

    escribir(QMI_RESET, 0xB0);                    /* reset */
    vTaskDelay(pdMS_TO_TICKS(20));
    err  = escribir(QMI_CTRL1, 0x40);             /* auto-incremento, little endian */
    err |= escribir(QMI_CTRL2, QMI_CTRL2_4G_117HZ);
    err |= escribir(QMI_CTRL7, 0x01);             /* solo acelerometro */
    if (err != ESP_OK) return ESP_FAIL;
    vTaskDelay(pdMS_TO_TICKS(20));

    s_ok = true;
    ESP_LOGI(TAG, "QMI8658 listo en 0x%02X", dir);
    return ESP_OK;
}

bool bsp_imu_ok(void)
{
    return s_ok;
}

esp_err_t bsp_imu_leer_acel(float *ax, float *ay, float *az)
{
    if (!s_ok) return ESP_ERR_INVALID_STATE;
    uint8_t d[6];
    esp_err_t err = leer(QMI_AX_L, d, sizeof(d));
    if (err != ESP_OK) return err;
    *ax = (int16_t)(d[0] | (d[1] << 8)) / QMI_LSB_POR_G;
    *ay = (int16_t)(d[2] | (d[3] << 8)) / QMI_LSB_POR_G;
    *az = (int16_t)(d[4] | (d[5] << 8)) / QMI_LSB_POR_G;
    return ESP_OK;
}
