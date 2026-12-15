#ifndef __BSP_IMU_H__
#define __BSP_IMU_H__

#include <stdbool.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

/**
 * Acelerometro QMI8658 (en el mismo bus I2C que el tactil).
 * Solo se usa el acelerometro (rango +-4 g); el giroscopo queda apagado.
 */

#ifdef __cplusplus
extern "C" {
#endif

/** Inicializa el QMI8658. Devuelve ESP_OK si lo encontro (direccion 0x6B o 0x6A). */
esp_err_t bsp_imu_init(i2c_master_bus_handle_t bus_handle);

/** true si el sensor se inicializo bien. */
bool bsp_imu_ok(void);

/** Lee la aceleracion en g (ejes del chip). Devuelve ESP_OK si la lectura salio bien. */
esp_err_t bsp_imu_leer_acel(float *ax, float *ay, float *az);

#ifdef __cplusplus
}
#endif

#endif // __BSP_IMU_H__
