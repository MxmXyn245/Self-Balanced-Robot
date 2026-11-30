#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
	float ax_g;		// Прискорення по осі X (в одиницях g)
	float ay_g;		// Прискорення по осі Y (в одиницях g)
	float az_g;		// Прискорення по осі Z (в одиницях g)

	float gx_deg_s;	// Кутова швидкість навколо X (град/с)
	float gy_deg_s; // Кутова швидкість навколо Y (град/с)
	float gz_deg_s; // Кутова швидкість навколо Z (град/с)
} MPU6050_Data_t;

/**
 * @brief Ініціалізує MPU6050: виводить зі сну, вмикає DLPF (44 Гц),
 *        виставляє частоту 500 Гц та переривання Data Ready на піні INT.
 */
bool MPU6050_Init(void);

/**
 * @brief Калібрує нульовий дрейф гіроскопа (робот має стояти нерухомо ~1 с).
 */
void MPU6050_CalibrateGyro(uint16_t samples);

/**
 * @brief Запускає неблокуюче читання 14 байтів даних через I2C1 DMA.
 */
void MPU6050_StartReadDMA(void);

/**
 * @brief Перетворює сирі байти з DMA-буфера у фізичні величини (g та град/с).
 */
void MPU6050_ParseData(MPU6050_Data_t *out_data);

#endif /* MPU6050_H */
