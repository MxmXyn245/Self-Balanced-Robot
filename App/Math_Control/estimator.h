#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include <stdbool.h>

typedef struct {
    float alpha;          // Вага гіроскопа (0.990 .. 0.996 для 500 Гц)
    float dt;             // Період дискретизації (0.002 с)
    float pitch_offset;   // Механічне зміщення нуля (град), коли робот у рівновазі
    float pitch_deg;      // Поточний відфільтрований кут нахилу (град)
    float gyro_rate_dps;  // Поточна кутова швидкість нахилу (град/с)
    float acc_angle_raw;  // Сирий кут з акселерометра для діагностики (град)
    bool  initialized;    // Прапорець першого ініціалізаційного кроку
} Estimator_t;

void Estimator_Init(Estimator_t *est, float alpha, float dt, float pitch_offset);
float Estimator_Update(Estimator_t *est, float ay_g, float az_g, float gx_dps);

#endif /* ESTIMATOR_H */
