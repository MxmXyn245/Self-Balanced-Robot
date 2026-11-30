#ifndef CASCADE_PID_H
#define CASCADE_PID_H

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float max_integral;
    float max_output;
} PID_Controller_t;

typedef struct {
    // 1. Зовнішній контур (Швидкість -> Цільовий кут нахилу)
    PID_Controller_t speed_pid;
    float filtered_speed_hz;
    float target_pitch_deg;

    // 2. Внутрішній контур (Кут нахилу -> Прискорення коліс)
    PID_Controller_t angle_pid;

    // 3. Вихідний інтегратор швидкості крокових моторів
    float current_speed_hz;
    float max_accel_hz_s;     // Обмеження прискорення, щоб NEMA17 не губили кроки
    float safety_angle_deg;   // Кут аварійного вимкнення (наприклад, 30 град)
    bool  is_fallen;
} Cascade_Balance_t;

void Cascade_Init(Cascade_Balance_t *ctrl);
void Cascade_Reset(Cascade_Balance_t *ctrl);

/**
 * @brief Розраховує нову швидкість моторів (кроків/с) на частоті 500 Гц (dt = 0.002 с).
 * @param target_speed_hz Бажана швидкість їзди (0.0 для утримання на місці)
 * @param pitch_deg       Поточний кут нахилу з комплементарного фільтра (град)
 * @param gyro_rate_dps   Поточна кутова швидкість з гіроскопа (град/с)
 * @param dt              Крок часу (0.002 с)
 * @return Частота кроків для таймерів TIM10/TIM11 (Гц)
 */
float Cascade_Update(Cascade_Balance_t *ctrl,
                     float target_speed_hz,
                     float pitch_deg,
                     float gyro_rate_dps,
                     float dt);

#endif /* CASCADE_PID_H */
