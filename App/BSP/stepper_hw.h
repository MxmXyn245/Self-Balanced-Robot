#ifndef STEPPER_HW_H
#define STEPPER_HW_H

#include <stdint.h>
#include <stdbool.h>

#define STEPPER_TIMER_FREQ_HZ   1000000.0f // 1 МГц при PSC = 99
#define STEPPER_MIN_SPEED_HZ    10.0f      // Мінімальна швидкість (кроків/с), нижче якої мотор стоїть
#define STEPPER_MAX_SPEED_HZ    15000.0f   // Максимальна швидкість (кроків/с) для NEMA17

void Stepper_HW_Init(void);
void Stepper_HW_SetEnable(bool enable);

/**
 * @brief Встановлює швидкість для лівого і правого колеса.
 * @param speed_left_steps_s  Швидкість у кроках/с (знак задає напрямок).
 * @param speed_right_steps_s Швидкість у кроках/с (знак задає напрямок).
 */
void Stepper_HW_SetSpeed(float speed_left_steps_s, float speed_right_steps_s);

#endif /* STEPPER_HW_H */
