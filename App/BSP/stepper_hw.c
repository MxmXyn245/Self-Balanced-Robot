#include "stepper_hw.h"
#include "main.h"
#include "tim.h"
#include <math.h>

void Stepper_HW_Init(void)
{
    // За замовчуванням вимикаємо силові ключі (TMC2209 EN активний LOW)
    Stepper_HW_SetEnable(false);

    // Запускаємо ШІМ-канали таймерів з нульовою шпаруватістю (тиша на пінах)
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, 0);

    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim11, TIM_CHANNEL_1);
}

void Stepper_HW_SetEnable(bool enable)
{
    // PB12: TMC_EN. LOW = увімкнено, HIGH = мотори знеструмлені
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, enable ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void Stepper_HW_SetSpeed(float speed_left, float speed_right)
{
    /* --- Лівий двигун (TIM10, PB8, DIR1: PB13) --- */
    if (fabsf(speed_left) < STEPPER_MIN_SPEED_HZ) {
        __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, 0);
    } else {
        // Інвертовано: тепер +speed_left крутить вперед
        if (speed_left > 0.0f) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        } else {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
        }

        float freq = fabsf(speed_left);
        if (freq > STEPPER_MAX_SPEED_HZ) freq = STEPPER_MAX_SPEED_HZ;

        uint32_t arr = (uint32_t)((STEPPER_TIMER_FREQ_HZ / freq) - 0.5f);
        if (arr > 65535) arr = 65535;

        __HAL_TIM_SET_AUTORELOAD(&htim10, arr);
        __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, arr / 2);
    }

    /* --- Правий двигун (TIM11, PB9, DIR2: PB14) --- */
    if (fabsf(speed_right) < STEPPER_MIN_SPEED_HZ) {
        __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, 0);
    } else {
        // Інвертовано: тепер +speed_right крутить вперед
        if (speed_right > 0.0f) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        }

        float freq = fabsf(speed_right);
        if (freq > STEPPER_MAX_SPEED_HZ) freq = STEPPER_MAX_SPEED_HZ;

        uint32_t arr = (uint32_t)((STEPPER_TIMER_FREQ_HZ / freq) - 0.5f);
        if (arr > 65535) arr = 65535;

        __HAL_TIM_SET_AUTORELOAD(&htim11, arr);
        __HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, arr / 2);
    }
}
