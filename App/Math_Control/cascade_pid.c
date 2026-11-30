#include "cascade_pid.h"
#include <math.h>

static float clampf(float val, float min_v, float max_v)
{
    if (val > max_v)
        return max_v;
    if (val < min_v)
        return min_v;
    return val;
}

void Cascade_Init(Cascade_Balance_t *ctrl)
{
    // --- ВНУТРІШНІЙ КОНТУР: Кут (град) -> Прискорення кроків (Гц/с) ---
    // ПД-регулятор (інтегратор уже реалізовано на виході як інтегратор швидкості)
    ctrl->angle_pid.kp = 6000.0f; // Реакція прискорення на відхилення в 1 градус (Гц/с на град)
    ctrl->angle_pid.ki = 0.0f;    // Не використовується при керуванні через прискорення
    ctrl->angle_pid.kd = 500.0f;  // Демпфування за кутовою швидкістю гіроскопа
    ctrl->angle_pid.integral = 0.0f;
    ctrl->angle_pid.max_integral = 0.0f;
    ctrl->angle_pid.max_output = 120000.0f; // Макс. прискорення (кроків/с^2)

    // --- ЗОВНІШНІЙ КОНТУР: Швидкість (Гц) -> Завдання кута (град) ---
    ctrl->speed_pid.kp = 0.002f;  // Робочий діапазон ~0.0012f .. 0.0022f
    ctrl->speed_pid.ki = 0.0000f; // Усунення повільного дрейфу
    ctrl->speed_pid.kd = 0.0f;
    ctrl->speed_pid.integral = 0.0f;
    ctrl->speed_pid.max_integral = 4.0f; // Макс. нахил від інтегратора швидкості (град)
    ctrl->speed_pid.max_output = 8.0f;   // Зовнішній ПІД не нахиляє робота більше ніж на +-8 град

    ctrl->filtered_speed_hz = 0.0f;
    ctrl->target_pitch_deg = 0.0f;
    ctrl->current_speed_hz = 0.0f;
    ctrl->max_speed_hz = 6200.0f;      // Межа ефективного моменту NEMA 17 на 3S Li-Ion (Гц)
    ctrl->max_accel_hz_s = 120000.0f;  // Обмеження командного прискорення (Гц/с)
    ctrl->brake_decel_hz_s = 30000.0f; // Плавне гальмування при падінні (від 6200 Гц за ~0.2 с)
    ctrl->safety_angle_deg = 30.0f;
    ctrl->is_fallen = true;
}

void Cascade_Reset(Cascade_Balance_t *ctrl)
{
    ctrl->angle_pid.integral = 0.0f;
    ctrl->speed_pid.integral = 0.0f;
    ctrl->filtered_speed_hz = 0.0f;
    ctrl->target_pitch_deg = 0.0f;
    ctrl->current_speed_hz = 0.0f;
}

float Cascade_Update(Cascade_Balance_t *ctrl,
                     float target_speed_hz,
                     float pitch_deg,
                     float gyro_rate_dps,
                     float dt)
{
    if (fabsf(pitch_deg) > ctrl->safety_angle_deg)
    {
        ctrl->is_fallen = true;
    }

    if (ctrl->is_fallen)
    {
        // Плавне гальмування до зупинки перед зняттям EN в app_main.c
        if (fabsf(ctrl->current_speed_hz) >= 50.0f)
        {
            ctrl->angle_pid.integral = 0.0f;
            ctrl->speed_pid.integral = 0.0f;
            ctrl->filtered_speed_hz = 0.0f;
            ctrl->target_pitch_deg = 0.0f;

            float brake_step = ctrl->brake_decel_hz_s * dt;
            if (ctrl->current_speed_hz > brake_step)
            {
                ctrl->current_speed_hz -= brake_step;
            }
            else if (ctrl->current_speed_hz < -brake_step)
            {
                ctrl->current_speed_hz += brake_step;
            }
            else
            {
                ctrl->current_speed_hz = 0.0f;
            }
            return ctrl->current_speed_hz;
        }

        // Автоматичний вихід у баланс лише після зупинки та повернення близько до вертикалі
        if (fabsf(pitch_deg) < 5.0f)
        {
            Cascade_Reset(ctrl);
            ctrl->is_fallen = false;
        }
        else
        {
            Cascade_Reset(ctrl);
            return 0.0f;
        }
    }

    // 1. Зовнішній контур (Швидкість -> Цільовий кут)
    // Сповільнений ФНЧ (0.98 / 0.02, частота зрізу ~1.6 Гц при 500 Гц)
    ctrl->filtered_speed_hz = 0.98f * ctrl->filtered_speed_hz + 0.02f * ctrl->current_speed_hz;
    float speed_err = target_speed_hz - ctrl->filtered_speed_hz;
    ctrl->speed_pid.integral = clampf(ctrl->speed_pid.integral + speed_err * ctrl->speed_pid.ki * dt,
                                      -ctrl->speed_pid.max_integral,
                                      ctrl->speed_pid.max_integral);
    ctrl->target_pitch_deg = clampf(ctrl->speed_pid.kp * speed_err + ctrl->speed_pid.integral,
                                    -ctrl->speed_pid.max_output,
                                    ctrl->speed_pid.max_output);

    // 2. Внутрішній контур (Кут -> Командне прискорення кроків)
    float angle_err = pitch_deg - ctrl->target_pitch_deg;
    float accel_cmd = ctrl->angle_pid.kp * angle_err + ctrl->angle_pid.kd * gyro_rate_dps;
    accel_cmd = clampf(accel_cmd, -ctrl->max_accel_hz_s, ctrl->max_accel_hz_s);

    // 3. Інтегратор швидкості зі стелею +-max_speed_hz (6200 Гц)
    ctrl->current_speed_hz = clampf(ctrl->current_speed_hz + accel_cmd * dt,
                                    -ctrl->max_speed_hz,
                                    ctrl->max_speed_hz);

    return ctrl->current_speed_hz;
}
