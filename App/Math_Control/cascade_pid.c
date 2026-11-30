#include "cascade_pid.h"
#include <math.h>

static float clampf(float val, float min_v, float max_v)
{
    if (val > max_v) return max_v;
    if (val < min_v) return min_v;
    return val;
}

void Cascade_Init(Cascade_Balance_t *ctrl)
{
    // --- ВНУТРІШНІЙ КОНТУР: Кут (град) -> Прискорення кроків (Гц/с) ---
    // Стартові безпечні коефіцієнти (можна крутити прямо в Live Expressions!)
    ctrl->angle_pid.kp = 650.0f;          	// Реакція на відхилення в 1 градус
    ctrl->angle_pid.ki = 1800.0f;             	// Інтегратор кута спочатку 0
    ctrl->angle_pid.kd = 32.0f;           	// Демпфування за швидкістю гіроскопа
    ctrl->angle_pid.integral = 0.0f;
    ctrl->angle_pid.max_integral = 1000.0f;
    ctrl->angle_pid.max_output = 5500.0f; // Макс. прискорення (кроків/с^2)

    // --- ЗОВНІШНІЙ КОНТУР: Швидкість (Гц) -> Завдання кута (град) ---
    // Спочатку kp = 0.0f, щоб налаштувати чисто внутрішній контур балансу!
    ctrl->speed_pid.kp = 0.0022f;             // Потім піднімемо до ~0.0015f .. 0.003f
    ctrl->speed_pid.ki = 0.0008f;             // Потім ~0.0005f
    ctrl->speed_pid.kd = 0.0f;
    ctrl->speed_pid.integral = 0.0f;
    ctrl->speed_pid.max_integral = 4.0f;   // Макс. нахил від інтегратора швидкості (град)
    ctrl->speed_pid.max_output = 10.0f;     // Зовнішній ПІД не може нахилити робота більше ніж на +-8 град

    ctrl->filtered_speed_hz = 0.0f;
    ctrl->target_pitch_deg = 0.0f;
    ctrl->current_speed_hz = 0.0f;
    ctrl->max_accel_hz_s = 45000.0f;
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
    if (fabsf(pitch_deg) > ctrl->safety_angle_deg) {
        ctrl->is_fallen = true;
    }

    if (ctrl->is_fallen) {
        if (fabsf(pitch_deg) < 5.0f && fabsf(ctrl->current_speed_hz) < 50.0f) {
            ctrl->is_fallen = false;
        } else {
            Cascade_Reset(ctrl);
            return 0.0f;
        }
    }

    // 1. Зовнішній контур (Швидкість → Цільовий кут)
    ctrl->filtered_speed_hz = 0.94f * ctrl->filtered_speed_hz + 0.06f * ctrl->current_speed_hz;
    float speed_err = target_speed_hz - ctrl->filtered_speed_hz;
    ctrl->speed_pid.integral = clampf(ctrl->speed_pid.integral + speed_err * ctrl->speed_pid.ki * dt,
                                      -ctrl->speed_pid.max_integral,
                                       ctrl->speed_pid.max_integral);
    ctrl->target_pitch_deg = clampf(ctrl->speed_pid.kp * speed_err + ctrl->speed_pid.integral,
                                      -ctrl->speed_pid.max_output,
                                       ctrl->speed_pid.max_output);

    // 2. Внутрішній ПІД (Кут → Бажана швидкість коліс без фазового запізнення)
    float angle_err = pitch_deg - ctrl->target_pitch_deg;
    ctrl->angle_pid.integral = clampf(ctrl->angle_pid.integral + angle_err * dt,
                                      -ctrl->angle_pid.max_integral,
                                       ctrl->angle_pid.max_integral);

    float desired_speed_hz = ctrl->angle_pid.kp * angle_err
                           + ctrl->angle_pid.ki * ctrl->angle_pid.integral
                           + ctrl->angle_pid.kd * gyro_rate_dps;

    desired_speed_hz = clampf(desired_speed_hz, -ctrl->angle_pid.max_output, ctrl->angle_pid.max_output);

    // 3. Slew-Rate Limiter: плавно підтягуємо поточну швидкість до бажаної без пропуску кроків
    float max_step = ctrl->max_accel_hz_s * dt;
    float diff = desired_speed_hz - ctrl->current_speed_hz;
    if (diff > max_step) {
        ctrl->current_speed_hz += max_step;
    } else if (diff < -max_step) {
        ctrl->current_speed_hz -= max_step;
    } else {
        ctrl->current_speed_hz = desired_speed_hz;
    }

    return ctrl->current_speed_hz;
}
