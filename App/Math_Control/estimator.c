#include "estimator.h"
#include <math.h>

#define RAD_TO_DEG  57.2957795f

void Estimator_Init(Estimator_t *est, float alpha, float dt, float pitch_offset)
{
    est->alpha = alpha;
    est->dt = dt;
    est->pitch_offset = pitch_offset;
    est->pitch_deg = 0.0f;
    est->gyro_rate_dps = 0.0f;
    est->acc_angle_raw = 0.0f;
    est->initialized = false;
}

float Estimator_Update(Estimator_t *est, float ay_g, float az_g, float gx_dps)
{
    // 1. Кут нахилу за вектором гравітації у площині Z-Y (обертання навколо осі X)
    // Якщо при нахилі вперед acc_angle_raw зменшується (стає від'ємним), зміни az_g на -az_g
    float acc_deg = atan2f(-ay_g, az_g) * RAD_TO_DEG - est->pitch_offset;
    est->acc_angle_raw = acc_deg;

    // 2. Кутова швидкість гіроскопа осі X
    // УВАГА: знак gx_dps має збігатися зі знаком зміни acc_deg!
    est->gyro_rate_dps = 0.70f * est->gyro_rate_dps + 0.30f * (-gx_dps);

    // 3. На першому кроці одразу прирівнюємо кут до акселерометра, щоб не чекати збіжності з 0
    if (!est->initialized) {
        est->pitch_deg = acc_deg;
        est->initialized = true;
    } else {
        // Комплементарний фільтр: ФВЧ для інтеграла гіроскопа + ФНЧ для акселерометра
        est->pitch_deg = est->alpha * (est->pitch_deg + est->gyro_rate_dps * est->dt)
                       + (1.0f - est->alpha) * acc_deg;
    }

    return est->pitch_deg;
}
