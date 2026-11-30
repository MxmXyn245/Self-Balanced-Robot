#include <math.h>

#include "app_main.h"
#include "main.h"
#include "cmsis_os2.h"

#include "stepper_hw.h"
#include "tmc2209.h"
#include "mpu6050.h"

#include "estimator.h"
#include "cascade_pid.h"
#include "bt_telemetry.h"

// Діагностичні змінні для Live Expressions
volatile bool dbg_tmc0_ok = false;
volatile bool dbg_tmc1_ok = false;
volatile bool dbg_mpu_ok = false;
volatile uint32_t dbg_irq_count = 0;
MPU6050_Data_t dbg_imu_data;
Cascade_Balance_t dbg_ctrl;
Estimator_t dbg_est;

osThreadId_t controlTaskHandle = NULL;
const osThreadAttr_t controlTask_attributes = {
    .name = "ControlTask",
    .stack_size = 512 * 4,
    .priority = (osPriority_t)osPriorityRealtime,
};

static void Task_HardwareTest(void *argument)
{
    dbg_mpu_ok = MPU6050_Init();
    if (dbg_mpu_ok)
    {
        MPU6050_CalibrateGyro(500);
    }

    // Постав сюди свій точний кут рівноваги замість -8.8f (подивися, що покаже acc_angle_raw, коли тримаєш робота ідеально рівно)
    Estimator_Init(&dbg_est, 0.992f, 0.002f, 0.85f);
    Cascade_Init(&dbg_ctrl);

    for (;;)
    {
        uint32_t flags = osThreadFlagsWait(0x01U, osFlagsWaitAny, 100U);
        if (((flags & 0x80000000U) == 0U) && ((flags & 0x01U) != 0U))
        {
            MPU6050_ParseData(&dbg_imu_data);

            // 1. Оновлюємо кут нахилу (500 Гц)
            float pitch = Estimator_Update(&dbg_est,
                                           dbg_imu_data.ay_g,
                                           dbg_imu_data.az_g,
                                           dbg_imu_data.gx_deg_s);

            // 2. Рахуємо каскадний ПІД
            float motor_speed = Cascade_Update(&dbg_ctrl,
                                               0.0f, // Цільова швидкість = 0 (стояти на місці)
                                               pitch,
                                               dbg_est.gyro_rate_dps,
                                               0.002f);

            // 3. Керуємо драйверами TMC2209 та частотою ШІМ TIM10/TIM11
            if ((dbg_ctrl.is_fallen && fabsf(motor_speed) < 50.0f) || !dbg_tmc0_ok || !dbg_tmc1_ok)
            {
                Stepper_HW_SetEnable(false);
                Stepper_HW_SetSpeed(0.0f, 0.0f);
            }
            else
            {
                Stepper_HW_SetEnable(true);
                Stepper_HW_SetSpeed(motor_speed, motor_speed);
            }

            dbg_irq_count++;
        }
    }
}

void App_Hardware_Init(void)
{
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);

    // 1. Гарантуємо, що драйвери вимкнені (EN = HIGH), запускаємо таймери на 0 Гц
    Stepper_HW_Init();

    // Даємо 100 мс на стабілізацію 3.3В та заряд конденсаторів на MPU6050 і TMC2209
    HAL_Delay(100);

    // 2. Конфігуруємо TMC2209 по UART (поки ядро ще не стартувало, HAL_Delay працює штатно)
    dbg_tmc0_ok = TMC2209_InitDriver(0);
    HAL_Delay(10); // Розділяємо ініціалізацію першого і другого драйвера в часі
    dbg_tmc1_ok = TMC2209_InitDriver(1);
}

void App_RTOS_Init(void)
{
    // Створюємо головний таск (викликається після osKernelInitialize)
    controlTaskHandle = osThreadNew(Task_HardwareTest, NULL, &controlTask_attributes);
    BT_Telemetry_RTOS_Init();
}
