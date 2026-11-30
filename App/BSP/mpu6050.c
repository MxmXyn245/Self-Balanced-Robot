#include "mpu6050.h"
#include "main.h"
#include "i2c.h"
#include "cmsis_os2.h"

// Адреса MPU6050 при AD0 = GND (0x68 << 1)
#define MPU6050_ADDR			(0x68 << 1)

// Регістри конфігурації та даних
#define MPU_REG_SMPLRT_DIV 		0x19
#define MPU_REG_CONFIG			0x1A
#define MPU_REG_GYRO_CONFIG 	0x1B
#define	MPU_REG_ACCEL_CONFIG 	0x1C
#define MPU_REG_INT_PIN_CFG		0x37
#define MPU_REG_INT_ENABLE		0x38
#define	MPU_REG_ACCEL_XOUT_H	0x3B
#define	MPU_REG_PWR_MGMT_1		0x6B
#define MPU_REG_WHO_AM_I		0x75

// Масштабні коефіцієнти для +-4g та +-500 град/с
#define ACCEL_SCALE_4G			8192.0f
#define GYRO_SCALE_500DPS		65.5f

static uint8_t dma_rx_buf[14];
static float gyro_offset[3] = {0.0f, 0.0f, 0.0f};
static volatile bool is_dma_busy = false;

// Дескриптор головного таску керування (оголошений в app_main.c)
extern osThreadId_t controlTaskHandle;

volatile uint8_t dbg_who_am_i = 0;

// Примусове звільнення лінії SDA (PB7), якщо датчик завис під час попереднього ресету МК
static void MPU6050_I2C_BusRecovery(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 1. Вимикаємо периферію I2C1
    HAL_I2C_DeInit(&hi2c1);

    // 2. Переводимо PB6 (SCL) та PB7 (SDA) у режим звичайних виходів Open-Drain
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET); // Відпускаємо SDA

    // 3. Генеруємо 9 тактових імпульсів на SCL (PB6), щоб MPU6050 дослав застряглий байт
    for (uint8_t i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 200; d++); // Коротка затримка ~10 мкс
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        for (volatile int d = 0; d < 200; d++);
    }

    // 4. Повертаємо I2C1 у штатний апаратний режим
    HAL_I2C_Init(&hi2c1);
}

bool MPU6050_Init(void)
{
    uint8_t data = 0;

    // 1. Вимикаємо EXTI5 на час налаштування, щоб DMA не вліз у шину I2C
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);

    // 2. Перевіряємо WHO_AM_I; якщо шина зависла — робимо Bus Recovery і пробуємо ще раз
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU_REG_WHO_AM_I, 1, (uint8_t*)&dbg_who_am_i, 1, 50) != HAL_OK) {
        MPU6050_I2C_BusRecovery();
        osDelay(5);
        if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU_REG_WHO_AM_I, 1, (uint8_t*)&dbg_who_am_i, 1, 50) != HAL_OK) {
            return false;
        }
    }
    if (dbg_who_am_i == 0x00 || dbg_who_am_i == 0xFF) {
        return false;
    }

    // 3. Вихід зі сну та тактування від гіроскопа осі X
    data = 0x01;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU_REG_PWR_MGMT_1, 1, &data, 1, 50);
    osDelay(10); // Оскільки викликаємо з таску FreeRTOS, використовуємо osDelay

    // 4. Цифровий фільтр DLPF_CFG = 3 (~44 Гц, частота 1 кГц)
    data = 0x03;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU_REG_CONFIG, 1, &data, 1, 50);

    // 5. Дільник частоти: 1000 Гц / (1 + 1) = 500 Гц (кожні 2 мс)
    data = 0x01;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU_REG_SMPLRT_DIV, 1, &data, 1, 50);

    // 6. Діапазон гіроскопа: +-500 град/с
    data = 0x08;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU_REG_GYRO_CONFIG, 1, &data, 1, 50);

    // 7. Діапазон акселерометра: +-4g
    data = 0x08;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU_REG_ACCEL_CONFIG, 1, &data, 1, 50);

    // 8. Конфігурація піна INT: 0x10 (INT_RD_CLEAR = 1 — скидати прапорець при читанні)
    data = 0x10;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU_REG_INT_PIN_CFG, 1, &data, 1, 50);

    // 9. Дозвіл переривання Data Ready (DATA_RDY_EN = 1)
    data = 0x01;
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU_REG_INT_ENABLE, 1, &data, 1, 50);

    // 10. Знімаємо висячий прапорець переривання (робимо одне холосте читання) і вмикаємо EXTI5
    uint8_t dummy;
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3A, 1, &dummy, 1, 10);
    __HAL_GPIO_EXTI_CLEAR_IT(MPU_INT_Pin);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

    return true;
}

void MPU6050_CalibrateGyro(uint16_t samples)
{
    uint8_t raw[6];
    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    uint16_t valid_samples = 0;
    bool was_irq_enabled = (NVIC_GetEnableIRQ(EXTI9_5_IRQn) != 0U);
    bool rtos_running = (osKernelGetState() == osKernelRunning);

    // Вимикаємо EXTI5 на час калібрування, щоб DMA-читання не конфліктувало з блокуючим I2C
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);

    // Дочікуємося завершення можливої поточної DMA-транзакції (макс. ~20 мс)
    for (uint8_t wait = 0; is_dma_busy && (wait < 20U); wait++) {
        if (rtos_running) {
            osDelay(1);
        } else {
            HAL_Delay(1);
        }
    }

    for (uint16_t i = 0; i < samples; i++) {
        if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x43, 1, raw, 6, 10) == HAL_OK) {
            sum_x += (int16_t)((raw[0] << 8) | raw[1]);
            sum_y += (int16_t)((raw[2] << 8) | raw[3]);
            sum_z += (int16_t)((raw[4] << 8) | raw[5]);
            valid_samples++;
        }
        if (rtos_running) {
            osDelay(2);
        } else {
            HAL_Delay(2);
        }
    }

    if (valid_samples > 0U) {
        gyro_offset[0] = ((float)sum_x / (float)valid_samples) / GYRO_SCALE_500DPS;
        gyro_offset[1] = ((float)sum_y / (float)valid_samples) / GYRO_SCALE_500DPS;
        gyro_offset[2] = ((float)sum_z / (float)valid_samples) / GYRO_SCALE_500DPS;
    }

    if (was_irq_enabled) {
        // Скидаємо висячий прапорець Data Ready у датчику та EXTI перед поверненням переривання
        uint8_t dummy = 0;
        HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3A, 1, &dummy, 1, 10);
        __HAL_GPIO_EXTI_CLEAR_IT(MPU_INT_Pin);
        HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    }
}

void MPU6050_StartReadDMA(void)
{
    if (!is_dma_busy) {
        is_dma_busy = true;
        if (HAL_I2C_Mem_Read_DMA(&hi2c1, MPU6050_ADDR, MPU_REG_ACCEL_XOUT_H, 1, dma_rx_buf, 14) != HAL_OK) {
            is_dma_busy = false;
        }
    }
}

void MPU6050_ParseData(MPU6050_Data_t *out_data)
{
    int16_t raw_ax = (int16_t)((dma_rx_buf[0]  << 8) | dma_rx_buf[1]);
    int16_t raw_ay = (int16_t)((dma_rx_buf[2]  << 8) | dma_rx_buf[3]);
    int16_t raw_az = (int16_t)((dma_rx_buf[4]  << 8) | dma_rx_buf[5]);
    // dma_rx_buf[6..7] — температура чипа (пропускаємо)
    int16_t raw_gx = (int16_t)((dma_rx_buf[8]  << 8) | dma_rx_buf[9]);
    int16_t raw_gy = (int16_t)((dma_rx_buf[10] << 8) | dma_rx_buf[11]);
    int16_t raw_gz = (int16_t)((dma_rx_buf[12] << 8) | dma_rx_buf[13]);

    out_data->ax_g = (float)raw_ax / ACCEL_SCALE_4G;
    out_data->ay_g = (float)raw_ay / ACCEL_SCALE_4G;
    out_data->az_g = (float)raw_az / ACCEL_SCALE_4G;

    out_data->gx_deg_s = ((float)raw_gx / GYRO_SCALE_500DPS) - gyro_offset[0];
    out_data->gy_deg_s = ((float)raw_gy / GYRO_SCALE_500DPS) - gyro_offset[1];
    out_data->gz_deg_s = ((float)raw_gz / GYRO_SCALE_500DPS) - gyro_offset[2];
}

/* --- Апаратні колбеки переривань --- */
// 1. Спрацьовує кожні 2 мс по фронту на піні PB5 (MPU_INT)
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == MPU_INT_Pin) {
        MPU6050_StartReadDMA();
    }
}

// 2. Спрацьовує, коли DMA поклав усі 14 байтів в оперативну пам'ять
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1) {
        is_dma_busy = false;
        if (controlTaskHandle != NULL) {
            // Пробуджуємо таск стабілізації у FreeRTOS без затримок
            osThreadFlagsSet(controlTaskHandle, 0x01);
        }
    }
}

// 3. Скидання прапорця при збої шини через електромагнітні завади від моторів
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1) {
        is_dma_busy = false;
    }
}
