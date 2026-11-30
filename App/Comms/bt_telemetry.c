#include "bt_telemetry.h"
#include "main.h"
#include "usart.h"
#include "cmsis_os2.h"

#include "estimator.h"
#include "cascade_pid.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// Зовнішні робочі структури регулятора та оцінювача (оголошені в app_main.c)
extern Estimator_t dbg_est;
extern Cascade_Balance_t dbg_ctrl;

#define BT_RX_BUF_SIZE 48
#define BT_TX_BUF_SIZE 128
#define BT_FLAG_CMD_READY 0x01U

static uint8_t rx_byte = 0;
static char rx_isr_buf[BT_RX_BUF_SIZE];
static volatile uint8_t rx_isr_idx = 0;

static char cmd_line[BT_RX_BUF_SIZE];
static volatile bool cmd_pending = false;
static bool stream_enabled = false;

static osThreadId_t btTaskHandle = NULL;
static const osThreadAttr_t btTask_attributes = {
    .name = "BT_Task",
    .stack_size = 512 * 4, // 2048 байт (достатньо для snprintf з float)
    .priority = (osPriority_t)osPriorityLow,
};

static void BT_SendString(const char *str)
{
    if (str == NULL)
        return;
    HAL_UART_Transmit(&huart1, (uint8_t *)str, (uint16_t)strlen(str), 50);
}

static void BT_PrintParams(void)
{
    char tx_buf[BT_TX_BUF_SIZE];
    snprintf(tx_buf, sizeof(tx_buf),
             "P=%.1f D=%.1f | SP=%.4f SI=%.4f | OFF=%.2f | ACC=%.0f V=%.0f\r\n",
             dbg_ctrl.angle_pid.kp,
             dbg_ctrl.angle_pid.kd,
             dbg_ctrl.speed_pid.kp,
             dbg_ctrl.speed_pid.ki,
             dbg_est.pitch_offset,
             dbg_ctrl.max_accel_hz_s,
             dbg_ctrl.max_speed_hz);
    BT_SendString(tx_buf);
}

static void BT_ProcessCommand(char *cmd)
{
    // Прибираємо початкові пробіли
    while (*cmd == ' ' || *cmd == '\t')
    {
        cmd++;
    }
    if (*cmd == '\0')
        return;

    // Одиночні команди без '='
    if (cmd[0] == '?' && cmd[1] == '\0')
    {
        BT_PrintParams();
        return;
    }
    if ((cmd[0] == 's' || cmd[0] == 'S') && cmd[1] == '\0')
    {
        dbg_ctrl.is_fallen = true;
        BT_SendString("STOP\r\n");
        return;
    }

    // Команди формату <ключ>=<значення>
    char *eq = strchr(cmd, '=');
    if (eq == NULL)
    {
        BT_SendString("ERR: use p=, d=, sp=, si=, o=, a=, v=, t=1/0, ?, s\r\n");
        return;
    }

    *eq = '\0';
    char *val_str = eq + 1;
    float val = strtof(val_str, NULL);

    // Переводимо ключ у нижній регістр
    for (char *p = cmd; *p; p++)
    {
        *p = (char)tolower((unsigned char)*p);
    }

    char ack[64];
    if (strcmp(cmd, "p") == 0)
    {
        dbg_ctrl.angle_pid.kp = val;
        snprintf(ack, sizeof(ack), "OK Kp=%.2f\r\n", dbg_ctrl.angle_pid.kp);
    }
    else if (strcmp(cmd, "i") == 0)
    {
        dbg_ctrl.angle_pid.ki = val;
        snprintf(ack, sizeof(ack), "OK Ki=%.2f\r\n", dbg_ctrl.angle_pid.ki);
    }
    else if (strcmp(cmd, "d") == 0)
    {
        dbg_ctrl.angle_pid.kd = val;
        snprintf(ack, sizeof(ack), "OK Kd=%.2f\r\n", dbg_ctrl.angle_pid.kd);
    }
    else if (strcmp(cmd, "sp") == 0)
    {
        dbg_ctrl.speed_pid.kp = val;
        snprintf(ack, sizeof(ack), "OK SpeedKp=%.5f\r\n", dbg_ctrl.speed_pid.kp);
    }
    else if (strcmp(cmd, "si") == 0)
    {
        dbg_ctrl.speed_pid.ki = val;
        snprintf(ack, sizeof(ack), "OK SpeedKi=%.5f\r\n", dbg_ctrl.speed_pid.ki);
    }
    else if (strcmp(cmd, "o") == 0)
    {
        dbg_est.pitch_offset = val;
        snprintf(ack, sizeof(ack), "OK Offset=%.2f\r\n", dbg_est.pitch_offset);
    }
    else if (strcmp(cmd, "a") == 0)
    {
        dbg_ctrl.max_accel_hz_s = val;
        dbg_ctrl.angle_pid.max_output = val;
        snprintf(ack, sizeof(ack), "OK MaxAccel=%.0f\r\n", dbg_ctrl.max_accel_hz_s);
    }
    else if (strcmp(cmd, "v") == 0)
    {
        dbg_ctrl.max_speed_hz = val;
        snprintf(ack, sizeof(ack), "OK MaxSpeed=%.0f\r\n", dbg_ctrl.max_speed_hz);
    }
    else if (strcmp(cmd, "t") == 0)
    {
        stream_enabled = (val > 0.5f);
        snprintf(ack, sizeof(ack), "OK Stream=%d\r\n", stream_enabled ? 1 : 0);
    }
    else
    {
        snprintf(ack, sizeof(ack), "UNKNOWN key: %s\r\n", cmd);
    }

    BT_SendString(ack);
}

static void Task_BT_Telemetry(void *argument)
{
    (void)argument;

    // Запускаємо прийом першого байта по перериванню USART1
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    osDelay(100);
    BT_SendString("\r\nTWIP Ready. Send '?' for params.\r\n");

    char local_cmd[BT_RX_BUF_SIZE];
    char tele_buf[80];

    for (;;)
    {
        // Чекаємо прапорець команди або таймаут 100 мс (10 Гц для телеметрії)
        uint32_t flags = osThreadFlagsWait(BT_FLAG_CMD_READY, osFlagsWaitAny, 100);

        if (((flags & 0x80000000U) == 0U) && ((flags & BT_FLAG_CMD_READY) != 0U) && cmd_pending)
        {
            HAL_NVIC_DisableIRQ(USART1_IRQn);
            strncpy(local_cmd, cmd_line, BT_RX_BUF_SIZE);
            local_cmd[BT_RX_BUF_SIZE - 1] = '\0';
            cmd_pending = false;
            HAL_NVIC_EnableIRQ(USART1_IRQn);

            BT_ProcessCommand(local_cmd);
        }

        // Якщо увімкнено стрім (t=1), шлемо телеметрію у форматі для Serial Plotter
        if (stream_enabled)
        {
            snprintf(tele_buf, sizeof(tele_buf),
                     "ang:%.2f,tgt:%.2f,spd:%.0f\r\n",
                     dbg_est.pitch_deg,
                     dbg_ctrl.target_pitch_deg,
                     dbg_ctrl.current_speed_hz);
            BT_SendString(tele_buf);
        }
    }
}

void BT_Telemetry_RTOS_Init(void)
{
    btTaskHandle = osThreadNew(Task_BT_Telemetry, NULL, &btTask_attributes);
}

/* --- Колбеки HAL UART для USART1 (JDY-31) --- */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        char ch = (char)rx_byte;

        if (ch == '\r' || ch == '\n')
        {
            if (rx_isr_idx > 0 && !cmd_pending)
            {
                rx_isr_buf[rx_isr_idx] = '\0';
                memcpy(cmd_line, rx_isr_buf, rx_isr_idx + 1);
                cmd_pending = true;
                if (btTaskHandle != NULL)
                {
                    osThreadFlagsSet(btTaskHandle, BT_FLAG_CMD_READY);
                }
            }
            rx_isr_idx = 0;
        }
        else
        {
            if (rx_isr_idx < (BT_RX_BUF_SIZE - 1))
            {
                rx_isr_buf[rx_isr_idx++] = ch;
            }
            else
            {
                // Переповнення рядка — скидаємо буфер
                rx_isr_idx = 0;
            }
        }

        // Обов'язково перезапускаємо прийом наступного байта
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        // Очищаємо прапорці помилок (ORE/FE/NE) і відновлюємо прийом після завад
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        rx_isr_idx = 0;
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}