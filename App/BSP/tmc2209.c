#include "tmc2209.h"
#include "usart.h"
#include "cmsis_os2.h"

#define TMC_SYNC_BYTE       0x05
#define TMC_MASTER_ADDR     0xFF

// Розрахунок CRC8 згідно з даташитом TMC2209 (поліном x^8 + x^2 + x + 1, LSB first)
static uint8_t TMC2209_CalcCRC(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        uint8_t currentByte = data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if ((crc >> 7) ^ (currentByte & 0x01)) {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc = (crc << 1);
            }
            currentByte >>= 1;
        }
    }
    return crc;
}

void TMC2209_WriteReg(uint8_t slave_addr, uint8_t reg_addr, uint32_t value)
{
    uint8_t tx_buf[8];

    tx_buf[0] = TMC_SYNC_BYTE;
    tx_buf[1] = slave_addr & 0x03;
    tx_buf[2] = reg_addr | 0x80; // Біт 7 = 1 означає запис (Write)
    tx_buf[3] = (uint8_t)((value >> 24) & 0xFF);
    tx_buf[4] = (uint8_t)((value >> 16) & 0xFF);
    tx_buf[5] = (uint8_t)((value >> 8)  & 0xFF);
    tx_buf[6] = (uint8_t)(value & 0xFF);
    tx_buf[7] = TMC2209_CalcCRC(tx_buf, 7);

    // Вимикаємо приймач на час передачі, щоб не зловити власну луну та Overrun Error
    CLEAR_BIT(huart2.Instance->CR1, USART_CR1_RE);
    HAL_UART_Transmit(&huart2, tx_buf, 8, 10);
    SET_BIT(huart2.Instance->CR1, USART_CR1_RE);
}

bool TMC2209_ReadReg(uint8_t slave_addr, uint8_t reg_addr, uint32_t *value)
{
    uint8_t tx_buf[4];
    uint8_t rx_buf[8] = {0};

    tx_buf[0] = TMC_SYNC_BYTE;
    tx_buf[1] = slave_addr & 0x03;
    tx_buf[2] = reg_addr & 0x7F; // Біт 7 = 0 означає читання (Read)
    tx_buf[3] = TMC2209_CalcCRC(tx_buf, 3);

    // Очищаємо можливі залишки в буфері RX та прапорець переповнення ORE
    __HAL_UART_CLEAR_OREFLAG(&huart2);
    volatile uint32_t dummy = huart2.Instance->DR;
    (void)dummy;

    // Передаємо запит з вимкненим приймачем і миттєво вмикаємо RX перед відповіддю драйвера
    CLEAR_BIT(huart2.Instance->CR1, USART_CR1_RE);
    HAL_UART_Transmit(&huart2, tx_buf, 4, 10);
    SET_BIT(huart2.Instance->CR1, USART_CR1_RE);

    // Чекаємо 8 байтів відповіді від TMC2209
    if (HAL_UART_Receive(&huart2, rx_buf, 8, 20) != HAL_OK) {
        return false;
    }

    // Перевіряємо синхробайт, адресу майстра, адресу регістру та CRC8
    if (rx_buf[0] != TMC_SYNC_BYTE || rx_buf[1] != TMC_MASTER_ADDR || rx_buf[2] != (reg_addr & 0x7F)) {
        return false;
    }

    if (TMC2209_CalcCRC(rx_buf, 7) != rx_buf[7]) {
        return false;
    }

    *value = ((uint32_t)rx_buf[3] << 24) |
             ((uint32_t)rx_buf[4] << 16) |
             ((uint32_t)rx_buf[5] << 8)  |
             ((uint32_t)rx_buf[6]);

    return true;
}

bool TMC2209_InitDriver(uint8_t slave_addr)
{
    uint32_t ifcnt_before = 0;
    uint32_t ifcnt_after = 0;

    // 1. Зчитуємо початковий лічильник прийнятих пакетів (перевірка наявності драйвера на шині)
    if (!TMC2209_ReadReg(slave_addr, TMC2209_REG_IFCNT, &ifcnt_before)) {
        return false;
    }

    // 2. GCONF:
    // Bit 2 (en_SpreadCycle = 0): гібридний режим StealthChop2 + SpreadCycle (перемикання за TPWMTHRS)
    // Bit 6 (pdn_disable = 1): переводимо пін PDN_UART у режим UART
    // Bit 7 (mstep_reg_select = 1): вибір мікрокроку через регістр CHOPCONF (ігноруємо MS1/MS2)
    // Bit 8 (multistep_filt = 1): фільтрація кроків
    uint32_t gconf = (1UL << 8) | (1UL << 7) | (1UL << 6);
    TMC2209_WriteReg(slave_addr, TMC2209_REG_GCONF, gconf);

    // 3. IHOLD_IRUN (задаємо струм програмно, крутилка Vref на платі більше не впливає):
    // IHOLD = 8 (струм утримання ~0.45 А), IRUN = 15 (16/32 шкали, робочий струм ~0.9 А RMS), IHOLDDELAY = 6
    uint32_t ihold_irun = (6UL << 16) | (15UL << 8) | 8UL;
    TMC2209_WriteReg(slave_addr, TMC2209_REG_IHOLD_IRUN, ihold_irun);

    // 4. TPOWERDOWN: затримка переходу в режим зниженого струму утримання
    TMC2209_WriteReg(slave_addr, TMC2209_REG_TPOWERDOWN, 20);

    // 5. TPWMTHRS: поріг перемикання StealthChop2 -> SpreadCycle
    // При f_CLK = 12 МГц та 1/16 мікрокроку (intpol = 1): 12e6 / (16 * 500 Гц) = 1500
    TMC2209_WriteReg(slave_addr, TMC2209_REG_TPWMTHRS, 1500UL);

    // 6. CHOPCONF:
    // TOFF = 3, HSTRT = 5, TBL = 2, MRES = 4 (1/16 мікрокроку = 3200 кроків/оберт), intpol = 1 (256 інтерполяція)
    uint32_t chopconf = 0x14000053UL;
    TMC2209_WriteReg(slave_addr, TMC2209_REG_CHOPCONF, chopconf);

    // 7. Перевіряємо, чи збільшився лічильник прийнятих датаграм рівно на 5
    if (!TMC2209_ReadReg(slave_addr, TMC2209_REG_IFCNT, &ifcnt_after)) {
        return false;
    }

    return (((uint8_t)((ifcnt_after - ifcnt_before) & 0xFFU)) == 5U);
}
