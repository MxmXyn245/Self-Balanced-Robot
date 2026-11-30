#ifndef TMC2209_H
#define TMC2209_H

#include <stdint.h>
#include <stdbool.h>

// Адреси регістрів TMC2209
#define TMC2209_REG_GCONF       0x00
#define TMC2209_REG_GSTAT       0x01
#define TMC2209_REG_IFCNT       0x02
#define TMC2209_REG_IHOLD_IRUN  0x10
#define TMC2209_REG_TPOWERDOWN  0x11
#define TMC2209_REG_TPWMTHRS    0x13
#define TMC2209_REG_CHOPCONF    0x6C
#define TMC2209_REG_DRV_STATUS  0x6F

/**
 * @brief Ініціалізує драйвер TMC2209 за вказаною адресою (0..3).
 *        Налаштовує UART-режим, струм IRUN/IHOLD та дроблення кроку 1/16.
 * @param slave_addr Апаратна адреса (0: MS1=GND, 1: MS1=3.3V).
 * @return true, якщо драйвер прийняв конфігурацію та інкрементував IFCNT.
 */
bool TMC2209_InitDriver(uint8_t slave_addr);

/**
 * @brief Запис 32-бітного значення у регістр TMC2209.
 */
void TMC2209_WriteReg(uint8_t slave_addr, uint8_t reg_addr, uint32_t value);

/**
 * @brief Читання 32-бітного значення з регістру TMC2209.
 * @return true, якщо відповідь валідна і зійшлася контрольна сума CRC8.
 */
bool TMC2209_ReadReg(uint8_t slave_addr, uint8_t reg_addr, uint32_t *value);

#endif /* TMC2209_H */
