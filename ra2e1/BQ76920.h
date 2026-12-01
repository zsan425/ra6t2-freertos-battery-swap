#ifndef __BQ76920_H
#define __BQ76920_H

#include <stdint.h>  


uint8_t CRC8(uint8_t *ptr, uint8_t len, uint8_t key);
uint8_t BQ76920_WriteReg(uint8_t RegAddress, uint8_t Data);
uint8_t BQ76920_ReadReg(uint8_t RegAddress, uint8_t *pData);
uint8_t BQ76920_ReadMultiReg(uint8_t RegAddress, uint8_t *pData, uint8_t len);
uint8_t BQ76920_Init(uint8_t *reg_error);
uint8_t BQ76920_Init_NoFET_NoCC(uint8_t *reg_error);
uint8_t VCC_BAT_ALL_MV(uint16_t *voltages, uint8_t *reg_error);
uint8_t VCC_BAT_MV(uint16_t *bat, uint8_t *reg_error);
uint8_t TemperaTure_TS1(float *ts1, uint8_t *reg_error);
uint8_t CC_A(float *CC_A, uint8_t *reg_error);
#define DSG_ON   0x0001
#define DSG_OFF  0x0002
#define CHG_ON   0x0003
#define CHG_OFF  0x0004
uint8_t BQ76920_ControlFET(uint16_t cmd, uint8_t *reg_error);
uint8_t status_reg(uint8_t *SYS_REG, uint8_t *reg_error);
uint8_t ClearSysStatBit(uint8_t bitMask, uint8_t *reg_error);
uint8_t SetCellBalance(uint8_t cellIndex, uint8_t enable, uint8_t *reg_error);
#endif
