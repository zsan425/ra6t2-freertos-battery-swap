#include <stdint.h>
#include "BQ76920_Reg.h"
#include "BQ76920.h"
#include "MyI2C.h"
#include "Delay.h"
#include "math.h"
#include "hal_data.h"

#define BQ76920_ADDRESS   0x08
uint8_t sys_stat = 0;
uint32_t GAIN_uV = 378;
int16_t OFFSET_mv = 44;

/* ---------- 引脚定义（用于总线释放） ---------- */
#define I2C_SCL_PIN   BSP_IO_PORT_04_PIN_00
#define I2C_SDA_PIN   BSP_IO_PORT_04_PIN_01

/* ---------- 总线强制释放（产生停止条件） ---------- */
static void I2C_Bus_Release(void) {
    // 发送停止条件：SCL 高，SDA 低 → SDA 高
    R_IOPORT_PinWrite(&g_ioport_ctrl, I2C_SCL_PIN, BSP_IO_LEVEL_HIGH);
    R_IOPORT_PinWrite(&g_ioport_ctrl, I2C_SDA_PIN, BSP_IO_LEVEL_LOW);
    R_BSP_SoftwareDelay(50, BSP_DELAY_UNITS_MICROSECONDS);
    R_IOPORT_PinWrite(&g_ioport_ctrl, I2C_SDA_PIN, BSP_IO_LEVEL_HIGH);
    R_BSP_SoftwareDelay(50, BSP_DELAY_UNITS_MICROSECONDS);
    // 拉高两根线
    R_IOPORT_PinWrite(&g_ioport_ctrl, I2C_SCL_PIN, BSP_IO_LEVEL_HIGH);
    R_IOPORT_PinWrite(&g_ioport_ctrl, I2C_SDA_PIN, BSP_IO_LEVEL_HIGH);
    R_BSP_SoftwareDelay(10, BSP_DELAY_UNITS_MICROSECONDS);
}

/* ---------- CRC8 ---------- */
uint8_t CRC8(uint8_t *ptr, uint8_t len, uint8_t key) {
    uint8_t crc = 0;
    while (len--) {
        crc ^= *ptr++;
        for (uint8_t i = 0; i < 8; i++) {
            if (crc & 0x80)
                crc = (uint8_t)((crc << 1) ^ key);
            else
                crc <<= 1;
        }
    }
    return crc;
}

/* ---------- 写寄存器（带重试） ---------- */
uint8_t BQ76920_WriteReg(uint8_t RegAddress, uint8_t Data) {
    uint8_t ACK, crc;
    uint8_t crc_data[3] = {BQ76920_ADDRESS << 1, RegAddress, Data};
    crc = CRC8(crc_data, 3, 0x07);

    for (uint8_t retry = 0; retry < 3; retry++) {
        I2C_Bus_Release();
        MyI2C_Start();
        MyI2C_SendByte(BQ76920_ADDRESS << 1);   ACK = MyI2C_ReceiveAck();
        if (ACK) { MyI2C_Stop(); continue; }
        MyI2C_SendByte(RegAddress);              ACK = MyI2C_ReceiveAck();
        if (ACK) { MyI2C_Stop(); continue; }
        MyI2C_SendByte(Data);                   ACK = MyI2C_ReceiveAck();
        if (ACK) { MyI2C_Stop(); continue; }
        MyI2C_SendByte(crc);                    ACK = MyI2C_ReceiveAck();
        if (ACK) { MyI2C_Stop(); continue; }
        MyI2C_Stop();
        return 0;
    }
    return 1;
}

/* ---------- 读寄存器（带重试） ---------- */
uint8_t BQ76920_ReadReg(uint8_t RegAddress, uint8_t *pData) {
    uint8_t data, received_crc;
    uint8_t crc_data[2] = {(BQ76920_ADDRESS << 1) | 1, 0};

    for (uint8_t retry = 0; retry < 3; retry++) {
        I2C_Bus_Release();
        MyI2C_Start();
        MyI2C_SendByte(BQ76920_ADDRESS << 1);
        if (MyI2C_ReceiveAck() != 0) { MyI2C_Stop(); continue; }
        MyI2C_SendByte(RegAddress);
        if (MyI2C_ReceiveAck() != 0) { MyI2C_Stop(); continue; }
        MyI2C_Start();
        MyI2C_SendByte((BQ76920_ADDRESS << 1) | 1);
        if (MyI2C_ReceiveAck() != 0) { MyI2C_Stop(); continue; }
        data = MyI2C_ReceiveByte();
        MyI2C_SendAck(0);
        received_crc = MyI2C_ReceiveByte();
        MyI2C_SendAck(1);
        MyI2C_Stop();

        crc_data[1] = data;
        if (received_crc == CRC8(crc_data, 2, 0x07)) {
            *pData = data;
            return 0;
        }
        Delay_ms(2);   // 失败后稍长延时再重试
    }
    return 1;
}

/* ---------- 连续读（带重试） ---------- */
uint8_t BQ76920_ReadMultiReg(uint8_t RegAddress, uint8_t *pData, uint8_t len) {
    uint8_t i, ack, crc_recv, crc_calc;
    for (uint8_t retry = 0; retry < 3; retry++) {
        I2C_Bus_Release();
        MyI2C_Start();
        MyI2C_SendByte(BQ76920_ADDRESS << 1);
        ack = MyI2C_ReceiveAck();
        if (ack) { MyI2C_Stop(); continue; }
        MyI2C_SendByte(RegAddress);
        ack = MyI2C_ReceiveAck();
        if (ack) { MyI2C_Stop(); continue; }
        MyI2C_Start();
        MyI2C_SendByte((BQ76920_ADDRESS << 1) | 1);
        ack = MyI2C_ReceiveAck();
        if (ack) { MyI2C_Stop(); continue; }

        for (i = 0; i < len; i++) {
            pData[i] = MyI2C_ReceiveByte();
            MyI2C_SendAck(0);
            crc_recv = MyI2C_ReceiveByte();
            if (i == len - 1) MyI2C_SendAck(1);
            else              MyI2C_SendAck(0);

            if (i == 0) {
                uint8_t crc_data[2] = { (BQ76920_ADDRESS << 1) | 1, pData[i] };
                crc_calc = CRC8(crc_data, 2, 0x07);
            } else {
                crc_calc = CRC8(&pData[i], 1, 0x07);
            }
            if (crc_recv != crc_calc) break;
        }
        MyI2C_Stop();
        if (i == len) return 0;
        Delay_ms(2);
    }
    return 1;
}

/* ---------- BQ76920 初始化 ---------- */
uint8_t BQ76920_Init(uint8_t *reg_error)
{
    uint8_t reg_val;
    uint8_t status;

    // 上电后额外延时
    Delay_ms(10);

    // 第 1 步：清除初始状态标志
    status = BQ76920_ReadReg(BQ76920_SYS_STAT, &reg_val);
    if (status == 1) { *reg_error = BQ76920_SYS_STAT; return 1; }
    status = BQ76920_WriteReg(BQ76920_SYS_STAT, 0xFF);
    if (status == 1) { *reg_error = BQ76920_SYS_STAT; return 1; }
    status = BQ76920_ReadReg(BQ76920_SYS_STAT, &reg_val);
    if (status == 1) { *reg_error = BQ76920_SYS_STAT; return 1; }

    // 第 2 步：配置保护参数
    status = BQ76920_WriteReg(BQ76920_PROTECT1, 0x00);
    if (status == 1) { *reg_error = BQ76920_PROTECT1; return 1; }
    status = BQ76920_ReadReg(BQ76920_PROTECT1, &reg_val);
    if (status == 1) { *reg_error = BQ76920_PROTECT1; return 1; }

    status = BQ76920_WriteReg(BQ76920_PROTECT2, 0x0B);
    if (status == 1) { *reg_error = BQ76920_PROTECT2; return 1; }
    status = BQ76920_ReadReg(BQ76920_PROTECT2, &reg_val);
    if (status == 1) { *reg_error = BQ76920_PROTECT2; return 1; }

    status = BQ76920_WriteReg(BQ76920_PROTECT3, 0x50);
    if (status == 1) { *reg_error = BQ76920_PROTECT3; return 1; }
    status = BQ76920_ReadReg(BQ76920_PROTECT3, &reg_val);
    if (status == 1) { *reg_error = BQ76920_PROTECT3; return 1; }

    status = BQ76920_WriteReg(BQ76920_OV_TRIP, 0xAF);
    if (status == 1) { *reg_error = BQ76920_OV_TRIP; return 1; }
    status = BQ76920_ReadReg(BQ76920_OV_TRIP, &reg_val);
    if (status == 1) { *reg_error = BQ76920_OV_TRIP; return 1; }

    status = BQ76920_WriteReg(BQ76920_UV_TRIP, 0x96);
    if (status == 1) { *reg_error = BQ76920_UV_TRIP; return 1; }
    status = BQ76920_ReadReg(BQ76920_UV_TRIP, &reg_val);
    if (status == 1) { *reg_error = BQ76920_UV_TRIP; return 1; }

    // 第 3 步：配置库仑计数器
    status = BQ76920_WriteReg(BQ76920_CC_CFG, 0x19);
    if (status == 1) { *reg_error = BQ76920_CC_CFG; return 1; }
    status = BQ76920_ReadReg(BQ76920_CC_CFG, &reg_val);
    if (status == 1) { *reg_error = BQ76920_CC_CFG; return 1; }

    // 第 4 步：配置 SYS_CTRL1
    status = BQ76920_WriteReg(BQ76920_SYS_CTRL1, (1<<4) | (1<<3));
    if (status == 1) { *reg_error = BQ76920_SYS_CTRL1; return 1; }
    status = BQ76920_ReadReg(BQ76920_SYS_CTRL1, &reg_val);
    if (status == 1) { *reg_error = BQ76920_SYS_CTRL1; return 1; }

    Delay_ms(300);

    // 第 5 步：SYS_CTRL2
    status = BQ76920_WriteReg(BQ76920_SYS_CTRL2, 0x40);
    if (status == 1) { *reg_error = BQ76920_SYS_CTRL2; return 1; }
    status = BQ76920_ReadReg(BQ76920_SYS_CTRL2, &reg_val);
    if (status == 1) { *reg_error = BQ76920_SYS_CTRL2; return 1; }

    // 跳过校准参数读取（避免CRC问题，可后续恢复）
    *reg_error = 0xFF;
    return 0;
}

/* ---------- 简化初始化（无FET、无CC） ---------- */
uint8_t BQ76920_Init_NoFET_NoCC(uint8_t *reg_error)
{
    uint8_t reg_val;
    uint8_t status;

    Delay_ms(10);

    status = BQ76920_ReadReg(BQ76920_SYS_STAT, &reg_val);
    if (status == 1) { *reg_error = BQ76920_SYS_STAT; return 1; }
    status = BQ76920_WriteReg(BQ76920_SYS_STAT, 0xFF);
    if (status == 1) { *reg_error = BQ76920_SYS_STAT; return 1; }
    status = BQ76920_ReadReg(BQ76920_SYS_STAT, &reg_val);
    if (status == 1) { *reg_error = BQ76920_SYS_STAT; return 1; }

    status = BQ76920_WriteReg(BQ76920_PROTECT1, 0x00);
    if (status == 1) { *reg_error = BQ76920_PROTECT1; return 1; }
    status = BQ76920_ReadReg(BQ76920_PROTECT1, &reg_val);
    if (status == 1) { *reg_error = BQ76920_PROTECT1; return 1; }

    status = BQ76920_WriteReg(BQ76920_PROTECT2, 0x0B);
    if (status == 1) { *reg_error = BQ76920_PROTECT2; return 1; }
    status = BQ76920_ReadReg(BQ76920_PROTECT2, &reg_val);
    if (status == 1) { *reg_error = BQ76920_PROTECT2; return 1; }

    status = BQ76920_WriteReg(BQ76920_PROTECT3, 0x50);
    if (status == 1) { *reg_error = BQ76920_PROTECT3; return 1; }
    status = BQ76920_ReadReg(BQ76920_PROTECT3, &reg_val);
    if (status == 1) { *reg_error = BQ76920_PROTECT3; return 1; }

    status = BQ76920_WriteReg(BQ76920_OV_TRIP, 0xAF);
    if (status == 1) { *reg_error = BQ76920_OV_TRIP; return 1; }
    status = BQ76920_ReadReg(BQ76920_OV_TRIP, &reg_val);
    if (status == 1) { *reg_error = BQ76920_OV_TRIP; return 1; }

    status = BQ76920_WriteReg(BQ76920_UV_TRIP, 0xB8);
    if (status == 1) { *reg_error = BQ76920_UV_TRIP; return 1; }
    status = BQ76920_ReadReg(BQ76920_UV_TRIP, &reg_val);
    if (status == 1) { *reg_error = BQ76920_UV_TRIP; return 1; }

    status = BQ76920_WriteReg(BQ76920_CC_CFG, 0x19);
    if (status == 1) { *reg_error = BQ76920_CC_CFG; return 1; }
    status = BQ76920_ReadReg(BQ76920_CC_CFG, &reg_val);
    if (status == 1) { *reg_error = BQ76920_CC_CFG; return 1; }

    status = BQ76920_WriteReg(BQ76920_SYS_CTRL1, (1 << 4) | (1 << 3));
    if (status == 1) { *reg_error = BQ76920_SYS_CTRL1; return 1; }
    status = BQ76920_ReadReg(BQ76920_SYS_CTRL1, &reg_val);
    if (status == 1) { *reg_error = BQ76920_SYS_CTRL1; return 1; }

    Delay_ms(300);

    status = BQ76920_WriteReg(BQ76920_SYS_CTRL2, 0x00);
    if (status == 1) { *reg_error = BQ76920_SYS_CTRL2; return 1; }
    status = BQ76920_ReadReg(BQ76920_SYS_CTRL2, &reg_val);
    if (status == 1) { *reg_error = BQ76920_SYS_CTRL2; return 1; }

    // 跳过校准参数读取
    *reg_error = 0xFF;
    return 0;
}

/* ---------- 读取电压、温度、电流、FET控制、均衡等函数，保持不变 ---------- */

uint8_t VCC_BAT_ALL_MV(uint16_t *voltages, uint8_t *reg_error)
{
    uint8_t buffer[10];
    uint8_t status;
    uint8_t i;
    uint16_t raw_adc;
    uint32_t product_uv;
    uint16_t voltage_mv;

    status = BQ76920_ReadMultiReg(BQ76920_VC1_HI, buffer, 10);
    if (status != 0) { *reg_error = BQ76920_VC1_HI; return 1; }

    for (i = 0; i < 5; i++) {
        raw_adc = ((uint16_t)buffer[2*i] << 8) | buffer[2*i + 1];
        product_uv = (uint32_t)raw_adc * GAIN_uV;
        voltage_mv = (uint16_t)((product_uv + 500) / 1000) + OFFSET_mv;
        voltages[i] = voltage_mv;
    }
    *reg_error = 0xFF;
    return 0;
}

uint8_t VCC_BAT_MV(uint16_t *bat, uint8_t *reg_error)
{
    uint8_t buffer[2];
    uint8_t status;
    uint16_t bat_raw;
    uint16_t voltage_mv;

    status = BQ76920_ReadMultiReg(BQ76920_BAT_HI, buffer, 2);
    if (status != 0) { *reg_error = BQ76920_BAT_HI; return 1; }

    bat_raw = ((uint16_t)buffer[0] << 8) | buffer[1];
    voltage_mv = (uint16_t)(((4 * GAIN_uV * bat_raw) / 1000) + (5 * OFFSET_mv));
    *bat = voltage_mv;
    *reg_error = 0xFF;
    return 0;
}

uint8_t TemperaTure_TS1(float *ts1, uint8_t *reg_error)
{
    uint8_t buffer[2];
    uint16_t ts1_raw;
    float v_ts, r_therm;

    *ts1 = -273.15f;
    if (BQ76920_ReadMultiReg(BQ76920_TS1_HI, buffer, 2) != 0) {
        *reg_error = BQ76920_TS1_HI; return 1;
    }
    ts1_raw = ((uint16_t)buffer[0] << 8) | buffer[1];
    v_ts = ts1_raw * 0.000382f;

    if (v_ts <= 0.0f || v_ts >= 3.3f) { *reg_error = 0xF1; return 1; }
    r_therm = 10000.0f * v_ts / (3.3f - v_ts);
    if (r_therm < 100.0f || r_therm > 50000.0f) { *reg_error = 0xF2; return 1; }

    const float B = 3435.0f;
    const float T0 = 298.15f;
    const float R0 = 10000.0f;
    float t_inv = 1.0f / T0 + (1.0f / B) * logf(r_therm / R0);
    float temp_k = 1.0f / t_inv;
    *ts1 = temp_k - 273.15f;
    *reg_error = 0xFF;
    return 0;
}

uint8_t CC_A(float *CC_A, uint8_t *reg_error)
{
    uint8_t buffer[2];
    int16_t cc_raw;

    if (BQ76920_ReadMultiReg(BQ76920_CC_HI, buffer, 2) != 0) {
        *reg_error = BQ76920_CC_HI; return 1;
    }
    cc_raw = ((int16_t)buffer[0] << 8) | buffer[1];
    *CC_A = ((cc_raw * 8.44f) / 1000.0f) / 5.0f;
    *reg_error = 0xFF;
    return 0;
}

uint8_t BQ76920_ControlFET(uint16_t cmd, uint8_t *reg_error)
{
    uint8_t CTRL2, status;
    uint8_t bit_pos = 0, target_state = 0;

    switch (cmd) {
        case DSG_ON:  bit_pos = 1; target_state = 1; break;
        case DSG_OFF: bit_pos = 1; target_state = 0; break;
        case CHG_ON:  bit_pos = 0; target_state = 1; break;
        case CHG_OFF: bit_pos = 0; target_state = 0; break;
        default: *reg_error = 0x00; return 1;
    }

    status = BQ76920_ReadReg(BQ76920_SYS_CTRL2, &CTRL2);
    if (status) { *reg_error = BQ76920_SYS_CTRL2; return 1; }

    if (target_state == 1) {
        if (CTRL2 & (1 << bit_pos)) { *reg_error = 0xFF; return 0; }
        CTRL2 |= (1 << bit_pos);
    } else {
        if (!(CTRL2 & (1 << bit_pos))) { *reg_error = 0xFF; return 0; }
        CTRL2 &= ~(1 << bit_pos);
    }

    status = BQ76920_WriteReg(BQ76920_SYS_CTRL2, CTRL2);
    if (status) { *reg_error = BQ76920_SYS_CTRL2; return 1; }
    status = BQ76920_ReadReg(BQ76920_SYS_CTRL2, &CTRL2);
    if (status) { *reg_error = BQ76920_SYS_CTRL2; return 1; }
    *reg_error = 0xFF;
    return 0;
}

uint8_t status_reg(uint8_t *SYS_REG, uint8_t *reg_error) {
    uint8_t raw = 0;
    if (BQ76920_ReadReg(BQ76920_SYS_STAT, &raw)) {
        *reg_error = BQ76920_SYS_STAT; *SYS_REG = 0; return 1;
    }
    *SYS_REG = raw;
    *reg_error = 0xFF;
    return 0;
}

uint8_t ClearSysStatBit(uint8_t bitMask, uint8_t *reg_error) {
    if (BQ76920_WriteReg(BQ76920_SYS_STAT, bitMask)) {
        if (reg_error) *reg_error = BQ76920_SYS_STAT; return 1;
    }
    uint8_t sys_stat;
    if (BQ76920_ReadReg(BQ76920_SYS_STAT, &sys_stat)) {
        if (reg_error) *reg_error = BQ76920_SYS_STAT; return 1;
    }
    if (sys_stat & bitMask) {
        if (reg_error) *reg_error = BQ76920_SYS_STAT; return 1;
    }
    return 0;
}

uint8_t SetCellBalance(uint8_t cellIndex, uint8_t enable, uint8_t *reg_error) {
    if (cellIndex < 1 || cellIndex > 5) return 1;
    uint8_t regAddr = BQ76920_CELLBAL1;
    uint8_t mask = 1 << (cellIndex - 1);
    uint8_t val;
    if (BQ76920_ReadReg(regAddr, &val)) { if (reg_error) *reg_error = regAddr; return 1; }
    if (enable) val |= mask; else val &= ~mask;
    if (BQ76920_WriteReg(regAddr, val)) { if (reg_error) *reg_error = regAddr; return 1; }
    uint8_t check_val;
    if (BQ76920_ReadReg(regAddr, &check_val)) { if (reg_error) *reg_error = regAddr; return 1; }
    if (check_val != val) { if (reg_error) *reg_error = regAddr; return 1; }
    return 0;
}
