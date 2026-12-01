#ifndef _ESP8266_H_
#define _ESP8266_H_

#include <stdint.h>
#include <stdbool.h>

#define REV_OK     0   /* 接收完成标志 */
#define REV_WAIT   1   /* 接收未完成标志 */

void ESP8266_UART_Init(void);   /* 打开 ESP 串口（g_esp_uart），失败会 assert */
void ESP8266_HwReset(void);     /* 硬件复位 ESP：EN 引脚拉低再拉高（需接线 + 配置 ESP_EN_PIN） */
void ESP8266_Clear(void);
int  ESP8266_SendCmd(char *cmd, char *res);   /* 0=成功 1=失败 */
int  ESP8266_SendData(unsigned char *data, unsigned short len);   /* 0=成功 1=发送失败 */
bool ESP8266_SendCmdNB(const char *cmd);      /* 非阻塞发一行 AT 命令，不等待应答 */
bool ESP8266_CheckResponse(const char *expect);/* 非阻塞查应答：帧收完且含 expect → true */
unsigned char *ESP8266_GetIPD_NB(void);   /* 非阻塞单次扫描：中断只收字节，主循环轮询到 "+IPD," 才解析；调用方处理完须 Clear */

/* AT 调试：直接发一条 AT 指令并打印原始回复（测存活/扫 WiFi/查连接状态） */
extern volatile uint8_t g_esp_at_busy;   /* 调试中置1，ONENET_Process 暂停 */
void ESP8266_DebugCmd(const char *cmd);
void ESP8266_DumpRx(void);   /* 打印当前接收缓冲（连接失败时看 ESP 原始回复） */

#endif
