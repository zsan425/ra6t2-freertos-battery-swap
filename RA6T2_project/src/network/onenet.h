#ifndef _ONENET_H_
#define _ONENET_H_

#include <stdint.h>

void ONENET_Init(void);
void ONENET_StartConnect(void);   /* 启动/重连时阻塞建立网络+MQTT（0 走失败后 10s 后台重试） */
void ONENET_PostSwapRestart(void);/* 换电完成：硬件复位 ESP + 自动重连（供 hal_entry 换电完成时调用） */
void ONENET_Process(void);
void ONENET_Report(void);
void ONENET_SetSwapStatus(uint8_t status, const char *msg);
void ONENET_TestSwapCmd(void);   /* 模拟小程序下发换电指令（调试用） */

/* 换电状态（与物模型 swap_status 枚举一致） */
#define SWAP_STATUS_IDLE    0
#define SWAP_STATUS_RUNNING 1
#define SWAP_STATUS_OK      2
#define SWAP_STATUS_FAIL    3

/* 过程文字（\u 转义 = UTF-8 中文，避免源文件编码问题） */
#define MSG_START    "\u5f00\u59cb\u6362\u7535"
#define MSG_SCAN     "\u6b63\u5728\u68c0\u6d4b\u7535\u6c60\u4ed3"
#define MSG_TAKE     "\u6b63\u5728\u53d6\u51fa\u65e7\u7535\u6c60"
#define MSG_TAKEN    "\u65e7\u7535\u6c60\u5df2\u53d6\u51fa"
#define MSG_INSTALL  "\u6b63\u5728\u5b89\u88c5\u65b0\u7535\u6c60"
#define MSG_RETURN   "\u6b63\u5728\u56de\u586b\u7a7a\u7535\u6c60"
#define MSG_DONE     "\u6362\u7535\u6210\u529f"
#define MSG_FAIL     "\u6362\u7535\u5931\u8d25"

#endif
