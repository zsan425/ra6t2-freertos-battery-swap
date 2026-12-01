#ifndef __APP_RTOS_H__
#define __APP_RTOS_H__

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

/* ==================== 任务优先级规划（数值越大优先级越高） ==================== */
#define RTOS_PRIO_CLOUD        ( tskIDLE_PRIORITY + 1U )   /* 1: ESP8266 + OneNET MQTT（可被抢占） */
#define RTOS_PRIO_DEBUG        ( tskIDLE_PRIORITY + 2U )   /* 2: 调试串口 CLI */
#define RTOS_PRIO_HMI          ( tskIDLE_PRIORITY + 2U )   /* 2: 串口屏 + 物理按键 */
#define RTOS_PRIO_BMS          ( tskIDLE_PRIORITY + 3U )   /* 3: BMS 帧解析 + 电量监测 */
#define RTOS_PRIO_MOTION       ( tskIDLE_PRIORITY + 4U )   /* 4: 三轴自动化换电/充电状态机（高实时） */
#define RTOS_PRIO_WATCHDOG     ( tskIDLE_PRIORITY + 5U )   /* 5: 多任务健康监控 + 硬件看门狗喂狗 */

/* ==================== 任务栈大小（单位：word = 4 bytes） ==================== */
#define RTOS_STACK_WATCHDOG    ( 256U )   /* 1024 B */
#define RTOS_STACK_MOTION      ( 512U )   /* 2048 B */
#define RTOS_STACK_BMS         ( 384U )   /* 1536 B */
#define RTOS_STACK_HMI         ( 512U )   /* 2048 B */
#define RTOS_STACK_DEBUG       ( 640U )   /* 2560 B */
#define RTOS_STACK_CLOUD       ( 768U )   /* 3072 B */

/* ==================== 看门狗多任务心跳位 ==================== */
#define WDT_BIT_MOTION         ( 1UL << 0 )
#define WDT_BIT_BMS            ( 1UL << 1 )
#define WDT_BIT_HMI            ( 1UL << 2 )
#define WDT_BIT_CLOUD          ( 1UL << 3 )
/* 硬件 NMI 复位仅绑定关键实时任务（Motion/BMS/HMI）；Cloud 走独立软监控防止 WiFi 抖动误复位机械臂 */
#define WDT_HARD_TASK_BITS     ( WDT_BIT_MOTION | WDT_BIT_BMS | WDT_BIT_HMI )
#define WDT_ALL_TASK_BITS      ( WDT_HARD_TASK_BITS | WDT_BIT_CLOUD )

/* ==================== 运动控制命令（跨任务投递至 Task_Motion） ==================== */
typedef enum {
    MOTION_CMD_AUTO_START = 0,
    MOTION_CMD_AUTO_STOP,
    MOTION_CMD_CHARGE_START,
    MOTION_CMD_CHARGE_STOP,
    MOTION_CMD_RESET_ALL_AXIS
} rtos_motion_cmd_t;

/* ==================== HMI 通知事件（Task_Motion → Task_HMI） ==================== */
typedef enum {
    HMI_EVT_SWAP_COMPLETE = 0,
    HMI_EVT_SWAP_ABORTED
} rtos_hmi_evt_type_t;

typedef struct {
    rtos_hmi_evt_type_t type;
    uint32_t            elapsed_sec;
    char                bat_id[20];
    float               cost;
} rtos_hmi_event_t;

/* ==================== 云平台事件（Task_Motion / CLI → Task_Cloud） ==================== */
typedef enum {
    CLOUD_EVT_START_CONNECT = 0,
    CLOUD_EVT_POST_SWAP_RESTART,
    CLOUD_EVT_REPORT_NOW
} rtos_cloud_evt_t;

/* ==================== 全局 RTOS 句柄 ==================== */
extern SemaphoreHandle_t  g_bms_mutex;
extern SemaphoreHandle_t  g_printf_mutex;
extern SemaphoreHandle_t  g_hmi_mutex;
extern SemaphoreHandle_t  g_bms_rx_sem;
extern QueueHandle_t      g_motion_cmd_queue;
extern QueueHandle_t      g_hmi_event_queue;
extern QueueHandle_t      g_cloud_event_queue;
extern EventGroupHandle_t g_wdt_event_group;

/* ==================== 生命周期 & 工具 API ==================== */
void RTOS_InitAndStart(void);
bool RTOS_IsRunning(void);
void RTOS_DelayMs(uint32_t ms);

/* 跨任务安全投递接口（可在任意任务中调用） */
bool RTOS_SendMotionCmd(rtos_motion_cmd_t cmd);
bool RTOS_SendCloudEvent(rtos_cloud_evt_t evt);

/* ISR 唤醒接口（由 UART 回调调用，要求对应中断优先级 >= 5） */
void RTOS_PostDebugCmdFromISR(const char *line);
void RTOS_NotifyBmsRxFromISR(void);
void RTOS_NotifyScreenTxFromISR(void);
bool RTOS_WaitScreenTx(uint32_t timeout_ms);
void RTOS_ResetScreenTxSem(void);
uint32_t RTOS_GetRunTimeCounter(void);

/* 串口打印互斥锁（返回是否成功持锁；调度器启动前返回 true） */
bool RTOS_PrintfLock(void);
void RTOS_PrintfUnlock(void);

/* BMS 共享数据/串口访问互斥锁（返回是否成功持锁；调度器启动前返回 true） */
bool RTOS_BmsLock(void);
void RTOS_BmsUnlock(void);

/* 调试 CLI：打印 FreeRTOS 任务栈水位、堆使用与运行状态 */
void RTOS_PrintStats(void);

#endif /* __APP_RTOS_H__ */
