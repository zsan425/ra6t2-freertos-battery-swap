#include "app_rtos.h"
#include "hal_data.h"
#include "led/bsp_led.h"
#include "key/bsp_key.h"
#include "debug_uart/bsp_debug_uart.h"
#include "bms_uart/bsp_bms_uart.h"
#include "screen_uart/bsp_screen_uart.h"
#include "hmi_manager/bsp_hmi_manager.h"
#include "motor_axis/bsp_motor_axis.h"
#include "servo/bsp_servo.h"
#include "wdt/bsp_wdt.h"
#include "wdt/bsp_nvram.h"
#include "battery_monitor/bsp_battery_monitor.h"
#include "bsp_automation/bsp_automation.h"
#include "bsp_automation/bsp_autocharge.h"
#include "network/esp8266.h"
#include "network/onenet.h"
#include <stdio.h>
#include <string.h>

extern volatile uint32_t g_sys_tick;
extern volatile bool     uart9_cmd_ready;
extern char              cmd_buf[];
extern void              uart9_process_cmd(char *str);

/* ==================== 全局同步对象 ==================== */
SemaphoreHandle_t  g_bms_mutex         = NULL;
SemaphoreHandle_t  g_printf_mutex      = NULL;
SemaphoreHandle_t  g_hmi_mutex         = NULL;
SemaphoreHandle_t  g_bms_rx_sem        = NULL;
static SemaphoreHandle_t s_screen_tx_sem = NULL;
static QueueHandle_t     s_debug_cmd_queue = NULL;
#define DEBUG_CMD_LINE_MAX  64U
QueueHandle_t      g_motion_cmd_queue  = NULL;
QueueHandle_t      g_hmi_event_queue   = NULL;
QueueHandle_t      g_cloud_event_queue = NULL;
EventGroupHandle_t g_wdt_event_group   = NULL;

/* ==================== 任务句柄（用于 RTOS_PrintStats） ==================== */
static TaskHandle_t s_task_wdt    = NULL;
static TaskHandle_t s_task_motion = NULL;
static TaskHandle_t s_task_bms    = NULL;
static TaskHandle_t s_task_hmi    = NULL;
static TaskHandle_t s_task_debug  = NULL;
static TaskHandle_t s_task_cloud  = NULL;

/* ==================== 基础工具 ==================== */
bool RTOS_IsRunning(void)
{
    return (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
}

void RTOS_DelayMs(uint32_t ms)
{
    if (ms == 0U)
    {
        return;
    }

    if (RTOS_IsRunning())
    {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
    else
    {
        R_BSP_SoftwareDelay(ms, BSP_DELAY_UNITS_MILLISECONDS);
    }
}

bool RTOS_PrintfLock(void)
{
    if (!RTOS_IsRunning() || (g_printf_mutex == NULL))
    {
        return true;
    }
    return (xSemaphoreTakeRecursive(g_printf_mutex, pdMS_TO_TICKS(100)) == pdPASS);
}

void RTOS_PrintfUnlock(void)
{
    if (RTOS_IsRunning() && (g_printf_mutex != NULL))
    {
        (void)xSemaphoreGiveRecursive(g_printf_mutex);
    }
}

bool RTOS_BmsLock(void)
{
    if (!RTOS_IsRunning() || (g_bms_mutex == NULL))
    {
        return true;
    }
    return (xSemaphoreTakeRecursive(g_bms_mutex, pdMS_TO_TICKS(200)) == pdPASS);
}

void RTOS_BmsUnlock(void)
{
    if (RTOS_IsRunning() && (g_bms_mutex != NULL))
    {
        (void)xSemaphoreGiveRecursive(g_bms_mutex);
    }
}

bool RTOS_SendMotionCmd(rtos_motion_cmd_t cmd)
{
    if (!RTOS_IsRunning() || (g_motion_cmd_queue == NULL))
    {
        return false;
    }
    return (xQueueSend(g_motion_cmd_queue, &cmd, pdMS_TO_TICKS(50)) == pdPASS);
}

bool RTOS_SendCloudEvent(rtos_cloud_evt_t evt)
{
    if (!RTOS_IsRunning() || (g_cloud_event_queue == NULL))
    {
        return false;
    }
    return (xQueueSend(g_cloud_event_queue, &evt, pdMS_TO_TICKS(50)) == pdPASS);
}

void RTOS_PostDebugCmdFromISR(const char *line)
{
    if (RTOS_IsRunning() && (s_debug_cmd_queue != NULL) && (line != NULL))
    {
        char copy[DEBUG_CMD_LINE_MAX];
        size_t i = 0U;
        while ((i < (DEBUG_CMD_LINE_MAX - 1U)) && (line[i] != '\0'))
        {
            copy[i] = line[i];
            i++;
        }
        copy[i] = '\0';
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        (void)xQueueSendFromISR(s_debug_cmd_queue, copy, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void RTOS_NotifyBmsRxFromISR(void)
{
    if (RTOS_IsRunning() && (g_bms_rx_sem != NULL))
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xSemaphoreGiveFromISR(g_bms_rx_sem, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void RTOS_NotifyScreenTxFromISR(void)
{
    if (RTOS_IsRunning() && (s_screen_tx_sem != NULL))
    {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xSemaphoreGiveFromISR(s_screen_tx_sem, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void RTOS_ResetScreenTxSem(void)
{
    if (RTOS_IsRunning() && (s_screen_tx_sem != NULL))
    {
        (void)xSemaphoreTake(s_screen_tx_sem, 0);
    }
}

bool RTOS_WaitScreenTx(uint32_t timeout_ms)
{
    if (!RTOS_IsRunning() || (s_screen_tx_sem == NULL))
    {
        return false;
    }
    return (xSemaphoreTake(s_screen_tx_sem, pdMS_TO_TICKS(timeout_ms)) == pdPASS);
}

uint32_t RTOS_GetRunTimeCounter(void)
{
    /* 120MHz / 1024 ≈ 117.19 kHz (~8.53us/tick), 32-bit 溢出周期约 10.2 小时 */
    return (uint32_t)(DWT->CYCCNT >> 10U);
}

/* ==================== 安全急停辅助 ==================== */
static void rtos_emergency_stop_outputs(void)
{
    R_GPT_OutputDisable((timer_ctrl_t *)g_axis_x.p_ctrl, GPT_IO_PIN_GTIOCB);
    R_GPT_OutputDisable((timer_ctrl_t *)g_axis_y.p_ctrl, GPT_IO_PIN_GTIOCB);
    R_GPT_OutputDisable((timer_ctrl_t *)g_axis_z.p_ctrl, GPT_IO_PIN_GTIOCB);
}

/* ==================== FreeRTOS Hooks ==================== */
void vApplicationTickHook(void)
{
    g_sys_tick++;
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    rtos_emergency_stop_outputs();
    NVRAM_SaveOnFault((int32_t)g_axis_x.pos_steps,
                      (int32_t)g_axis_y.pos_steps,
                      (int32_t)g_axis_z.pos_steps,
                      2U);
    taskDISABLE_INTERRUPTS();
    /* 停机等待 NMI WDT 复位 */
    for (;;)
    {
    }
}

void vApplicationMallocFailedHook(void)
{
    rtos_emergency_stop_outputs();
    NVRAM_SaveOnFault((int32_t)g_axis_x.pos_steps,
                      (int32_t)g_axis_y.pos_steps,
                      (int32_t)g_axis_z.pos_steps,
                      3U);
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

void RTOS_AssertFailed(const char *file, int line)
{
    (void)file;
    (void)line;
    rtos_emergency_stop_outputs();
    NVRAM_SaveOnFault((int32_t)g_axis_x.pos_steps,
                      (int32_t)g_axis_y.pos_steps,
                      (int32_t)g_axis_z.pos_steps,
                      4U);
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

/* ============================================================================
 *  Task 1: Task_Watchdog (Prio 5)
 *  多任务健康监控：所有关键任务均在超时窗口内上报心跳时才喂硬件 WDT；
 *  若任一关键任务死锁，停止喂狗 → 硬件 NMI WDT 保存三轴步数并复位。
 * ============================================================================ */
static void Task_Watchdog(void *pvParameters)
{
    (void)pvParameters;
    uint32_t alive_mask     = 0U;
    uint32_t last_hard_tick = g_sys_tick;
    uint32_t last_cloud_tick = g_sys_tick;

    for (;;)
    {
        EventBits_t bits = xEventGroupWaitBits(
            g_wdt_event_group,
            WDT_ALL_TASK_BITS,
            pdTRUE,
            pdFALSE,
            pdMS_TO_TICKS(100)
        );

        alive_mask |= (uint32_t)bits;

        if ((bits & WDT_BIT_CLOUD) != 0U)
        {
            last_cloud_tick = g_sys_tick;
        }
        else if ((uint32_t)(g_sys_tick - last_cloud_tick) >= 15000U)
        {
            /* 云任务软超时：不复位机械臂 MCU，仅请求重启云连接/ESP */
            last_cloud_tick = g_sys_tick;
            (void)RTOS_SendCloudEvent(CLOUD_EVT_POST_SWAP_RESTART);
        }

        if ((alive_mask & WDT_HARD_TASK_BITS) == WDT_HARD_TASK_BITS)
        {
            alive_mask     &= ~WDT_HARD_TASK_BITS;
            last_hard_tick  = g_sys_tick;
            WDT_Feed();
        }
        else if ((uint32_t)(g_sys_tick - last_hard_tick) < 1500U)
        {
            WDT_Feed();
        }
        /* 关键实时任务(Motion/BMS/HMI)任一超时 >1.5s → 停止喂狗，由 NMI WDT 保护复位 */
    }
}

/* ============================================================================
 *  Task 2: Task_Motion (Prio 4)
 *  高实时性三轴自动化换电 / 自动充电状态机（5ms 固定周期）
 * ============================================================================ */
static void Task_Motion(void *pvParameters)
{
    (void)pvParameters;
    TickType_t   xLastWakeTime   = xTaskGetTickCount();
    uint32_t     swap_start_tick = 0U;
    auto_state_t prev_auto_state = ASTATE_IDLE;
    rtos_motion_cmd_t cmd;

    for (;;)
    {
        /* 1) 处理来自按键 / HMI / Debug CLI / 云平台的运动指令 */
        while (xQueueReceive(g_motion_cmd_queue, &cmd, 0) == pdPASS)
        {
            switch (cmd)
            {
                case MOTION_CMD_AUTO_START:
                    Auto_Start();
                    break;
                case MOTION_CMD_AUTO_STOP:
                    Auto_Stop();
                    break;
                case MOTION_CMD_CHARGE_START:
                    AutoCharge_Start();
                    break;
                case MOTION_CMD_CHARGE_STOP:
                    AutoCharge_Stop();
                    break;
                case MOTION_CMD_RESET_ALL_AXIS:
                    if (g_auto_run || g_charge_run)
                    {
                        printf("[MOTION] Busy, axis reset rejected\r\n");
                        break;
                    }
                    Motor_Axis_ResetPos(&g_axis_x);
                    Motor_Axis_ResetPos(&g_axis_y);
                    Motor_Axis_ResetPos(&g_axis_z);
                    printf("[MOTION] Resetting all axis\r\n");
                    break;
                default:
                    break;
            }
        }

        /* 2) 推进业务状态机（充电 / 自动换电） */
        if (g_charge_run)
        {
            AutoCharge_Process();
        }
        else if (g_auto_run)
        {
            Auto_Process();
        }

        /* 3) 换电状态转换事件检测 → 通知 HMI & 云平台任务 */
        auto_state_t cur_auto_state = Auto_GetState();

        if ((prev_auto_state == ASTATE_IDLE) &&
            (cur_auto_state != ASTATE_IDLE) &&
            (cur_auto_state != ASTATE_DONE) &&
            (cur_auto_state != ASTATE_ERROR))
        {
            swap_start_tick = g_sys_tick;
            printf("[MOTION] swap started, tick=%lu\r\n", (unsigned long)swap_start_tick);
        }

        if ((prev_auto_state != ASTATE_DONE) && (cur_auto_state == ASTATE_DONE))
        {
            rtos_hmi_event_t evt;
            evt.type        = HMI_EVT_SWAP_COMPLETE;
            evt.elapsed_sec = (g_sys_tick - swap_start_tick) / 1000U;
            evt.cost        = 0.00f;
            snprintf(evt.bat_id, sizeof(evt.bat_id), "BAT-%04d", (int)(g_sys_tick % 10000U));
            (void)xQueueSend(g_hmi_event_queue, &evt, 0);

            NVRAM_RecordSwapDone();
            printf("[MOTION] swap done, elapsed=%lus\r\n", (unsigned long)evt.elapsed_sec);
            (void)RTOS_SendCloudEvent(CLOUD_EVT_POST_SWAP_RESTART);
        }
        else if ((prev_auto_state != ASTATE_IDLE) &&
                 (prev_auto_state != ASTATE_DONE) &&
                 (cur_auto_state == ASTATE_IDLE))
        {
            rtos_hmi_event_t evt;
            memset(&evt, 0, sizeof(evt));
            evt.type = HMI_EVT_SWAP_ABORTED;
            (void)xQueueSend(g_hmi_event_queue, &evt, 0);
            printf("[MOTION] swap aborted, back to standby\r\n");
        }

        prev_auto_state = cur_auto_state;

        /* 4) 上报心跳并精确等待下一 5ms 节拍 */
        xEventGroupSetBits(g_wdt_event_group, WDT_BIT_MOTION);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5));
    }
}

/* ============================================================================
 *  Task 3: Task_BMS (Prio 3)
 *  BMS 串口帧接收解析 + 周期电池监测 + 20s 空闲数据刷新
 * ============================================================================ */
static void Task_BMS(void *pvParameters)
{
    (void)pvParameters;
    uint32_t s_hmi_bms_tick = 18000U;   /* 上电约 2s 后首次请求 */

    for (;;)
    {
        /* ISR 收到 BMS 字节立即唤醒，否则每 20ms 巡检一次 */
        (void)xSemaphoreTake(g_bms_rx_sem, pdMS_TO_TICKS(20));

        if (RTOS_BmsLock())
        {
            uart3_process_rx();
            BATMON_Process();

            if (!g_auto_run && !g_charge_run &&
                ((uint32_t)(g_sys_tick - s_hmi_bms_tick) >= 20000U))
            {
                s_hmi_bms_tick = g_sys_tick;
                uart3_request_data();
            }
            RTOS_BmsUnlock();
            /* 仅实际持锁完成巡检后才上报心跳，防锁死假活 */
            xEventGroupSetBits(g_wdt_event_group, WDT_BIT_BMS);
        }
    }
}

/* ============================================================================
 *  Task 4: Task_HMI (Prio 2)
 *  串口屏触摸轮询 / 状态同步 / 页面刷新 + 物理按键扫描（20ms 节拍）
 * ============================================================================ */
static void Task_HMI(void *pvParameters)
{
    (void)pvParameters;
    TickType_t       xLastWakeTime = xTaskGetTickCount();
    rtos_hmi_event_t evt;

    for (;;)
    {
        /* 1) 物理按键扫描（20ms 自然消抖） */
        if (Key_Scan(KEY1_SW2_PIN))
        {
            LED2_TOGGLE;
            if (g_auto_run)
            {
                /* 急停不依赖队列余量：立即硬件停轴并置位急停锁存 */
                Auto_Stop();
                (void)RTOS_SendMotionCmd(MOTION_CMD_AUTO_STOP);
            }
            else
            {
                (void)RTOS_SendMotionCmd(MOTION_CMD_AUTO_START);
            }
        }
        if (Key_Scan(KEY2_SW3_PIN))
        {
            (void)RTOS_SendMotionCmd(MOTION_CMD_RESET_ALL_AXIS);
        }

        /* 2) 串口屏触摸与页面状态同步 */
        if (xSemaphoreTake(g_hmi_mutex, pdMS_TO_TICKS(50)) == pdPASS)
        {
            screen_poll_touch();
            screen_uart_process_rx();
            HMI_HandleTouch();

            HMI_SyncAutoState(Auto_GetState());

            while (xQueueReceive(g_hmi_event_queue, &evt, 0) == pdPASS)
            {
                if (evt.type == HMI_EVT_SWAP_COMPLETE)
                {
                    HMI_ShowComplete(evt.elapsed_sec, evt.bat_id, evt.cost);
                }
                else if (evt.type == HMI_EVT_SWAP_ABORTED)
                {
                    HMI_GoStandby();
                }
            }

            HMI_UpdateStandby();
            xSemaphoreGive(g_hmi_mutex);
        }

        xEventGroupSetBits(g_wdt_event_group, WDT_BIT_HMI);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20));
    }
}

/* ============================================================================
 *  Task 5: Task_DebugCLI (Prio 2)
 *  事件驱动调试串口命令行（ISR 收到换行符唤醒，平时 0 CPU 占用）
 * ============================================================================ */
static void Task_DebugCLI(void *pvParameters)
{
    (void)pvParameters;
    char line[DEBUG_CMD_LINE_MAX];

    for (;;)
    {
        /* 从命令队列接收完整行副本，彻底消除单缓冲 cmd_buf 与 ISR 覆写竞态 */
        if (xQueueReceive(s_debug_cmd_queue, line, portMAX_DELAY) == pdPASS)
        {
            uart9_process_cmd(line);
        }
    }
}

/* ============================================================================
 *  Task 6: Task_Cloud (Prio 1)
 *  ESP8266 + OneNET MQTT 联网任务（低优先级，绝不阻塞电机与安全逻辑）
 * ============================================================================ */
static void Task_Cloud(void *pvParameters)
{
    (void)pvParameters;
    rtos_cloud_evt_t evt;

    /* 启动非阻塞联网状态机 */
    ONENET_StartConnect();

    for (;;)
    {
        while (xQueueReceive(g_cloud_event_queue, &evt, 0) == pdPASS)
        {
            switch (evt)
            {
                case CLOUD_EVT_START_CONNECT:
                    ONENET_StartConnect();
                    break;
                case CLOUD_EVT_POST_SWAP_RESTART:
                    ONENET_PostSwapRestart();
                    break;
                case CLOUD_EVT_REPORT_NOW:
                    ONENET_Report();
                    break;
                default:
                    break;
            }
        }

        ONENET_Process();

        xEventGroupSetBits(g_wdt_event_group, WDT_BIT_CLOUD);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ==================== 诊断打印（CLI 命令: RTOS / STATS） ==================== */
static char task_state_char(eTaskState st)
{
    switch (st)
    {
        case eRunning:   return 'X';
        case eReady:     return 'R';
        case eBlocked:   return 'B';
        case eSuspended: return 'S';
        case eDeleted:   return 'D';
        default:         return '?';
    }
}

void RTOS_PrintStats(void)
{
    TaskStatus_t stats[10];
    uint32_t     total_runtime = 0U;
    UBaseType_t  count = uxTaskGetSystemState(stats, 10U, &total_runtime);

    printf("=== FreeRTOS Status (tick=%lu ms) ===\r\n", (unsigned long)xTaskGetTickCount());
    printf("  Heap free : %u B (min ever: %u B / %u B)\r\n",
           (unsigned)xPortGetFreeHeapSize(),
           (unsigned)xPortGetMinimumEverFreeHeapSize(),
           (unsigned)configTOTAL_HEAP_SIZE);
    printf("  %-12s St Prio  CPU%%   StackFree\r\n", "Task");

    for (UBaseType_t i = 0; i < count; i++)
    {
        uint32_t pct_x10 = 0U;
        if (total_runtime > 0U)
        {
            pct_x10 = (uint32_t)(((uint64_t)stats[i].ulRunTimeCounter * 1000ULL) / (uint64_t)total_runtime);
        }
        printf("  %-12s %c  %2u   %3lu.%1lu%%  %3u w (%u B)\r\n",
               stats[i].pcTaskName,
               task_state_char(stats[i].eCurrentState),
               (unsigned)stats[i].uxCurrentPriority,
               (unsigned long)(pct_x10 / 10U),
               (unsigned long)(pct_x10 % 10U),
               (unsigned)stats[i].usStackHighWaterMark,
               (unsigned)(stats[i].usStackHighWaterMark * sizeof(StackType_t)));
    }
}

/* ==================== 创建所有 RTOS 对象并启动调度器 ==================== */
void RTOS_InitAndStart(void)
{
    g_bms_mutex         = xSemaphoreCreateRecursiveMutex();
    g_printf_mutex      = xSemaphoreCreateRecursiveMutex();
    g_hmi_mutex         = xSemaphoreCreateMutex();
    g_bms_rx_sem        = xSemaphoreCreateBinary();
    s_screen_tx_sem     = xSemaphoreCreateBinary();
    s_debug_cmd_queue   = xQueueCreate(3, DEBUG_CMD_LINE_MAX);
    g_motion_cmd_queue  = xQueueCreate(8, sizeof(rtos_motion_cmd_t));
    g_hmi_event_queue   = xQueueCreate(4, sizeof(rtos_hmi_event_t));
    g_cloud_event_queue = xQueueCreate(4, sizeof(rtos_cloud_evt_t));
    g_wdt_event_group   = xEventGroupCreate();

    configASSERT(g_bms_mutex != NULL);
    configASSERT(g_printf_mutex != NULL);
    configASSERT(g_hmi_mutex != NULL);
    configASSERT(g_bms_rx_sem != NULL);
    configASSERT(s_screen_tx_sem != NULL);
    configASSERT(s_debug_cmd_queue != NULL);
    configASSERT(g_motion_cmd_queue != NULL);
    configASSERT(g_hmi_event_queue != NULL);
    configASSERT(g_cloud_event_queue != NULL);
    configASSERT(g_wdt_event_group != NULL);

    BaseType_t ok = pdPASS;
    ok &= xTaskCreate(Task_Watchdog, "Watchdog", RTOS_STACK_WATCHDOG, NULL, RTOS_PRIO_WATCHDOG, &s_task_wdt);
    ok &= xTaskCreate(Task_Motion,   "Motion",   RTOS_STACK_MOTION,   NULL, RTOS_PRIO_MOTION,   &s_task_motion);
    ok &= xTaskCreate(Task_BMS,      "BMS",      RTOS_STACK_BMS,      NULL, RTOS_PRIO_BMS,      &s_task_bms);
    ok &= xTaskCreate(Task_HMI,      "HMI",      RTOS_STACK_HMI,      NULL, RTOS_PRIO_HMI,      &s_task_hmi);
    ok &= xTaskCreate(Task_DebugCLI, "DebugCLI", RTOS_STACK_DEBUG,    NULL, RTOS_PRIO_DEBUG,    &s_task_debug);
    ok &= xTaskCreate(Task_Cloud,    "Cloud",    RTOS_STACK_CLOUD,    NULL, RTOS_PRIO_CLOUD,    &s_task_cloud);
    configASSERT(ok == pdPASS);

    printf("[RTOS] Starting FreeRTOS scheduler (6 tasks, heap=%u B)...\r\n",
           (unsigned)configTOTAL_HEAP_SIZE);

    vTaskStartScheduler();

    /* 正常情况下永不返回 */
    for (;;)
    {
    }
}
