/* ==================================================================
 *  ESP8266 AT 驱动（参照 STM32 教程成熟写法重写，串口换成 RA6T2 FSP）
 *
 *  硬件：g_esp_uart（SCI4，TXD4=PB09 → ESP RX，RXD4=PB08 ← ESP TX，115200）
 * ================================================================== */
#include "esp8266.h"
#include "hal_data.h"          /* g_esp_uart_ctrl / g_esp_uart_cfg */
#include "wdt/bsp_wdt.h"       /* WDT_Feed */
#include "rtos/app_rtos.h"
#include "onenet_config.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

/* 发送超时（ms）：防止 TX 完成中断丢失 / Write 返回错误时永久死锁 */
#define ESP_TX_TIMEOUT_MS    100U

/* 硬件复位引脚：ESP 的 EN/CH_PD 接这个 GPIO（初始高电平，拉低=复位）。
 * 注意：改成你实际接的引脚！ */
#define ESP_EN_PIN  BSP_IO_PORT_03_PIN_11   /* PD11：接线 ESP 的 EN → PD11 */

extern volatile uint32_t g_sys_tick;   /* 1ms 系统滴答（SysTick_Handler 递增） */

static unsigned char esp8266_buf[512];
static volatile unsigned short esp8266_cnt = 0;
static unsigned short esp8266_cntPre = 0;
static volatile unsigned char g_esp_tx_done = 0;

/* ---------- FSP 串口回调（FSP 里 g_esp_uart 的 Callback 名必须叫这个） ---------- */
void esp_uart_callback(uart_callback_args_t *p_args)
{
    switch (p_args->event)
    {
        case UART_EVENT_RX_CHAR:
            /* 始终预留末字节 '\0'，避免主任务 strstr() 越界扫描 esp8266_buf */
            if (esp8266_cnt >= (sizeof(esp8266_buf) - 1U)) esp8266_cnt = 0U;
            esp8266_buf[esp8266_cnt++] = (unsigned char)p_args->data;
            esp8266_buf[esp8266_cnt]   = '\0';
            break;
        case UART_EVENT_TX_COMPLETE:
            g_esp_tx_done = 1;
            break;
        default:
            break;
    }
}

/* ---------- ESP8266 串口初始化（打开 UART + 报状态） ---------- */
void ESP8266_UART_Init(void)
{
    fsp_err_t err = R_SCI_B_UART_Open(&g_esp_uart_ctrl, &g_esp_uart_cfg);
    /* 不再打印 "ESP UART open"：它只代表MCU串口打开，对判断ESP是否在线无意义，
     * 且板子复位时还会重复刷屏。串口打不开会直接 assert 停在这里。 */
    assert(FSP_SUCCESS == err);
    /* 配置 EN 复位引脚为推挽输出高电平（ESP EN 默认高=运行，拉低=复位）。
     * 需要硬件把 ESP 的 EN/CH_PD 接到 ESP_EN_PIN。 */
    R_IOPORT_PinCfg(&g_ioport_ctrl, ESP_EN_PIN,
                    IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_HIGH);
}

/* ---------- 延时（RTOS 运行时让出 CPU，裸机阶段喂狗） ---------- */
static void esp_delay_ms(uint32_t ms)
{
    if (RTOS_IsRunning()) {
        RTOS_DelayMs(ms);
        return;
    }
    while (ms >= 10) {
        R_BSP_SoftwareDelay(10, BSP_DELAY_UNITS_MILLISECONDS);
        WDT_Feed();
        ms -= 10;
    }
    if (ms) {
        R_BSP_SoftwareDelay(ms, BSP_DELAY_UNITS_MILLISECONDS);
        WDT_Feed();
    }
}

/* ---------- 硬件复位 ESP：EN 拉低再拉高（需接线 + FSP 无占用该引脚） ----------
 * EN/CH_PD 默认高=运行，拉低 100ms 再释放 = 强制复位（相当于断电重启）。
 * 调用后需等 ~2s 让 ESP 重新启动，再发 AT。 */
void ESP8266_HwReset(void)
{
    printf("[ESP] HW reset via EN pin\r\n");
    R_IOPORT_PinWrite(&g_ioport_ctrl, ESP_EN_PIN, BSP_IO_LEVEL_LOW);
    esp_delay_ms(100);   /* 保持低 100ms（喂狗） */
    R_IOPORT_PinWrite(&g_ioport_ctrl, ESP_EN_PIN, BSP_IO_LEVEL_HIGH);
}

/* ---------- 串口发送（阻塞等待发送完成，带超时；成功 true，超时/出错 false） ---------- */
static bool esp_uart_write(const unsigned char *data, unsigned short len)
{
    fsp_err_t err;
    uint32_t tick_start;

    if (len == 0U)
    {
        return true;
    }

    g_esp_tx_done = 0;
    err = R_SCI_B_UART_Write(&g_esp_uart_ctrl, (uint8_t *)data, len);
    if (err != FSP_SUCCESS)
    {
        /* Write 返回错误（如 UART 未打开 / 上次发送未完成），直接退出，不进入死等 */
        printf("ESP8266: write err=%d\r\n", (int)err);
        return false;
    }

    tick_start = g_sys_tick;
    while (!g_esp_tx_done)
    {
        if ((uint32_t)(g_sys_tick - tick_start) >= ESP_TX_TIMEOUT_MS)
        {
            printf("ESP8266: TX timeout\r\n");
            return false;
        }
        if (RTOS_IsRunning())
        {
            vTaskDelay(1);
        }
        else
        {
            WDT_Feed();   /* 裸机阶段等待期间喂狗 */
        }
    }
    return true;
}

void ESP8266_Clear(void)
{
    memset(esp8266_buf, 0, sizeof(esp8266_buf));
    esp8266_cnt = 0;
    esp8266_cntPre = 0;   /* 重置帧完成检测，避免上一步残留误判 */
}

/* ---------- 等待接收完成（两次计数相同即认为收完一帧） ---------- */
static int ESP8266_WaitRecive(void)
{
    if (esp8266_cnt == 0) return REV_WAIT;
    if (esp8266_cnt == esp8266_cntPre) {
        esp8266_cnt = 0;
        return REV_OK;
    }
    esp8266_cntPre = esp8266_cnt;
    return REV_WAIT;
}

int ESP8266_SendCmd(char *cmd, char *res)
{
    unsigned char timeOut = 50;    /* 最多等 50*10ms = 500ms（缩短，防止长时间阻塞主循环） */

    /* TX 失败/超时：直接判失败，不再等应答 */
    if (!esp_uart_write((const unsigned char *)cmd, (unsigned short)strlen(cmd)))
    {
        return 1;
    }

    while (timeOut--) {
        if (ESP8266_WaitRecive() == REV_OK) {
            if (strstr((const char *)esp8266_buf, res) != NULL) {
                ESP8266_Clear();
                return 0;
            }
        }
        esp_delay_ms(10);
    }
    return 1;
}

/* ---------- 非阻塞发一行 AT 命令（不等待应答；配合 ESP8266_CheckResponse 使用） ---------- */
bool ESP8266_SendCmdNB(const char *cmd)
{
    return esp_uart_write((const unsigned char *)cmd, (unsigned short)strlen(cmd));
}

/* ---------- 非阻塞查应答：一帧收完且包含 expect → 清缓冲返回 true；垃圾帧自动清 ---------- */
bool ESP8266_CheckResponse(const char *expect)
{
    /* 直接查累计缓冲，不再依赖“帧完整”判定、也不清半截帧：
     * 原 WaitRecive 在回复分片时会清掉半截数据，导致 AT 明明回了 OK 却被判失败 */
    if (esp8266_cnt > 0 && strstr((const char *)esp8266_buf, expect) != NULL)
    {
        ESP8266_Clear();
        return true;
    }
    return false;
}

int ESP8266_SendData(unsigned char *data, unsigned short len)
{
    char cmdBuf[32];
    /* 不在发数据前清缓冲：避免把刚收到的 +IPD 下行数据丢掉 */
    sprintf(cmdBuf, "AT+CIPSEND=%d\r\n", len);
    if (ESP8266_SendCmd(cmdBuf, ">")) return 1;   /* 没等到 ">" = TCP 连接已死 */
    return esp_uart_write(data, len) ? 0 : 1;
}

/* ---------- 非阻塞接收检查：每轮扫一次，无忙等（微秒级） ----------
 * IPD 处理方案：RX 中断只负责把字节收进 esp8266_buf，不做任何解析；
 * 主循环每轮调本函数，收到 "+IPD,<len>:" 才取 payload——云平台下发"不知道什么时候来"，
 * 所以不能阻塞等，也不能写死重试；没收到就返回 NULL 让出 CPU，收到就处理、清缓冲。
 * 调用方处理完后须 ESP8266_Clear() 清缓冲。
 *
 * 2026-08-11 重构：不再用 WaitRecive 的"两次轮询字节数相同=帧收完"判定。
 * 原判定在 +IPD 帧被 UART 分片时会把半截帧当完整帧清掉，导致 CONNACK/SUBACK
 * 等下行数据永远收不到（表现为 CONNACK timeout + 缓冲为空）。
 * 现在直接扫缓冲找完整的 "+IPD,<len>:" 头，payload 字节数收齐才返回；
 * 半截/垃圾帧一律不清、继续攒，只有缓冲快满时才清。 */
#define ONENET_DBG_FRAME  0   /* 1=打印每帧内容（诊断完改回 0） */

unsigned char *ESP8266_GetIPD_NB(void)
{
    char *ptrIPD, *p;
    int  ipd_len, have;
    uint16_t n;
    static uint16_t s_last_cnt = 0;   /* 上一轮轮询到的字节数（判增长） */
    static uint16_t s_handled   = 0;  /* 已扫描过的字节数（避免重复打印/扫描） */

    n = (uint16_t)esp8266_cnt;
    if (n == 0)
    {
        s_last_cnt = 0;
        s_handled  = 0;
        return NULL;
    }

    if (n != s_last_cnt)   /* 数据还在增长：这一帧还没收完 */
    {
        s_last_cnt = n;
        return NULL;
    }
    if (n == s_handled) return NULL;   /* 这帧已扫描过，等新数据 */
    s_handled = n;

#if ONENET_DBG_FRAME
    {
        uint16_t i;
        printf("[DBG] esp frame[%u]: ", n);
        for (i = 0; i < n && i < 96; i++)
        {
            uint8_t b = esp8266_buf[i];
            printf("%c", (b >= 0x20 && b < 0x7F) ? (char)b : '.');
        }
        printf("\r\n");
    }
#endif

    /* 二进制安全扫描 "+IPD,"（不用 strstr，防止 MQTT 帧内 0x00 字节截断匹配） */
    ptrIPD = NULL;
    if (n >= 5U)
    {
        for (uint16_t i = 0U; i <= (uint16_t)(n - 5U); i++)
        {
            if ((esp8266_buf[i]     == '+') &&
                (esp8266_buf[i + 1] == 'I') &&
                (esp8266_buf[i + 2] == 'P') &&
                (esp8266_buf[i + 3] == 'D') &&
                (esp8266_buf[i + 4] == ','))
            {
                ptrIPD = (char *)&esp8266_buf[i];
                break;
            }
        }
    }
    if (ptrIPD == NULL)
    {
        /* 非 IPD 帧（SEND OK/CLOSED/WIFI 消息等）：不清，等 +IPD；仅缓冲将满时回收 */
        if (n >= (uint16_t)(sizeof(esp8266_buf) - 32U)) ESP8266_Clear();
        return NULL;
    }

    /* 解析 "+IPD,<len>:"，确认 payload 已收齐才返回（全边界检查防越界） */
    p = ptrIPD + 5;
    char *buf_end = (char *)&esp8266_buf[n];
    ipd_len = 0;
    while ((p < buf_end) && (*p >= '0') && (*p <= '9'))
    {
        ipd_len = ipd_len * 10 + (*p - '0');
        p++;
    }
    if ((p >= buf_end) || (*p != ':')) return NULL; /* 头没齐 */
    p++;                                            /* 指向 payload 起始 */
    have = (int)(buf_end - p);
    if ((ipd_len <= 0) || (have < ipd_len)) return NULL; /* payload 没齐，等下一轮 */

    return (unsigned char *)p;
}

/* ---------- 打印当前接收缓冲（调试用：连接失败时看 ESP 到底回了什么） ---------- */
void ESP8266_DumpRx(void)
{
    uint16_t n = (esp8266_cnt > 64U) ? 64U : esp8266_cnt;
    printf("ESP8266 rx[%u]: ", (unsigned)esp8266_cnt);
    for (uint16_t i = 0; i < n; i++) printf("%02X ", esp8266_buf[i]);
    printf("\r\n");
    printf("ESP8266 rx text: ");
    for (uint16_t i = 0; i < n; i++)
    {
        uint8_t b = esp8266_buf[i];
        printf("%c", (b >= 0x20 && b < 0x7F) ? (char)b : '.');
    }
    printf("\r\n");
}

/* ==================== AT 调试 ====================
 * 调试串口发 "ATX <AT指令>" → 直接发给 ESP，打印原始回复。
 * 用于测 ESP 是否存活 / 扫描 WiFi（AT+CWLAP）/ 查连接状态（AT+CWJAP?）。
 * 调试期间置 g_esp_at_busy，ONENET_Process 暂停，避免抢缓冲。
 */
volatile uint8_t g_esp_at_busy = 0;

void ESP8266_DebugCmd(const char *cmd)
{
    uint32_t tick_start;
    char cmdLine[170];
    size_t len;

    if (cmd == NULL || *cmd == '\0') return;

    /* 自动补 \r\n：手动输入 "ATX AT" 也能正常发给 ESP（否则 ESP 不执行） */
    len = strlen(cmd);
    if (len + 2 >= sizeof(cmdLine)) len = sizeof(cmdLine) - 3;
    memcpy(cmdLine, cmd, len);
    if (len < 2 || cmdLine[len - 2] != '\r' || cmdLine[len - 1] != '\n')
    {
        cmdLine[len++] = '\r';
        cmdLine[len++] = '\n';
    }
    cmdLine[len] = '\0';

    g_esp_at_busy = 1;
    ESP8266_Clear();
    printf("ATX >> %s\r\n", cmd);

    if (!esp_uart_write((const unsigned char *)cmdLine, (unsigned short)len))
    {
        printf("ATX: TX fail\r\n");
        g_esp_at_busy = 0;
        return;
    }

    /* 等回复：数据计数稳定 500ms 才算收完（CWLAP 扫描 3~10s，会持续吐数据） */
    {
        uint32_t last_cnt = 0;
        uint32_t last_change = 0;
        tick_start = g_sys_tick;
        while ((uint32_t)(g_sys_tick - tick_start) < 6000U)
        {
            if (esp8266_cnt != last_cnt)
            {
                last_cnt = esp8266_cnt;
                last_change = g_sys_tick;
            }
            if (esp8266_cnt > 0 && (uint32_t)(g_sys_tick - last_change) >= 500U)
                break;   /* 数据稳定 500ms → 判定收完 */
            esp_delay_ms(10);
        }
    }

    printf("ATX << rx[%u]: ", (unsigned)esp8266_cnt);
    for (uint16_t i = 0; i < esp8266_cnt && i < 500; i++)
    {
        uint8_t b = esp8266_buf[i];
        printf("%c", (b >= 0x20 && b < 0x7F) ? (char)b : '.');
    }
    printf("\r\n");
    ESP8266_Clear();
    g_esp_at_busy = 0;
}
