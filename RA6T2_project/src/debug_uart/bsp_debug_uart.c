#include "bsp_debug_uart.h"
#include "network/onenet.h"
#include "network/esp8266.h"
#include "wdt/bsp_wdt.h"
#include "wdt/bsp_nvram.h"
#include "rtos/app_rtos.h"

/* 发送完成标志（裸机启动阶段使用） */
volatile bool g_uart9_tx_complete = false;
volatile bool g_uart9_rx_complete = false;
extern volatile uint32_t g_sys_tick;   /* 1ms 系统滴答（发送超时用） */

/* ========== 异步非阻塞日志环形缓冲（RTOS 运行后启用，printf 微秒级返回不阻塞高优任务） ========== */
#define LOG_TX_BUF_SIZE  1024U
static uint8_t           s_log_tx_buf[LOG_TX_BUF_SIZE];
static volatile uint16_t s_log_tx_head  = 0U;
static volatile uint16_t s_log_tx_tail  = 0U;
static volatile uint16_t s_log_tx_chunk = 0U;
static volatile bool     s_log_tx_busy  = false;
static volatile uint32_t s_log_tx_drop  = 0U;

static void debug_uart9_kick_tx_locked(void)
{
    if (s_log_tx_head == s_log_tx_tail)
    {
        s_log_tx_busy  = false;
        s_log_tx_chunk = 0U;
        return;
    }

    uint16_t chunk = (s_log_tx_tail > s_log_tx_head)
                     ? (uint16_t)(s_log_tx_tail - s_log_tx_head)
                     : (uint16_t)(LOG_TX_BUF_SIZE - s_log_tx_head);
    if (chunk > 64U)
    {
        chunk = 64U;
    }

    s_log_tx_busy  = true;
    s_log_tx_chunk = chunk;
    if (R_SCI_B_UART_Write(&debug_uart9_ctrl, &s_log_tx_buf[s_log_tx_head], chunk) != FSP_SUCCESS)
    {
        s_log_tx_busy  = false;
        s_log_tx_chunk = 0U;
    }
}

static void debug_uart9_async_write(const uint8_t *data, uint32_t len)
{
    taskENTER_CRITICAL();
    for (uint32_t i = 0U; i < len; i++)
    {
        uint16_t next_tail = (uint16_t)((s_log_tx_tail + 1U) % LOG_TX_BUF_SIZE);
        if (next_tail == s_log_tx_head)
        {
            s_log_tx_drop++;
            break;
        }
        s_log_tx_buf[s_log_tx_tail] = data[i];
        s_log_tx_tail = next_tail;
    }
    if (!s_log_tx_busy)
    {
        debug_uart9_kick_tx_locked();
    }
    taskEXIT_CRITICAL();
}
static bool any_axis_busy(void)
{
    return (g_axis_x.running || g_axis_x.move_active || g_axis_x.homing ||
            g_axis_y.running || g_axis_y.move_active || g_axis_y.homing ||
            g_axis_z.running || g_axis_z.move_active || g_axis_z.homing);
}
/* 行缓冲 */
#define CMD_BUF_SIZE 64
char cmd_buf[CMD_BUF_SIZE];
static uint8_t cmd_idx = 0;
extern void uart9_process_cmd(char *str);  /* 命令处理函数声明 */
/* 命令就绪标志（主循环查询） */
volatile bool uart9_cmd_ready = false;

void Debug_UART9_Init(void)
{
    fsp_err_t err = R_SCI_B_UART_Open(&debug_uart9_ctrl, &debug_uart9_cfg);
    assert(FSP_SUCCESS == err);
}
/* 回调：处理发送完成 + 接收字节（行缓冲，收到 \n 时处理） */
void debug_uart9_callback(uart_callback_args_t *p_args)
{
    if (p_args->event == UART_EVENT_TX_COMPLETE)
    {
        if (s_log_tx_busy)
        {
            s_log_tx_head = (uint16_t)((s_log_tx_head + s_log_tx_chunk) % LOG_TX_BUF_SIZE);
            debug_uart9_kick_tx_locked();
        }
        else
        {
            g_uart9_tx_complete = true;
        }
    }
    else if (p_args->event == UART_EVENT_RX_CHAR)
    {
				char ch = (char)p_args->data;
        if (ch == '\r' || ch == '\n')
        {
            if (cmd_idx > 0)
            {
                cmd_buf[cmd_idx] = '\0';
                uart9_cmd_ready = true;
                RTOS_PostDebugCmdFromISR(cmd_buf);
            } 
						cmd_idx = 0;
        }
        else if (cmd_idx < CMD_BUF_SIZE - 1)
        {
            cmd_buf[cmd_idx++] = ch;
        }
    }
}
/* 阻塞发送一帧 */
void uart9_send_frame(uint8_t cmd, uint8_t *data, uint8_t len)
{
    uint8_t buf[260];
    uint8_t idx = 0;
    buf[idx++] = 0xA5;
    buf[idx++] = 0x5A;
    buf[idx++] = cmd;
    buf[idx++] = len;
    for (uint8_t i = 0; i < len; i++) buf[idx++] = data[i];
    uint8_t crc = 0;
    for (uint8_t i = 0; i < idx; i++) crc ^= buf[i];
    buf[idx++] = crc;
    R_SCI_B_UART_Write(&debug_uart9_ctrl, buf, idx);
    {
        uint32_t t = g_sys_tick;
        while (!g_uart9_tx_complete) {
            if ((uint32_t)(g_sys_tick - t) >= 100U) break;   /* 100ms 超时，防 TX_COMPLETE 丢失死等 */
        }
    }
    g_uart9_tx_complete = false;
}
void uart9_process_cmd(char *str)
{
    /* 去掉首部空格/制表符（串口工具可能带回车前空格） */
    while (*str == ' ' || *str == '\t') str++;

		printf("CMD: %s\r\n", str);
    motor_axis_t *axis = NULL;

    /* ---- 解析轴前缀 ---- */
    if (strncmp(str, "X ", 2) == 0) {
        axis = &g_axis_x;
        str += 2;
    } else if (strncmp(str, "Y ", 2) == 0) {
        axis = &g_axis_y;
        str += 2;
    } else if (strncmp(str, "Z ", 2) == 0) {
        axis = &g_axis_z;
        str += 2;
    }

    /* ---- ALL 批量命令 ---- */
    if (strncmp(str, "ALL ", 4) == 0) {
        str += 4;

        if (strcmp(str, "START") == 0) {
            Motor_Axis_Start(&g_axis_x);
            Motor_Axis_Start(&g_axis_y);
            Motor_Axis_Start(&g_axis_z);
            printf("All started\r\n");
            return;
        }
        if (strcmp(str, "STOP") == 0) {
            Motor_Axis_Stop(&g_axis_x);
            Motor_Axis_Stop(&g_axis_y);
            Motor_Axis_Stop(&g_axis_z);
            printf("All stopped\r\n");
            return;
        }
        if (strcmp(str, "EN") == 0) {
            Motor_Axis_Enable(&g_axis_x);
            Motor_Axis_Enable(&g_axis_y);
            Motor_Axis_Enable(&g_axis_z);
            printf("All enabled\r\n");
            return;
        }
        if (strcmp(str, "DIS") == 0) {
            Motor_Axis_Disable(&g_axis_x);
            Motor_Axis_Disable(&g_axis_y);
            Motor_Axis_Disable(&g_axis_z);
            printf("All disabled\r\n");
            return;
        }
        if (strncmp(str, "FREQ", 4) == 0) {
            uint32_t f = strtoul(str + 4, NULL, 10);
            if (f >= PULSE_MIN_FREQUENCY && f <= PULSE_MAX_FREQUENCY) {
                Motor_Axis_SetFreq(&g_axis_x, f);
                Motor_Axis_SetFreq(&g_axis_y, f);
                Motor_Axis_SetFreq(&g_axis_z, f);
                printf("All freq: %lu Hz\r\n", (unsigned long)f);
            }
            return;
        }
        printf("Unknown ALL cmd\r\n");
        return;
    }

    /* ---- 单轴命令 ---- */
    if (axis != NULL) {
        switch (str[0]) {

        case 'C':
            if (strcmp(str, "CW") == 0) {
                Motor_Axis_SetDir(axis, true);
                printf("%s direction: CW\r\n", axis->name);
                return;
            }
            if (strcmp(str, "CCW") == 0) {
                Motor_Axis_SetDir(axis, false);
                printf("%s direction: CCW\r\n", axis->name);
                return;
            }
            break;

        case 'D':
            if (strcmp(str, "DIS") == 0) {
                Motor_Axis_Disable(axis);
                printf("%s disabled\r\n", axis->name);
                return;
            }
            if (strcmp(str, "DISLIM") == 0) {
                axis->limit_enabled = false;
                printf("%s limit disabled\r\n", axis->name);
                return;
            }
            break;

        case 'E':
            if (strcmp(str, "EN") == 0) {
                Motor_Axis_Enable(axis);
                printf("%s enabled\r\n", axis->name);
                return;
            }
            if (strcmp(str, "ENLIM") == 0) {
                axis->limit_enabled = true;
                printf("%s limit enabled\r\n", axis->name);
                return;
            }
            break;

        case 'F':
            if (strncmp(str, "FREQ", 4) == 0) {
                uint32_t f = strtoul(str + 4, NULL, 10);
                if (f >= PULSE_MIN_FREQUENCY && f <= PULSE_MAX_FREQUENCY) {
                    Motor_Axis_SetFreq(axis, f);
                    printf("%s freq: %lu Hz\r\n", axis->name, (unsigned long)f);
                }
                return;
            }
            break;
			   case 'M':
            if (strncmp(str, "MOVE ", 5) == 0) {
                int32_t steps = (int32_t)strtol(str + 5, NULL, 10);
                Motor_Axis_MoveRel(axis, steps, axis->freq_hz);
                printf("%s move %ld steps @ %lu Hz\r\n",
                       axis->name, (long)steps, (unsigned long)axis->freq_hz);
                return;
            }
            break;
        case 'P':
            if (strcmp(str, "POS") == 0) {
                int64_t cur_pos = Motor_Axis_GetPos(axis);
                printf("%s pos: %lld steps, %.2f mm\r\n",
                       axis->name,
                       (long long)cur_pos,
                       (float)cur_pos * axis->screw_lead / (float)axis->spr);
                return;
            }
            break;

        case 'R':
            if (strcmp(str, "RESET") == 0) {
                Motor_Axis_ResetPos(axis);
                printf("%s position reset\r\n", axis->name);
                return;
            }
            break;

        case 'S':
            if (strcmp(str, "START") == 0) {
                Motor_Axis_Start(axis);
                printf("%s started\r\n", axis->name);
							
                return;
            }
            if (strcmp(str, "STOP") == 0) {
                Motor_Axis_Stop(axis);
                printf("%s stopped\r\n", axis->name);
                return;
            }
            if (strcmp(str, "STAT") == 0) {
                const char *dir_str;
                const char *run_str;
                const char *lim_str;

                if (axis->direction) {
                    dir_str = "CW";
                } else {
                    dir_str = "CCW";
                }
                if (axis->running) {
                    run_str = "on";
                } else {
                    run_str = "off";
                }
                if (axis->limit_enabled) {
                    lim_str = "on";
                } else {
                    lim_str = "off";
                }

                printf("%s: freq=%lu Hz, dir=%s, en=%s, limit=%s, spr=%lu, lead=%.1f mm, total=%.1f mm\r\n",
                       axis->name,
                       (unsigned long)axis->freq_hz,
                       dir_str,
                       run_str,
                       lim_str,
                       (unsigned long)axis->spr,
                       (double)axis->screw_lead,
                       (double)axis->screw_total_length);
                return;
            }
            break;

        case 'T':
            if (strcmp(str, "TOGGLE") == 0) {
                Motor_Axis_ToggleDir(axis);
                printf("%s direction toggled\r\n", axis->name);
                return;
            }
            break;
        }

        printf("Bad %s cmd\r\n", axis->name);
        return;
    }
		/* ---- 舵机夹爪（所有轴运行时互斥） ---- */
			if (strcmp(str, "GRIP") == 0) {
					if (any_axis_busy()) {
							printf("Axis busy, GRIP blocked\r\n");
							return;
					}
					Servo_Grip();
					printf("Gripped\r\n");
					return;
			}
			if (strcmp(str, "RELEASE") == 0) {
					if (any_axis_busy()) {
							printf("Axis busy, RELEASE blocked\r\n");
							return;
					}
					Servo_Release();
					printf("Released\r\n");
					return;
			}
			 /* ---- bms调试 ---- */
			if (strcmp(str, "BMS") == 0) {
				printf("Requesting BMS data...\r\n");
				uart3_request_data();
				return;
			}
			/* ---- 手动重连云平台（投递到 Task_Cloud 执行） ---- */
			if (strcmp(str, "CONN") == 0) {
				printf("Manual reconnect...\r\n");
				if (!RTOS_SendCloudEvent(CLOUD_EVT_START_CONNECT)) {
					ONENET_StartConnect();
				}
				return;
			}
			/* ---- ESP AT 调试：ATX AT+CWLAP 扫 WiFi / ATX AT+CWJAP? 查连接 ---- */
			if (strncmp(str, "ATX", 3) == 0) {
				const char *at = str + 3;
				while (*at == ' ') at++;
				if (*at == '\0') at = "AT\r\n";
				ESP8266_DebugCmd(at);
				return;
			}
			    /* ---- 电池电量扫描 ---- */
    if (strcmp(str, "BCHK") == 0)
    {
        printf("Triggering battery check...\r\n");
        BATMON_Trigger();        /* 发 BMS 请求，稍后自动打印结果 */
        return;
    }
		/* ---- 模拟BMS数据测试 ---- */
		if (strcmp(str, "BMSTEST") == 0)
		{
    /* 填充模拟数据 */
				g_bms_data.voltages[0] = 4000;   // 4.00V
				g_bms_data.voltages[1] = 3800;   // 3.80V
				g_bms_data.voltages[2] = 3600;   // 3.60V（低电）
				g_bms_data.voltages[3] = 4100;   // 4.10V
				g_bms_data.voltages[4] = 4200;   // 4.20V
				g_bms_data.temperature = 255;    // 25.5°C（0.1°C单位）
				g_bms_data.charge_status = 0;    // Idle
				g_bms_data.fault = 0;            // Normal
				g_bms_data.valid = true;
				g_bms_data.fresh = true;

    printf("[BAT] Mock data set, reporting to cloud...\r\n");
    if (!RTOS_SendCloudEvent(CLOUD_EVT_REPORT_NOW)) {
        ONENET_Report();   // 立即上报一次
    }
    return;
		}
			/* ---- 自动化（投递到高优先级 Task_Motion 执行） ---- */
					if (strcmp(str, "RUN") == 0) {
							if (!RTOS_SendMotionCmd(MOTION_CMD_AUTO_START)) {
								Auto_Start();
							}
							return;
					}
					if (strcmp(str, "STOP") == 0) {
							if (!RTOS_SendMotionCmd(MOTION_CMD_AUTO_STOP)) {
								Auto_Stop();
							}
							return;
					}
					if (strcmp(str, "BEST") == 0) {
							uint16_t  cell = Auto_FindBestCell();
							if (cell == 0) {
									printf("No available cell\r\n");
							} else {
									printf("Best cell: %u\r\n", cell);
							}
							return;
					}
				/* ---- 模拟小程序下发换电指令（验证主板能否收到） ---- */
				if (strcmp(str, "SWAPTEST") == 0) {
						printf("SWAPTEST: simulating mini-program swap cmd\r\n");
						ONENET_TestSwapCmd();
						return;
				}
				if (strcmp(str, "CHARGE") == 0) {
					if (!RTOS_SendMotionCmd(MOTION_CMD_CHARGE_START)) {
						AutoCharge_Start();
					}
					return;
				}
				if (strcmp(str, "RTOS") == 0 || strcmp(str, "STATS") == 0) {
					RTOS_PrintStats();
					printf("  Log TX drop: %lu\r\n", (unsigned long)s_log_tx_drop);
					return;
				}
				if (strcmp(str, "NVRAM") == 0) {
					NVRAM_PrintInfo();
					return;
				}
/* ---- 帮助 ---- */
			if (strcmp(str, "HELP") == 0) {
				printf("=== Command List ===\r\n");
				printf("[Single Axis] X/Y/Z ...\r\n");
				printf("   START / STOP      — pulse on/off\r\n");
				printf("   CW / CCW / TOGGLE — direction\r\n");
				printf("   EN / DIS          — enable/disable\r\n");
				printf("   ENLIM / DISLIM    — limit protection on/off\r\n");
				printf("   FREQ<Hz>          — set speed (e.g. FREQ8000)\r\n");
				printf("   MOVE <steps>      — relative move ( +/- steps)\r\n");
				printf("   POS / RESET / STAT — position / homing / status\r\n");
				printf("[All Axes] ALL ...\r\n");
				printf("  	ALL START / STOP / EN / DIS / FREQ<Hz>\r\n");
				printf("[Servo]  GRIP / RELEASE  (blocked if any axis busy)\r\n");
				printf("[System] BCHK / RTOS / STATS / HELP\r\n");
				printf("[Charge]  CHARGE  — move low battery to charge station\r\n");
				return;
		}

    printf("Unknown: %s\r\n", str);
}

#if defined __GNUC__ && !defined __clang__
int _write(int fd, char *pBuffer, int size); //防止编译警告
int _read(int fd, char *pBuffer, int size);
/* 重定向 printf 输出 */
int _write(int fd, char *pBuffer, int size)
{
	(void) fd;
	if (RTOS_IsRunning()) {
		if (RTOS_PrintfLock()) {
			debug_uart9_async_write((const uint8_t *)pBuffer, (uint32_t)size);
			RTOS_PrintfUnlock();
		}
		return size;
	}
	R_SCI_B_UART_Write (&debug_uart9_ctrl, (uint8_t*) pBuffer, (uint32_t) size);
	{
		uint32_t t = g_sys_tick;
		while (g_uart9_tx_complete == false) {
			if ((uint32_t)(g_sys_tick - t) >= 100U) {
				return size;   /* 100ms 超时：USB转串口慢/断连时丢弃，防卡死 */
			}
			WDT_Feed();   /* 调度器启动前喂狗 */
		}
	}
	g_uart9_tx_complete = false;
	return size;
}
/* 重定向 scanf 函数 */
int _read(int fd, char *pBuffer, int size)
{
(void) fd;
	R_SCI_B_UART_Read (&debug_uart9_ctrl, (uint8_t*) pBuffer, (uint32_t) size);
	while (g_uart9_rx_complete == false)
	;
	g_uart9_rx_complete = false;
	/* 回显 */
	R_SCI_B_UART_Write (&debug_uart9_ctrl, (uint8_t*) pBuffer, (uint32_t) size);
	return size;
}
#else
int fputc(int ch, FILE *f)
{
	(void)f;
	uint8_t c = (uint8_t)ch;
	if (RTOS_IsRunning()) {
		if (RTOS_PrintfLock()) {
			debug_uart9_async_write(&c, 1U);
			RTOS_PrintfUnlock();
		}
		return ch;
	}
	R_SCI_B_UART_Write(&debug_uart9_ctrl, &c, 1U);
	{
		uint32_t t = g_sys_tick;
		while (g_uart9_tx_complete == false) {
			if ((uint32_t)(g_sys_tick - t) >= 100U) break;   /* 100ms 超时：防 TX_COMPLETE 丢失死等 */
		}
	}
	g_uart9_tx_complete = false;
	return ch;
}
#endif
