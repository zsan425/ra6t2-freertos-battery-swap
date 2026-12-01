/* ==================================================================
 *  OneNET 应用层（参照 STM32 教程 onenet.c 写法，换成你的产品参数）
 *  - 连接：MQTT_PacketConnect(产品ID, Token, 设备名, ...)
 *  - 上报：20 秒一次 $sys/{pid}/{dev}/thing/property/post
 *  - 换电：订阅 $sys/{pid}/{dev}/thing/service/swap/invoke，
 *          收到后触发 Auto_Start() 并回复 invoke_reply
 * ================================================================== */
#include "onenet.h"
#include "onenet_config.h"
#include "esp8266.h"
#include "MqttKit.h"
#include "Common.h"
#include "common/common.h"
#include "bms_uart/bsp_bms_uart.h"
#include "bsp_automation/bsp_automation.h"
#include "rtos/app_rtos.h"
#include "common/soc_lookup.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

extern volatile uint32_t g_sys_tick;   /* 1ms 系统滴答 */

/* ---------- 状态 ---------- */
static uint32_t s_last_report_ms = 0;
static uint32_t s_last_tx_ms = 0;
static uint32_t s_seq = 0;
static volatile uint8_t s_swap_requested = 0;
static uint8_t s_connected = 0;   /* 1=MQTT 已连接 */
static uint8_t s_ever_connected = 0; /* 开机以来是否成功连过一次：区分第一次持续重连 / 掉线后手动重连 */
static uint8_t s_swap_status = SWAP_STATUS_IDLE;

/* ---------- 连接状态 ---------- */
static const char *s_swap_msg = "空闲";   /* 空闲 */

/* ---------- 主题 ---------- */
static char s_topic_post[96];
static char s_topic_invoke[96];
static char s_topic_reply[96];
static char s_topic_post_reply[96];   /* 上报结果回复主题（诊断：看平台是否接受上报） */

static void onenet_rev_pro(unsigned char *cmd);

void ONENET_SetSwapStatus(uint8_t status, const char *msg)
{
    s_swap_status = status;
    s_swap_msg = msg;
}

void ONENET_Init(void)
{
    snprintf(s_topic_post, sizeof(s_topic_post),
             "$sys/%s/%s/thing/property/post",
             ONENET_PRODUCT_ID, ONENET_DEVICE_NAME);
    snprintf(s_topic_invoke, sizeof(s_topic_invoke),
             "$sys/%s/%s/thing/service/%s/invoke",
             ONENET_PRODUCT_ID, ONENET_DEVICE_NAME, SWAP_SERVICE_IDENT);
    snprintf(s_topic_reply, sizeof(s_topic_reply),
             "$sys/%s/%s/thing/service/%s/invoke_reply",
             ONENET_PRODUCT_ID, ONENET_DEVICE_NAME, SWAP_SERVICE_IDENT);
    snprintf(s_topic_post_reply, sizeof(s_topic_post_reply),
             "$sys/%s/%s/thing/property/post/reply",
             ONENET_PRODUCT_ID, ONENET_DEVICE_NAME);
}

/* ==================== 非阻塞连接状态机 ====================
 * 1) 每次 ONENET_Process 只推进一小步，所有等待按系统滴答超时，
 *    不长时间阻塞主循环（原阻塞连接会让主循环卡死 ~20s）。
 * 2) 上电后第一次连接：一直重试直到连上服务器（失败信息同一状态只打一次）。
 * 3) 连上后再掉线：保持离线（CONN_OFFLINE），跟随上报节奏持续打离线状态；
 *    不自动重连，由手动 ONENET_StartConnect()（串口发 CONN）重连，
 *    且每次手动重连都要打印错误原因/ESP 回显。
 */
typedef enum {
    CONN_IDLE = 0,        /* 空闲/未开始 */
    CONN_OFFLINE,         /* 已掉线/连接失败：保持离线，等手动重连（串口 CONN） */
    CONN_PREPARE,         /* 上电后等 ESP8266 启动（800ms）再发第一条 AT */
    CONN_AT,              /* AT 测试 */
    CONN_CWMODE,          /* 设为 Station */
    CONN_CWAUTOCONN,      /* 关自动连接 */
    CONN_CWDHCP,          /* 打开 DHCP（教程原版：解决连上 WiFi 但拿不到 IP） */
    CONN_CWJAP_CHK,       /* 查是否已连 WiFi */
    CONN_CWJAP,           /* 连 WiFi */
    CONN_CIPSTART,        /* 建 TCP */
    CONN_MQTT_CONNECT,    /* 发 MQTT CONNECT */
    CONN_WAIT_CONNACK,    /* 等 CONNACK */
    CONN_MQTT_SUBSCRIBE,  /* 发 SUBSCRIBE */
    CONN_WAIT_SUBACK,     /* 等 SUBACK */
    CONN_READY            /* 已连接 */
} onenet_conn_state_t;

static onenet_conn_state_t s_conn = CONN_IDLE;
static bool     s_conn_sent = false;
static uint32_t s_conn_deadline = 0;
static onenet_conn_state_t s_conn_logged = CONN_IDLE;  /* 已打印过的新状态，避免重复刷 */
static onenet_conn_state_t s_last_fail = CONN_IDLE;    /* 上一次失败的状态：同状态只打一次失败 */
static uint32_t s_offline_tick = 0;                    /* 掉线时刻：离线后自动重连 */
static uint32_t s_reconnect_delay = 5000U;             /* 重连退避：连续失败拉长等待（5s→10s→20s→30s封顶） */
static uint8_t  s_reconnect_fail_cnt = 0;              /* 连续重连失败次数（≥3 触发 ESP 硬件复位） */

static void onenet_conn_offline(void)
{
    s_connected = 0;
    s_conn = CONN_OFFLINE;
    s_offline_tick = g_sys_tick;
    printf("[ONENET] OFFLINE: 已掉线/连接失败，%lus 后自动重连（非阻塞）\r\n",
           (unsigned long)(s_reconnect_delay / 1000U));
}

static const char *conn_state_name(onenet_conn_state_t s)
{
    switch (s)
    {
    case CONN_PREPARE:        return "PREPARE";
    case CONN_AT:             return "AT";
    case CONN_CWMODE:         return "CWMODE";
    case CONN_CWAUTOCONN:     return "CWAUTOCONN";
    case CONN_CWDHCP:         return "CWDHCP";
    case CONN_CWJAP_CHK:      return "CWJAP?";
    case CONN_CWJAP:          return "CWJAP";
    case CONN_CIPSTART:       return "CIPSTART";
    case CONN_MQTT_CONNECT:   return "MQTT_CONNECT";
    case CONN_WAIT_CONNACK:   return "CONNACK";
    case CONN_MQTT_SUBSCRIBE: return "SUBSCRIBE";
    case CONN_WAIT_SUBACK:    return "SUBACK";
    case CONN_OFFLINE:        return "OFFLINE";
    case CONN_READY:          return "READY";
    default:                  return "?";
    }
}

static void onenet_conn_fail(void)
{
    if (s_ever_connected == 0)
    {
        /* 第一次连接：一直重试直到成功；同一状态失败信息只打一次，避免刷屏 */
        if (s_conn != s_last_fail)
        {
            printf("[ONENET] connect step fail (%s)\r\n", conn_state_name(s_conn));
            printf("[ONENET] 卡在 %s 步（已到达），继续自动重试\r\n", conn_state_name(s_conn));
            ESP8266_DumpRx();   /* 打印 ESP 原始回复，便于定位哪一步断了 */
            s_last_fail = s_conn;
        }
        if (s_conn == CONN_CIPSTART)
        {
            /* CIPSTART 失败：清掉可能残留的 socket 后直接重试 CIPSTART，
             * 不重跑整套 AT 序列（更快，且避免残留连接挡住下一轮）。 */
            ESP8266_SendCmdNB("AT+CIPCLOSE\r\n");
            s_conn = CONN_CIPSTART;
            s_conn_deadline = g_sys_tick + 800U;   /* 给 CIPCLOSE 一点处理时间 */
        }
        else
        {
            s_conn = CONN_PREPARE;
            s_conn_deadline = g_sys_tick + 1500U;   /* 等 ESP 上电/复位后再重试 */
        }
        s_conn_sent = false;
    }
    else
    {
        /* 掉线后自动重连：每次打错误原因/回显；失败后回 OFFLINE，退避拉长避免空转 */
        printf("[ONENET] reconnect step fail (%s)\r\n", conn_state_name(s_conn));
        printf("[ONENET] 卡在 %s 步（已到达），本次重连失败\r\n", conn_state_name(s_conn));
        ESP8266_DumpRx();
        s_reconnect_fail_cnt++;                        /* 连续失败次数+1（≥3 触发硬件复位） */
        s_reconnect_delay *= 2U;                       /* 退避：5s→10s→20s→30s封顶 */
        if (s_reconnect_delay > 30000U) s_reconnect_delay = 30000U;
        onenet_conn_offline();
    }
}

static void onenet_conn_begin(void)
{
    printf("[ONENET] connecting (non-blocking)...\r\n");
    ESP8266_Clear();
    s_connected = 0;
    s_last_fail = CONN_IDLE;     /* 新的一轮连接，允许再次打印失败原因 */
    s_conn_logged = CONN_IDLE;   /* 重新开始打"走到哪一步" */
    s_conn = CONN_PREPARE;
    s_conn_deadline = g_sys_tick + 1500U;   /* 等 ESP8266 上电就绪再发 AT */
    s_conn_sent = false;
}

static void conn_send(const char *cmd, uint32_t timeout_ms)
{
    ESP8266_Clear();   /* 发命令前清缓冲，避免上一帧残留干扰 */
    /* "发完"不等于"ESP 收到"：真正成功要等 ESP 回 OK（CheckResponse），
     * 所以这里只发、不打"send OK"；只有写串口本身失败（超时/未打开）才打 FAIL。 */
    if (!ESP8266_SendCmdNB(cmd))
    {
        printf("[ONENET] TX fail\r\n");
    }
    s_conn_deadline = g_sys_tick + timeout_ms;
}

/* 每轮 ONENET_Process 调用一次，只做一小步，不阻塞主循环 */
static void onenet_conn_tick(void)
{
    uint32_t now = g_sys_tick;

    switch (s_conn)
    {
    case CONN_IDLE:
    case CONN_READY:
        break;

    case CONN_OFFLINE:
        /* 自动重连（非阻塞状态机）：离线 s_reconnect_delay 后自动 StartConnect，
         * 解决"换电流程太长→保活失败→掉线→只能收到一次下发"的问题。
         * 换电/电机动作期间不重连：ESP 正被电机干扰（挂死），重连也是空转，
         * 等流程结束（g_auto_run=0）再重连，避免"一直重连失败"。 */
        if ((int32_t)(now - s_offline_tick) >= (int32_t)s_reconnect_delay)
        {
            s_offline_tick = now;
            if (!g_auto_run)
            {
                if (s_reconnect_fail_cnt >= 3)
                {
                    /* 连续失败 3 次：ESP 疑似挂死（被电机干扰），硬件复位 EN，
                     * 从 5s 重新等，给 ESP 启动时间后再连。 */
                    printf("[ONENET] ESP 疑似挂死，硬件复位...\r\n");
                    ESP8266_HwReset();
                    s_reconnect_fail_cnt = 0;
                    s_reconnect_delay = 5000U;
                }
                else
                {
                    ONENET_StartConnect();
                }
            }
        }
        break;

    case CONN_PREPARE:
        if ((int32_t)(now - s_conn_deadline) >= 0) { s_conn = CONN_AT; s_conn_sent = false; }
        break;

    case CONN_AT:
        if (!s_conn_sent) { conn_send("AT\r\n", 2000U); s_conn_sent = true; }
        else if (ESP8266_CheckResponse("OK")) { s_conn = CONN_CWMODE; s_conn_sent = false; }
        else if ((int32_t)(now - s_conn_deadline) >= 0) onenet_conn_fail();
        break;

    case CONN_CWMODE:
        if (!s_conn_sent) { conn_send("AT+CWMODE=1\r\n", 2000U); s_conn_sent = true; }
        else if (ESP8266_CheckResponse("OK")) { s_conn = CONN_CWAUTOCONN; s_conn_sent = false; }
        else if ((int32_t)(now - s_conn_deadline) >= 0) onenet_conn_fail();
        break;

    case CONN_CWAUTOCONN:
        if (!s_conn_sent) { conn_send("AT+CWAUTOCONN=0\r\n", 2000U); s_conn_sent = true; }
        else if (ESP8266_CheckResponse("OK")) { s_conn = CONN_CWDHCP; s_conn_sent = false; }
        else if ((int32_t)(now - s_conn_deadline) >= 0) { s_conn = CONN_CWDHCP; s_conn_sent = false; }
        break;

    case CONN_CWDHCP:
        /* 打开 DHCP：解决 ESP 连上 WiFi（WIFI CONNECTED）但拿不到 IP（无 GOT IP）的问题 */
        if (!s_conn_sent) { conn_send("AT+CWDHCP=1,1\r\n", 2000U); s_conn_sent = true; }
        else if (ESP8266_CheckResponse("OK")) { s_conn = CONN_CWJAP_CHK; s_conn_sent = false; }
        else if ((int32_t)(now - s_conn_deadline) >= 0) { s_conn = CONN_CWJAP_CHK; s_conn_sent = false; }
        break;

    case CONN_CWJAP_CHK:
        if (!s_conn_sent) { conn_send("AT+CWJAP?\r\n", 2000U); s_conn_sent = true; }
        else if (ESP8266_CheckResponse(WIFI_SSID)) { s_conn = CONN_CIPSTART; s_conn_sent = false; }
        else if ((int32_t)(now - s_conn_deadline) >= 0) { s_conn = CONN_CWJAP; s_conn_sent = false; }
        break;

    case CONN_CWJAP:
        if (!s_conn_sent) {
            char cmd[160];
            snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"\r\n", WIFI_SSID, WIFI_PASS);
            conn_send(cmd, 15000U);   /* 连 WiFi+DHCP 慢，给足 15s */
            s_conn_sent = true;
        }
        else if (ESP8266_CheckResponse("GOT IP")) { s_conn = CONN_CIPSTART; s_conn_sent = false; }
        else if ((int32_t)(now - s_conn_deadline) >= 0) onenet_conn_fail();
        break;

    case CONN_CIPSTART:
        if (!s_conn_sent) {
            char cmd[160];
            snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",%d\r\n",
                     ONENET_MQTT_HOST, ONENET_MQTT_PORT);
            conn_send(cmd, 12000U);   /* 域名解析+建连，给 12s */
            s_conn_sent = true;
        } else if (ESP8266_CheckResponse("CONNECT")) { s_conn = CONN_MQTT_CONNECT; s_conn_sent = false; }
        else if ((int32_t)(now - s_conn_deadline) >= 0) onenet_conn_fail();
        break;

    case CONN_MQTT_CONNECT:
        if (!s_conn_sent) {
            MQTT_PACKET_STRUCTURE mqttPacket = {NULL, 0, 0, 0};
            if (MQTT_PacketConnect(ONENET_PRODUCT_ID, ONENET_TOKEN, ONENET_DEVICE_NAME,
                                   MQTT_KEEPALIVE_S, 1, MQTT_QOS_LEVEL0,
                                   NULL, NULL, 0, &mqttPacket) != 0) {
                printf("[ONENET] packet build fail\r\n");
                onenet_conn_fail();
                break;
            }
            if (ESP8266_SendData(mqttPacket._data, (unsigned short)mqttPacket._len) != 0) {
                MQTT_DeleteBuffer(&mqttPacket);
                printf("[ONENET] CONNECT send fail\r\n");
                onenet_conn_fail();
                break;
            }
            MQTT_DeleteBuffer(&mqttPacket);
            s_conn_deadline = g_sys_tick + 4000U;   /* 等 CONNACK 最多 4s */
            s_conn_sent = true;
        } else {
            unsigned char *p = ESP8266_GetIPD_NB();
            if (p != NULL) {
                if (MQTT_UnPacketRecv(p) == MQTT_PKT_CONNACK) {
                    uint8 code = MQTT_UnPacketConnectAck(p);
                    if (code == 0) {
                        ESP8266_Clear();
                        s_conn = CONN_MQTT_SUBSCRIBE;
                        s_conn_sent = false;
                    } else {
                        /* 细分 CONNACK 错误码（参照教程） */
                        switch (code) {
                        case 1: printf("[ONENET] CONNACK err: 协议错误\r\n"); break;
                        case 2: printf("[ONENET] CONNACK err: 非法的clientid\r\n"); break;
                        case 3: printf("[ONENET] CONNACK err: 服务器失败\r\n"); break;
                        case 4: printf("[ONENET] CONNACK err: 用户名或密码错误\r\n"); break;
                        case 5: printf("[ONENET] CONNACK err: 非法链接(token非法)\r\n"); break;
                        default: printf("[ONENET] CONNACK err: 未知错误(%u)\r\n", (unsigned)code); break;
                        }
                        ESP8266_Clear();
                        onenet_conn_fail();
                    }
                } else {
                    printf("[ONENET] CONNACK err: 不是CONNACK包\r\n");
                    ESP8266_Clear();
                    onenet_conn_fail();
                }
            } else if ((int32_t)(now - s_conn_deadline) >= 0) {
                if (s_conn != s_last_fail) printf("[ONENET] CONNACK timeout\r\n");
                onenet_conn_fail();
            }
        }
        break;

    case CONN_MQTT_SUBSCRIBE:
        if (!s_conn_sent) {
            MQTT_PACKET_STRUCTURE mqttPacket = {NULL, 0, 0, 0};
            const char *topics[2];
            topics[0] = s_topic_invoke;
            topics[1] = s_topic_post_reply;   /* 订阅上报结果回复，看平台是否接受 */
            if (MQTT_PacketSubscribe(MQTT_SUBSCRIBE_ID, MQTT_QOS_LEVEL0,
                                     topics, 2, &mqttPacket) != 0) {
                printf("[ONENET] subscribe packet build fail\r\n");
                onenet_conn_fail();
                break;
            }
            if (ESP8266_SendData(mqttPacket._data, (unsigned short)mqttPacket._len) != 0) {
                MQTT_DeleteBuffer(&mqttPacket);
                printf("[ONENET] SUBSCRIBE send fail\r\n");
                onenet_conn_fail();
                break;
            }
            MQTT_DeleteBuffer(&mqttPacket);
            s_conn_deadline = g_sys_tick + 3000U;   /* 等 SUBACK 最多 3s */
            s_conn_sent = true;
        } else {
            unsigned char *p = ESP8266_GetIPD_NB();
            if (p != NULL) {
                if (MQTT_UnPacketRecv(p) == MQTT_PKT_SUBACK) {
                    /* 1主题:剩余长度3, rc在p[4]; 2主题:剩余长度4, rc在p[4]/p[5]; 0x80=被拒 */
                    if ((p[1] == 3 && p[4] == 0x80) ||
                        (p[1] == 4 && (p[4] == 0x80 || p[5] == 0x80))) {   /* 订阅被拒 */
                        printf("[ONENET] subscribe rejected by platform\r\n");
                        ESP8266_Clear();
                        onenet_conn_fail();
                        break;
                    }
                    ESP8266_Clear();
                    s_conn = CONN_READY;
                    s_connected = 1;
                    s_ever_connected = 1;   /* 成功连过：以后再掉线就走"手动重连"分支 */
                    s_last_tx_ms = g_sys_tick;
                    s_last_report_ms = g_sys_tick;   /* 延迟首次上报：避免连上瞬间立刻发一包，可能卡看门狗 */
                    s_reconnect_delay = 5000U;       /* 重连成功，退避复位回 5s */
                    s_reconnect_fail_cnt = 0;        /* 重连成功，失败计数清零 */
                    printf("[ONENET] connected & subscribed\r\n");
                } else {
                    ESP8266_Clear();
                    onenet_conn_fail();
                }
            } else if ((int32_t)(now - s_conn_deadline) >= 0) {
                if (s_conn != s_last_fail) printf("[ONENET] SUBACK timeout, subscribe failed\r\n");
                onenet_conn_fail();
            }
        }
        break;

    default:
        break;
    }

    /* 状态切换打印：每个新状态只打一次；连接失败重试时能直接看到当前走到哪一步 */
    if (s_conn != s_conn_logged)
    {
        s_conn_logged = s_conn;
        if (s_conn != CONN_IDLE && s_conn != CONN_READY)
        {
            printf("[ONENET] step: %s\r\n", conn_state_name(s_conn));
        }
    }
}

/* ---------- 启动/手动重连：非阻塞，立即进入状态机 ---------- */
void ONENET_StartConnect(void)
{
    if (s_connected) return;
    if (s_conn >= CONN_AT && s_conn <= CONN_WAIT_SUBACK) return;  /* 正在连接中 */
    onenet_conn_begin();
}

/* 换电完成：ESP 可能被电机干扰挂死，直接硬件复位 + 等 ESP 重启后自动重连，
 * 重连成功后按上报周期上报换电后的新电池数据。 */
void ONENET_PostSwapRestart(void)
{
    printf("[ONENET] swap done: ESP restart + reconnect\r\n");
    ESP8266_HwReset();               /* 硬件复位 ESP（EN 拉低 100ms 再释放） */
    s_connected = 0;
    s_conn = CONN_OFFLINE;
    s_offline_tick = g_sys_tick;     /* 从当前时刻计时 */
    s_reconnect_delay = 8000U;       /* 等 ESP 重启完（~8s）再自动重连 */
    s_reconnect_fail_cnt = 0;
}

void ONENET_Process(void)
{
    uint32_t now = g_sys_tick;

    if (g_esp_at_busy) return;   /* ATX 调试中，暂停云逻辑避免抢缓冲 */

    /* 1) 非阻塞推进连接/重连状态机（每轮只做一小步，不卡主循环） */
    onenet_conn_tick();

    if (!s_connected)
    {
        /* 掉线后的持续状态上报：跟随上报节奏（REPORT_INTERVAL_MS）打离线状态，
         * 让上位机知道板子还活着但没连上；离线 5s 后状态机自动重连。 */
        if (s_conn == CONN_OFFLINE &&
            (uint32_t)(now - s_last_report_ms) >= REPORT_INTERVAL_MS)
        {
            s_last_report_ms = now;
            printf("[ONENET] 仍离线：5s 后自动重连...\r\n");
        }
        return;   /* 未连上：不做下行/心跳/上报 */
    }

    /* 2) 接收平台下行（换电指令等，非阻塞轮询，每轮微秒级不阻塞主循环） */
    {
        unsigned char *dataPtr;
        dataPtr = ESP8266_GetIPD_NB();
        if (dataPtr != NULL) {
            onenet_rev_pro(dataPtr);
            ESP8266_Clear();   /* 已消费完，清空缓冲防止旧帧残留误判 */
        }
    }

    /* 3) 心跳：空闲超过 30 秒 PING 一次 */
    {
        MQTT_PACKET_STRUCTURE mqttPacket = {NULL, 0, 0, 0};
        if ((uint32_t)(now - s_last_tx_ms) >= (MQTT_KEEPALIVE_S * 500U)) {
            if (MQTT_PacketPing(&mqttPacket) == 0) {
                int tx_ok = (ESP8266_SendData(mqttPacket._data, (unsigned short)mqttPacket._len) == 0);
                MQTT_DeleteBuffer(&mqttPacket);
                s_last_tx_ms = now;
                if (!tx_ok) {   /* 发送失败 = TCP 已死，触发重连 */
                    printf("[ONENET] ping send fail, reconnect\r\n");
                    onenet_conn_offline();
                    return;
                }
            }
        }
    }

    /* 4) 20 秒周期上报 */
    if ((uint32_t)(now - s_last_report_ms) >= REPORT_INTERVAL_MS) {
        s_last_report_ms = now;
        ONENET_Report();
    }

    /* 5) 换电指令触发状态机 */
    if (s_swap_requested) {
        s_swap_requested = 0;
        if (!g_auto_run && !g_charge_run) {
            printf("[ONENET] ★ 收到换电指令，启动自动换电\r\n");
            ONENET_SetSwapStatus(SWAP_STATUS_RUNNING, MSG_START);
            if (!RTOS_SendMotionCmd(MOTION_CMD_AUTO_START)) {
                Auto_Start();
            }
        } else {
            printf("[ONENET] ★ 收到换电指令，但流程运行中，忽略\r\n");
        }
    }
}

void ONENET_Report(void)
{
    MQTT_PACKET_STRUCTURE mqttPacket = {NULL, 0, 0, 0};
    char json[512];
    char id[16];
    uint8_t soc[5];
    int32_t temp_c;
    int i;

    if (!s_connected) return;
    printf("[REPORT] begin\r\n");   /* 诊断：确认上报被调用 */

    bms_data_t bms_snap;
#if SIMULATE_BMS_DATA
    /* 模拟模式：不接 RA2E1/BMS 也能上报假电池数据（调试/演示用） */
    {
        static const uint16_t mock_mv[5] = {4120, 4150, 4100, 4130, 4110};
        for (i = 0; i < 5; i++) bms_snap.voltages[i] = mock_mv[i];
        bms_snap.temperature   = 280;   /* 28.0℃（0.1℃ 定点） */
        bms_snap.charge_status = 0;
        bms_snap.fault         = 0;
        bms_snap.valid         = true;
    }
#else
    if (!BMS_GetDataSnapshot(&bms_snap)) return;   /* 真实模式：锁内快照，无 BMS 数据不上报 */
#endif

    snprintf(id, sizeof(id), "%013llu", (unsigned long long)(++s_seq) % 10000000000000ULL);
    for (i = 0; i < 5; i++) soc[i] = VoltToSOC(bms_snap.voltages[i]);
    temp_c = (bms_snap.temperature + 5) / 10;

    snprintf(json, sizeof(json),
             "{\"id\":\"%s\",\"version\":\"1.0\",\"params\":{"
             "\"cell_voltages\":{\"value\":[%0.2f,%0.2f,%0.2f,%0.2f,%0.2f]},"
             "\"cell_socs\":{\"value\":[%u,%u,%u,%u,%u]},"
             "\"temperature\":{\"value\":%ld},"
             "\"swap_status\":{\"value\":%u},"
             "\"swap_msg\":{\"value\":\"%s\"}}}",
             id,
             (double)bms_snap.voltages[0] / 1000.0,
             (double)bms_snap.voltages[1] / 1000.0,
             (double)bms_snap.voltages[2] / 1000.0,
             (double)bms_snap.voltages[3] / 1000.0,
             (double)bms_snap.voltages[4] / 1000.0,
             soc[0], soc[1], soc[2], soc[3], soc[4],
             (long)temp_c,
             (unsigned)s_swap_status,
             s_swap_msg);

    if (MQTT_PacketPublish(MQTT_PUBLISH_ID, s_topic_post, json,
                           (uint32)strlen(json), MQTT_QOS_LEVEL0, 0, 1,
                           &mqttPacket) == 0) {
        int tx_ok = (ESP8266_SendData(mqttPacket._data, (unsigned short)mqttPacket._len) == 0);
        MQTT_DeleteBuffer(&mqttPacket);
        if (tx_ok) {
            s_last_tx_ms = g_sys_tick;
            printf("[ONENET] report ok\r\n");
        } else {   /* 发送失败 = TCP 已死，触发重连 */
            printf("[ONENET] report send fail, reconnect\r\n");
            onenet_conn_offline();
        }
    }
}

/* ---------- 平台下行处理（参照教程 OneNet_RevPro，只用 PUBLISH 分支） ---------- */
static void onenet_rev_pro(unsigned char *cmd)
{
    MQTT_PACKET_STRUCTURE mqttPacket = {NULL, 0, 0, 0};
    char *cmdid_topic = NULL;
    char *req_payload = NULL;
    unsigned short topic_len = 0;
    unsigned short req_len = 0;
    unsigned char type = 0;
    unsigned char qos = 0;
    static unsigned short pkt_id = 0;

    type = MQTT_UnPacketRecv(cmd);
    if (type != MQTT_PKT_PUBLISH) {
        /* CONNACK/SUBACK 等只打印，不处理 */
        printf("[ONENET] rx type=%d\r\n", (int)type);
        return;
    }

    if (MQTT_UnPacketPublish(cmd, &cmdid_topic, &topic_len,
                             &req_payload, &req_len, &qos, &pkt_id) != 0) {
        return;
    }

    if (cmdid_topic != NULL &&
        ((size_t)topic_len == strlen(s_topic_invoke)) &&
        strncmp(cmdid_topic, s_topic_invoke, topic_len) == 0) {
        /* 换电指令：payload 是 {"id":"123","version":"1.0","params":{}} */
        char id[32] = "0";
        char buf[128];
        unsigned short j;

        /* 拷贝 payload 到本地并补 \0（长度受限于 req_len） */
        j = req_len < sizeof(buf) - 1 ? req_len : sizeof(buf) - 1;
        memcpy(buf, req_payload, j);
        buf[j] = '\0';

        /* 提取 id */
        {
            const char *p = strstr(buf, "\"id\":\"");
            if (p != NULL) {
                p += 6;
                j = 0;
                while (*p && *p != '"' && j < sizeof(id) - 1) id[j++] = *p++;
                id[j] = '\0';
            }
        }

        /* 回复 invoke_reply */
        {
            char reply[160];
            snprintf(reply, sizeof(reply),
                     "{\"id\":\"%s\",\"code\":200,\"msg\":\"success\",\"data\":{\"result\":\"ok\"}}",
                     id);
            if (MQTT_PacketPublish(MQTT_PUBLISH_ID, s_topic_reply, reply,
                                   (uint32)strlen(reply), MQTT_QOS_LEVEL0, 0, 1,
                                   &mqttPacket) == 0) {
                ESP8266_SendData(mqttPacket._data, (unsigned short)mqttPacket._len);
                MQTT_DeleteBuffer(&mqttPacket);
            }
        }

        printf("[ONENET] ★ 收到小程序换电指令 id=%s，等待启动\r\n", id);
        s_swap_requested = 1;
    }
    else if (cmdid_topic != NULL &&
             ((size_t)topic_len == strlen(s_topic_post_reply)) &&
             strncmp(cmdid_topic, s_topic_post_reply, topic_len) == 0) {
        /* 上报结果回复：平台是否接受我们的属性上报（200=成功，否则看 msg） */
        printf("[ONENET] ★ 上报回复: %.*s\r\n", (int)req_len, (const char *)req_payload);
    } else {
        printf("[ONENET] rx topic not swap\r\n");
    }

    /* 释放 MqttKit 动态分配的内存（教程同样这么释放） */
    if (cmdid_topic) MQTT_FreeBuffer(cmdid_topic);
    if (req_payload) MQTT_FreeBuffer(req_payload);
}

/* ---------- 模拟小程序下发换电指令（调试：串口发 SWAPTEST，验证主板能否收到） ---------- */
void ONENET_TestSwapCmd(void)
{
    printf("[ONENET] ★ 模拟小程序下发换电指令\r\n");
    s_swap_requested = 1;
}
