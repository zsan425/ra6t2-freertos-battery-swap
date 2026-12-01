#include "bsp_screen_uart.h"
#include "rtos/app_rtos.h"
#include <string.h>
#include <stdio.h>

extern volatile uint32_t g_sys_tick;

Circular_queue_t screen_uart_rx;
volatile bool g_screen_uart_tx_done;
screen_touch_event_t g_screen_touch;
static uint8_t tx_buf[256];

static uint8_t  sr_state, sr_len, sr_idx, sr_buf[64];
static uint32_t rx_cnt;
static bool     rx_first;

void Screen_UART_Init(void)
{
    sr_state = 0; rx_first = true; rx_cnt = 0;
    g_screen_uart_tx_done = false;
    g_screen_touch.fresh = false;
    R_SCI_B_UART_Open(&screen_uart3_ctrl, &screen_uart3_cfg);
}

void screen_uart3_callback(uart_callback_args_t *p)
{
    if (p->event == UART_EVENT_RX_CHAR) {
        Queue_Wirte(&screen_uart_rx, (uint8_t *)&p->data, 1);
        rx_cnt++;
    } else if (p->event == UART_EVENT_TX_COMPLETE) {
        g_screen_uart_tx_done = true;
        RTOS_NotifyScreenTxFromISR();
    }
}

static uint16_t crc16(const uint8_t *d, uint8_t n) {
    uint16_t c = 0xFFFF; uint8_t i, j;
    for (i=0; i<n; i++) { c^=d[i]; for (j=0; j<8; j++) c=(c&1)?((c>>1)^0xA001):(c>>1); }
    return c;
}

static void raw_send(const uint8_t *d, uint8_t n) {
    uint32_t t;
    g_screen_uart_tx_done = false;
    RTOS_ResetScreenTxSem(); /* 排空上次超时遗留的信号量，防提前返回踩踏 tx_buf */
    R_SCI_B_UART_Write(&screen_uart3_ctrl, (uint8_t *)d, n);
    if (RTOS_IsRunning()) {
        (void)RTOS_WaitScreenTx(100U);
    } else {
        t = g_sys_tick;
        while (!g_screen_uart_tx_done) {
            if ((uint32_t)(g_sys_tick - t) >= 100U) break;   /* 100ms 超时，防 TX_COMPLETE 丢失死等 */
        }
    }
}
static void send_delay(void)
{
    if (RTOS_IsRunning()) {
        RTOS_DelayMs(2);
    } else {
        for (volatile uint32_t i=0; i<20000; i++) {}
    }
}

/* ====== 写文本(字节) ====== */
void screen_write_vp_text(uint16_t vp, const char *text)
{
    uint8_t tlen = (uint8_t)strlen(text); if (tlen>196) tlen=196;
    uint8_t idx=0;
    tx_buf[idx++]=0x5A; tx_buf[idx++]=0xA5;
    tx_buf[idx++]=1+2+tlen+2+2; tx_buf[idx++]=0x10;
    tx_buf[idx++]=(uint8_t)(vp>>8); tx_buf[idx++]=(uint8_t)(vp&0xFF);
    memcpy(&tx_buf[idx], text, tlen); idx+=tlen;
    tx_buf[idx++]=0x00; tx_buf[idx++]=0x00;
    uint16_t crc = crc16(&tx_buf[3], idx-3);
    tx_buf[idx++]=(uint8_t)(crc&0xFF); tx_buf[idx++]=(uint8_t)(crc>>8);
    raw_send(tx_buf, idx); send_delay();
}

/* ====== 写文本(字编码) ====== */
void screen_write_vp_text_w(uint16_t vp, const char *text)
{
    /* tx_buf[256] = 6 字节帧头 + wlen + 2 字节结束符 + 2 字节 CRC16 => wlen 上限 244 防越界 */
    uint8_t wbuf[248];
    uint16_t wlen = 0U;
    size_t   i    = 0U;
    size_t   blen = strlen(text);
    while ((i < blen) && (wlen <= 242U)) {
        uint8_t b = (uint8_t)text[i];
        if ((b >= 0x81U) && (b <= 0xFEU) && ((i + 1U) < blen)) {
            wbuf[wlen++] = b;
            wbuf[wlen++] = (uint8_t)text[i + 1U];
            i += 2U;
        } else {
            wbuf[wlen++] = 0x00U;
            wbuf[wlen++] = b;
            i += 1U;
        }
    }
    wbuf[wlen++] = 0x00U;
    wbuf[wlen++] = 0x00U;
    uint8_t idx = 0U;
    tx_buf[idx++] = 0x5AU;
    tx_buf[idx++] = 0xA5U;
    tx_buf[idx++] = (uint8_t)(1U + 2U + wlen + 2U);
    tx_buf[idx++] = 0x10U;
    tx_buf[idx++] = (uint8_t)(vp >> 8U);
    tx_buf[idx++] = (uint8_t)(vp & 0xFFU);
    memcpy(&tx_buf[idx], wbuf, (size_t)wlen);
    idx = (uint8_t)(idx + wlen);
    uint16_t crc = crc16(&tx_buf[3], (uint8_t)(idx - 3U));
    tx_buf[idx++] = (uint8_t)(crc & 0xFFU);
    tx_buf[idx++] = (uint8_t)(crc >> 8U);
    raw_send(tx_buf, idx);
    send_delay();
}

/* ====== 写数值(16bit) ====== */
void screen_write_vp_value(uint16_t vp, uint16_t value)
{
    uint8_t d[5]={0x10,(uint8_t)(vp>>8),(uint8_t)(vp&0xFF),(uint8_t)(value>>8),(uint8_t)(value&0xFF)};
    uint16_t crc=crc16(d,5);
    uint8_t c[]={0x5A,0xA5,0x07,0x10,(uint8_t)(vp>>8),(uint8_t)(vp&0xFF),(uint8_t)(value>>8),(uint8_t)(value&0xFF),(uint8_t)(crc&0xFF),(uint8_t)(crc>>8)};
    raw_send(c,sizeof(c)); send_delay();
}

/* ====== 切页 ====== */
void screen_switch_page(uint8_t page_id)
{
    uint8_t d[5]={0x10,0x70,0x00,0x00,page_id};
    uint16_t crc=crc16(d,5);
    uint8_t c[]={0x5A,0xA5,0x07,0x10,0x70,0x00,0x00,page_id,(uint8_t)(crc&0xFF),(uint8_t)(crc>>8)};
    raw_send(c,sizeof(c)); send_delay();
}

/* ====== 切图标 ====== */
void screen_set_icon(uint16_t vp, uint16_t img)
{
    uint8_t d[5]={0x10,(uint8_t)(vp>>8),(uint8_t)(vp&0xFF),(uint8_t)(img>>8),(uint8_t)(img&0xFF)};
    uint16_t crc=crc16(d,5);
    uint8_t c[]={0x5A,0xA5,0x07,0x10,(uint8_t)(vp>>8),(uint8_t)(vp&0xFF),(uint8_t)(img>>8),(uint8_t)(img&0xFF),(uint8_t)(crc&0xFF),(uint8_t)(crc>>8)};
    raw_send(c,sizeof(c)); send_delay();
}

/* ====== 轮询触摸 ====== */
static uint32_t poll_tick;
void screen_poll_touch(void)
{
    /* 轮询周期缩短至 100ms，显著降低串口屏急停响应延迟 */
    if ((g_sys_tick-poll_tick)<100U) return;
    poll_tick=g_sys_tick;
    uint8_t d[]={0x03,0x09,0x01,0x00,0x02};
    uint16_t crc=crc16(d,5);
    uint8_t c[]={0x5A,0xA5,0x07,0x03,0x09,0x01,0x00,0x02,(uint8_t)(crc&0xFF),(uint8_t)(crc>>8)};
    raw_send(c,sizeof(c));
}

/* ====== 接收触摸反馈 ====== */
void screen_uart_process_rx(void)
{
    uint8_t b;
    while (Queue_Read(&screen_uart_rx, &b, 1))
    {
        switch (sr_state) {
        case 0: if (b==0x5AU) sr_state=1; break;
        case 1:
            if (b==0xA5U) sr_state=2;
            else if (b==0x5AU) sr_state=1;
            else sr_state=0;
            break;
        case 2:
            if ((b == 0U) || (b > sizeof(sr_buf))) { sr_state = 0; break; } /* 拒绝非法长度防状态机卡死 */
            sr_len = b; sr_idx = 0; sr_state = 3;
            break;
        case 3:
            if (sr_idx<sizeof(sr_buf)) sr_buf[sr_idx++]=b;
            if (sr_idx>=sr_len) {
                if (sr_buf[0]==0x41 && sr_len>=5) {
                    uint16_t addr=(uint16_t)((sr_buf[1]<<8)|sr_buf[2]);
                    uint16_t key=(uint16_t)((sr_buf[3]<<8)|sr_buf[4]);
                    static uint16_t last;
                    if (addr==0xFFFF && key!=last) {
                        g_screen_touch.key_code=(uint8_t)(key&0xFF);
                        g_screen_touch.fresh=true;
                        last=key;
                    }
                }
                sr_state=0;
            }
            break;
        default: sr_state=0; break;
        }
    }
}
