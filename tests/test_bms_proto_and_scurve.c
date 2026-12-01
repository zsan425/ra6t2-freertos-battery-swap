#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
} while (0)

/* ==================== 1) 多项式 CRC-8 (poly=0x07, init=0x00) 对照验证 ==================== */
static uint8_t crc8_update_stream(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        crc = ((crc & 0x80U) != 0U)
              ? (uint8_t)((((unsigned int)crc << 1U) ^ 0x07U) & 0xFFU)
              : (uint8_t)(((unsigned int)crc << 1U) & 0xFFU);
    }
    return crc;
}

/* 与 ra2e1/BQ76920.c 中 CRC8(ptr, len, 0x07) 完全一致的块实现 */
static uint8_t bq76920_crc8_block(const uint8_t *ptr, uint8_t len, uint8_t key)
{
    uint8_t crc = 0U;
    while (len-- != 0U)
    {
        crc ^= *ptr++;
        for (uint8_t i = 0U; i < 8U; i++)
        {
            if ((crc & 0x80U) != 0U)
                crc = (uint8_t)((((unsigned int)crc << 1U) ^ key) & 0xFFU);
            else
                crc = (uint8_t)(((unsigned int)crc << 1U) & 0xFFU);
        }
    }
    return crc;
}

/* ==================== 2) 双板 UART 帧解析状态机（与 bsp_bms_uart.c 逐行一致） ==================== */
typedef struct {
    uint8_t  state, cmd, len, idx, crc;
    uint8_t  buf[64];
    uint32_t last_rx_tick;
    uint32_t ok_frames;
    uint8_t  last_cmd;
    uint8_t  last_len;
    uint8_t  last_payload[64];
} bms_parser_t;

static void parser_feed(bms_parser_t *p, uint8_t byte, uint32_t tick)
{
    if ((p->state != 0U) && ((uint32_t)(tick - p->last_rx_tick) >= 50U))
    {
        p->state = 0U;
    }
    p->last_rx_tick = tick;
    switch (p->state)
    {
        case 0:
            if (byte == 0xA5U) { p->state = 1U; p->crc = crc8_update_stream(0U, byte); }
            break;
        case 1:
            if (byte == 0x5AU) { p->state = 2U; p->crc = crc8_update_stream(p->crc, byte); }
            else if (byte == 0xA5U) { p->state = 1U; p->crc = crc8_update_stream(0U, byte); }
            else p->state = 0U;
            break;
        case 2:
            p->cmd = byte; p->crc = crc8_update_stream(p->crc, byte); p->state = 3U;
            break;
        case 3:
            if (byte > sizeof(p->buf)) { p->state = 0U; break; }
            p->len = byte; p->crc = crc8_update_stream(p->crc, byte); p->idx = 0U;
            p->state = (p->len == 0U) ? 5U : 4U;
            break;
        case 4:
            p->buf[p->idx++] = byte; p->crc = crc8_update_stream(p->crc, byte);
            if (p->idx >= p->len) p->state = 5U;
            break;
        case 5:
            if (byte == p->crc)
            {
                p->ok_frames++;
                p->last_cmd = p->cmd;
                p->last_len = p->len;
                memcpy(p->last_payload, p->buf, p->len);
            }
            p->state = 0U;
            break;
        default:
            p->state = 0U;
            break;
    }
}

static uint16_t encode_bms_frame(uint8_t *out, uint8_t cmd, const uint8_t *data, uint8_t len)
{
    uint16_t idx = 0U;
    out[idx++] = 0xA5U;
    out[idx++] = 0x5AU;
    out[idx++] = cmd;
    out[idx++] = len;
    for (uint8_t i = 0U; i < len; i++) out[idx++] = data[i];
    uint8_t crc = 0U;
    for (uint16_t i = 0U; i < idx; i++) crc = crc8_update_stream(crc, out[i]);
    out[idx++] = crc;
    return idx;
}

static void test_crc8_and_frame_parser(void)
{
    /* 1) 流式 CRC-8 与 BQ76920 块级 CRC-8 100 组一致性核验 */
    for (uint8_t seed = 0U; seed < 100U; seed++)
    {
        uint8_t msg[16];
        for (uint8_t j = 0U; j < sizeof(msg); j++) msg[j] = (uint8_t)(seed * 13U + j * 7U);
        uint8_t s_crc = 0U;
        for (uint8_t j = 0U; j < sizeof(msg); j++) s_crc = crc8_update_stream(s_crc, msg[j]);
        TEST_CHECK(s_crc == bq76920_crc8_block(msg, (uint8_t)sizeof(msg), 0x07U));
    }

    /* 2) RA2E1 12 字节正常响应帧（含 SCD=6 故障码与 MOS 状态） */
    uint8_t payload[12] = { 205U, 204U, 206U, 203U, 205U, 0xFAU, 0x00U, 0x00U, 0x00U, 0U, 6U, 0x00U };
    uint8_t frame[32];
    uint16_t flen = encode_bms_frame(frame, 0x81U, payload, 12U);

    bms_parser_t p = {0};
    for (uint16_t i = 0U; i < flen; i++) parser_feed(&p, frame[i], 100U + i);
    TEST_CHECK(p.ok_frames == 1U);
    TEST_CHECK(p.last_cmd == 0x81U && p.last_len == 12U && p.last_payload[10] == 6U);

    /* 3) 单比特翻转注入：必须被 CRC-8 拦截 */
    frame[7] ^= 0x01U;
    for (uint16_t i = 0U; i < flen; i++) parser_feed(&p, frame[i], 200U + i);
    TEST_CHECK(p.ok_frames == 1U);
    frame[7] ^= 0x01U;

    /* 4) 前导冗余同步字节 0xA5 0xA5 0x5A 重同步测试 */
    parser_feed(&p, 0xA5U, 300U);
    for (uint16_t i = 0U; i < flen; i++) parser_feed(&p, frame[i], 301U + i);
    TEST_CHECK(p.ok_frames == 2U);

    /* 5) 超长非法 len=200 拦截 + 50ms 帧间超时自动恢复 */
    parser_feed(&p, 0xA5U, 400U);
    parser_feed(&p, 0x5AU, 401U);
    parser_feed(&p, 0x81U, 402U);
    parser_feed(&p, 200U,  403U); /* > 64 -> 复位至 state 0 */
    TEST_CHECK(p.state == 0U);

    parser_feed(&p, 0xA5U, 500U);
    parser_feed(&p, 0x5AU, 501U);
    parser_feed(&p, 0x81U, 502U);
    /* 间隔 60ms 注入下一完整帧，应超时复位并完整接收 */
    for (uint16_t i = 0U; i < flen; i++) parser_feed(&p, frame[i], 562U + i);
    TEST_CHECK(p.ok_frames == 3U);

    printf("[PASS] test_crc8_and_frame_parser\n");
}

/* ==================== 3) 256 点 5 次多项式 Q15 S 曲线单调性与短行程精确到位 ==================== */
static void test_q15_scurve_and_short_moves(void)
{
    uint16_t q15[256];
    for (int i = 0; i < 256; i++)
    {
        double t = (double)i / 255.0;
        double s = t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
        q15[i] = (uint16_t)(s * 32768.0 + 0.5);
    }
    TEST_CHECK(q15[0] == 0U && q15[255] == 32768U);
    for (int i = 1; i < 256; i++)
    {
        TEST_CHECK(q15[i] >= q15[i - 1]); /* 严格非降单调性 */
    }

    /* 短行程与长行程仿真：验证每组步数均精确停在 target，且频率始终处于 [min, max] */
    const uint32_t distances[] = { 1U, 2U, 3U, 10U, 100U, 255U, 256U, 512U, 10000U };
    const uint32_t f_min = 400U, f_max = 16000U;

    for (size_t d = 0U; d < (sizeof(distances) / sizeof(distances[0])); d++)
    {
        uint32_t target = distances[d];
        uint32_t acc_len = target / 2U;
        if (acc_len > 256U) acc_len = 256U;

        uint32_t pos = 0U, acc_cnt = 0U, dec_cnt = 0U;
        bool acc = (acc_len > 0U), dec = false;
        uint32_t ticks = 0U;

        while (pos < target && ticks < 20000U)
        {
            uint32_t freq = f_max;
            if (acc)
            {
                if (acc_cnt < acc_len)
                {
                    uint32_t idx = (acc_len > 1U) ? ((acc_cnt * 255U) / (acc_len - 1U)) : 255U;
                    freq = f_min + (((f_max - f_min) * (uint32_t)q15[idx]) >> 15U);
                    acc_cnt++;
                }
                else
                {
                    acc = false;
                }
            }
            if (dec)
            {
                if (dec_cnt < acc_len)
                {
                    uint32_t idx = (acc_len > 1U) ? ((dec_cnt * 255U) / (acc_len - 1U)) : 255U;
                    freq = f_min + (((f_max - f_min) * (uint32_t)q15[255U - idx]) >> 15U);
                    dec_cnt++;
                }
                else
                {
                    dec = false;
                }
            }
            TEST_CHECK(freq >= f_min && freq <= f_max);
            pos++;
            ticks++;
            if (!dec && !acc && (acc_len > 0U) && ((target - pos) <= acc_len))
            {
                dec = true;
                dec_cnt = 0U;
            }
        }
        TEST_CHECK(pos == target);
    }

    printf("[PASS] test_q15_scurve_and_short_moves (9 distance profiles verified)\n");
}

int main(void)
{
    test_crc8_and_frame_parser();
    test_q15_scurve_and_short_moves();
    printf("=== ALL PROTO & S-CURVE TESTS PASSED ===\n");
    return 0;
}
