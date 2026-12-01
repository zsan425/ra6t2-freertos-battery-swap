#include "bsp_nvram.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
} while (0)

/* ==================== Mock Flash 后端（支持任意步骤掉电故障注入） ==================== */
#define MOCK_SLOTS_PER_BANK 8U

static uint8_t  g_flash[NVRAM_BANK_COUNT][MOCK_SLOTS_PER_BANK * sizeof(nvram_record_t)];
static uint32_t g_mock_erase_calls = 0U;
static uint32_t g_mock_write_calls = 0U;
static int      g_fail_write_countdown = -1; /* >=0 时在对应次写入模拟掉电失败 */
static int      g_corrupt_write_once   = 0;  /* 1 时写入半写脏字节模拟写中途掉电 */

static void mock_flash_reset(void)
{
    memset(g_flash, 0xFF, sizeof(g_flash));
    g_mock_erase_calls     = 0U;
    g_mock_write_calls     = 0U;
    g_fail_write_countdown = -1;
    g_corrupt_write_once   = 0;
}

static bool mock_read_slot(uint8_t bank, uint16_t slot, void *out_buf, size_t len)
{
    if ((bank >= NVRAM_BANK_COUNT) || (slot >= MOCK_SLOTS_PER_BANK) || (len != sizeof(nvram_record_t)))
    {
        return false;
    }
    memcpy(out_buf, &g_flash[bank][(size_t)slot * sizeof(nvram_record_t)], len);
    return true;
}

static bool mock_write_slot(uint8_t bank, uint16_t slot, const void *in_buf, size_t len)
{
    if ((bank >= NVRAM_BANK_COUNT) || (slot >= MOCK_SLOTS_PER_BANK) || (len != sizeof(nvram_record_t)))
    {
        return false;
    }
    g_mock_write_calls++;
    if (g_fail_write_countdown == 0)
    {
        g_fail_write_countdown = -1;
        return false;
    }
    if (g_fail_write_countdown > 0)
    {
        g_fail_write_countdown--;
    }

    uint8_t *dst = &g_flash[bank][(size_t)slot * sizeof(nvram_record_t)];
    memcpy(dst, in_buf, len);
    if (g_corrupt_write_once)
    {
        /* 模拟掉电半写：翻转负载末字节使 CRC32 失效 */
        dst[len - 5U] ^= 0x5AU;
        g_corrupt_write_once = 0;
    }
    return true;
}

static bool mock_erase_bank(uint8_t bank)
{
    if (bank >= NVRAM_BANK_COUNT)
    {
        return false;
    }
    g_mock_erase_calls++;
    memset(g_flash[bank], 0xFF, sizeof(g_flash[bank]));
    return true;
}

static const nvram_storage_ops_t g_mock_ops = {
    .read_slot      = mock_read_slot,
    .write_slot     = mock_write_slot,
    .erase_bank     = mock_erase_bank,
    .slots_per_bank = MOCK_SLOTS_PER_BANK
};

/* ==================== 用例 1：冷启动 + 1000 次追加写 A/B 磨损均衡 ==================== */
static void test_wear_leveling_1000_commits(void)
{
    mock_flash_reset();
    NVRAM_RegisterBackend(&g_mock_ops);

    bool restored = NVRAM_InitAndValidate();
    TEST_CHECK(!restored);
    TEST_CHECK(!NVRAM_HasFreshFaultRecovery());
    TEST_CHECK(NVRAM_GetRecord()->seq == 1U);

    uint32_t base_erases = g_mock_erase_calls;
    for (uint32_t i = 0U; i < 1000U; i++)
    {
        nvram_record_t rec = *NVRAM_GetRecord();
        rec.x_steps    = (int32_t)(i * 10U);
        rec.y_steps    = (int32_t)(-(int32_t)i);
        rec.z_steps    = (int32_t)(i * 3U);
        rec.swap_count = (uint16_t)(i + 1U);
        TEST_CHECK(NVRAM_Commit(&rec));
    }

    /* 1000 次提交在 8 槽/区下约每 8 次迁移一次（2 次擦除），远低于原地擦除的 1000 次 */
    uint32_t total_erases = g_mock_erase_calls - base_erases;
    TEST_CHECK(total_erases <= 260U);

    /* 模拟掉电重启后重新扫描恢复 */
    TEST_CHECK(NVRAM_InitAndValidate());
    TEST_CHECK(!NVRAM_HasFreshFaultRecovery());
    const nvram_record_t *after = NVRAM_GetRecord();
    TEST_CHECK(after->seq == 1001U);
    TEST_CHECK(after->swap_count == 1000U);
    TEST_CHECK(after->x_steps == 9990);
    TEST_CHECK(after->y_steps == -999);
    TEST_CHECK(after->z_steps == 2997);

    printf("[PASS] test_wear_leveling_1000_commits (erases=%lu for 1000 commits)\n",
           (unsigned long)total_erases);
}

/* ==================== 用例 2：A/B 迁移中途掉电/半写故障注入（零数据丢失） ==================== */
static void test_power_loss_during_migration(void)
{
    mock_flash_reset();
    NVRAM_RegisterBackend(&g_mock_ops);
    (void)NVRAM_InitAndValidate();

    /* 填满 Bank A 剩余 7 槽（总计 8/8 槽） */
    for (uint32_t i = 0U; i < 7U; i++)
    {
        nvram_record_t rec = *NVRAM_GetRecord();
        rec.swap_count = (uint16_t)(10U + i);
        TEST_CHECK(NVRAM_Commit(&rec));
    }
    TEST_CHECK(NVRAM_GetRecord()->swap_count == 16U);

    /* 下一次 Commit 必触发 Bank A -> Bank B 乒乓迁移：注入半写字节损坏 */
    g_corrupt_write_once = 1;
    nvram_record_t bad_rec = *NVRAM_GetRecord();
    bad_rec.swap_count = 99U;
    TEST_CHECK(!NVRAM_Commit(&bad_rec)); /* 回读校验必须拦截，绝不擦除旧 Bank A */

    /* 模拟掉电重启：Bank A 中 swap_count=16 的完整快照必须完好恢复 */
    TEST_CHECK(NVRAM_InitAndValidate());
    TEST_CHECK(NVRAM_GetRecord()->swap_count == 16U);

    /* 下次正常写入应成功完成迁移 */
    nvram_record_t ok_rec = *NVRAM_GetRecord();
    ok_rec.swap_count = 17U;
    TEST_CHECK(NVRAM_Commit(&ok_rec));
    TEST_CHECK(NVRAM_InitAndValidate());
    TEST_CHECK(NVRAM_GetRecord()->swap_count == 17U);

    printf("[PASS] test_power_loss_during_migration\n");
}

/* ==================== 用例 3：NMI 故障快照 CRC32 往返 + 负数坐标 + 防 WDT 覆盖根因 ==================== */
static void test_nmi_fault_snapshot_roundtrip(void)
{
    mock_flash_reset();
    NVRAM_RegisterBackend(&g_mock_ops);
    (void)NVRAM_InitAndValidate();

    /* 场景 A：栈溢出钩子先写入 fault_code=2（含负数坐标），随后 WDT(fault_code=1) 触发不得覆盖根因 */
    NVRAM_SaveOnFault(-1234, 5678, 910, 2U);
    TEST_CHECK(NVRAM_HasPendingFaultSnap());

    NVRAM_SaveOnFault(0, 0, 0, 1U); /* WDT 后到，不应覆盖已生效的 StackOverflow 快照 */
    TEST_CHECK(NVRAM_HasPendingFaultSnap());

    /* 模拟热复位启动 */
    TEST_CHECK(NVRAM_InitAndValidate());
    TEST_CHECK(NVRAM_HasFreshFaultRecovery());
    TEST_CHECK(!NVRAM_HasPendingFaultSnap()); /* 合并落盘后魔数应清除 */

    const nvram_record_t *rec = NVRAM_GetRecord();
    TEST_CHECK(rec->last_fault_code == 2U);
    TEST_CHECK(rec->x_steps == -1234);
    TEST_CHECK(rec->y_steps == 5678);
    TEST_CHECK(rec->z_steps == 910);
    TEST_CHECK(rec->wdt_reset_count == 1U);

    /* 场景 B：紧接着一次普通复位，不应再被误判为新鲜故障恢复 */
    TEST_CHECK(NVRAM_InitAndValidate());
    TEST_CHECK(!NVRAM_HasFreshFaultRecovery());

    printf("[PASS] test_nmi_fault_snapshot_roundtrip\n");
}

int main(void)
{
    test_wear_leveling_1000_commits();
    test_power_loss_during_migration();
    test_nmi_fault_snapshot_roundtrip();
    printf("=== ALL NVRAM TESTS PASSED ===\n");
    return 0;
}
