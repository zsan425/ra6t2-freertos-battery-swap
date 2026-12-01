#include "bsp_nvram.h"
#ifndef HOST_TEST
#include "hal_data.h"
#else
#define BSP_PLACE_IN_SECTION(x)
#define BSP_SECTION_NOINIT
static inline void __DMB(void) {}
#endif
#include <stdio.h>
#include <string.h>

/* ============================================================================
 *  A/B 乒乓双区 + 追加写防磨损（Log-Structured Wear Leveling）+ CRC32 持久化引擎
 *
 *  工作机制：
 *   1) 追加写：每次更新不原地擦除，而是往当前活动区下一个 0xFF 空槽追加写入
 *      {magic, seq++, payload, CRC32}，将单块擦写寿命放大 N 倍。
 *   2) A/B 乒乓防掉电损坏：当前区写满时，先擦除备用区 → 将最新记录写入备用区槽 0
 *      → 回读验证 CRC32 通过后，才擦除旧区并切换活动区；任意时刻断电均至少保留一份完整快照。
 *   3) 默认后端位于 FSP .bss.noinit (UNINIT) 段，支持热复位零延迟恢复；
 *      通过 NVRAM_RegisterBackend() 可无缝挂接 RA6T2 16KB Data Flash (r_flash_hp)。
 * ============================================================================ */

/* 默认后端：.bss.noinit (UNINIT) 双区存储池（2 * 8 * 32B = 512B） */
static uint8_t s_noinit_banks[NVRAM_BANK_COUNT][NVRAM_SLOTS_PER_BANK * sizeof(nvram_record_t)]
    BSP_PLACE_IN_SECTION(BSP_SECTION_NOINIT);

/* 独立 NMI 故障快照区（.bss.noinit UNINIT）：仅由 NMI/异常钩子单向写入，
 * 绝不与任务上下文的 NVRAM_Commit() 状态机共享变量，彻底消除 NMI 重入竞态 */
#define NMI_FAULT_MAGIC  (0x4E4D4946UL)   /* "NMIF" */
typedef struct {
    uint32_t magic;
    uint16_t fault_code;
    uint16_t reserved;
    int32_t  x_steps;
    int32_t  y_steps;
    int32_t  z_steps;
    uint32_t crc32;
} nmi_fault_snap_t;

static nmi_fault_snap_t s_nmi_snap BSP_PLACE_IN_SECTION(BSP_SECTION_NOINIT);

static nvram_record_t s_cache;
static bool           s_restored            = false;
static bool           s_fresh_fault_recover = false;
static uint8_t        s_active_bank         = 0U;
static uint16_t       s_next_slot           = 0U;
static uint32_t       s_erase_count         = 0U;

/* 统一计算 NMI 故障快照 CRC32（从 fault_code 起至 crc32 前，不含最后写入的 magic 字段） */
static uint32_t calc_nmi_snap_crc32(const nmi_fault_snap_t *snap);

/* ==================== 默认 .bss.noinit 后端实现 ==================== */
static bool noinit_read_slot(uint8_t bank, uint16_t slot, void *out_buf, size_t len)
{
    if ((bank >= NVRAM_BANK_COUNT) || (slot >= NVRAM_SLOTS_PER_BANK) || (len != sizeof(nvram_record_t)))
    {
        return false;
    }
    memcpy(out_buf, &s_noinit_banks[bank][(size_t)slot * sizeof(nvram_record_t)], len);
    return true;
}

static bool noinit_write_slot(uint8_t bank, uint16_t slot, const void *in_buf, size_t len)
{
    if ((bank >= NVRAM_BANK_COUNT) || (slot >= NVRAM_SLOTS_PER_BANK) || (len != sizeof(nvram_record_t)))
    {
        return false;
    }
    memcpy(&s_noinit_banks[bank][(size_t)slot * sizeof(nvram_record_t)], in_buf, len);
    return true;
}

static bool noinit_erase_bank(uint8_t bank)
{
    if (bank >= NVRAM_BANK_COUNT)
    {
        return false;
    }
    memset(s_noinit_banks[bank], 0xFF, sizeof(s_noinit_banks[bank]));
    return true;
}

static const nvram_storage_ops_t s_default_ops = {
    .read_slot      = noinit_read_slot,
    .write_slot     = noinit_write_slot,
    .erase_bank     = noinit_erase_bank,
    .slots_per_bank = NVRAM_SLOTS_PER_BANK
};

static const nvram_storage_ops_t *s_ops = &s_default_ops;

/* ==================== IEEE 802.3 CRC32 ==================== */
static uint32_t calc_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0U; i < len; i++)
    {
        crc ^= (uint32_t)data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            crc = (crc & 1UL) ? ((crc >> 1U) ^ 0xEDB88320UL) : (crc >> 1U);
        }
    }
    return ~crc;
}

static uint32_t calc_nmi_snap_crc32(const nmi_fault_snap_t *snap)
{
    const uint8_t *payload = (const uint8_t *)&snap->fault_code;
    size_t         len     = offsetof(nmi_fault_snap_t, crc32) - offsetof(nmi_fault_snap_t, fault_code);
    return calc_crc32(payload, len);
}

bool NVRAM_HasPendingFaultSnap(void)
{
    if (s_nmi_snap.magic != NMI_FAULT_MAGIC)
    {
        return false;
    }
    return (s_nmi_snap.crc32 == calc_nmi_snap_crc32(&s_nmi_snap));
}

bool NVRAM_HasFreshFaultRecovery(void)
{
    return s_fresh_fault_recover;
}

static bool is_record_valid(const nvram_record_t *rec)
{
    if ((rec->magic != NVRAM_MAGIC) || (rec->version != NVRAM_VERSION))
    {
        return false;
    }
    uint32_t expected = calc_crc32((const uint8_t *)rec, offsetof(nvram_record_t, crc32));
    return (rec->crc32 == expected);
}

static bool is_slot_erased(const nvram_record_t *rec)
{
    const uint8_t *p = (const uint8_t *)rec;
    for (size_t i = 0U; i < sizeof(nvram_record_t); i++)
    {
        if (p[i] != 0xFFU)
        {
            return false;
        }
    }
    return true;
}

/* ==================== 对外 API ==================== */
void NVRAM_RegisterBackend(const nvram_storage_ops_t *ops)
{
    if ((ops != NULL) && (ops->read_slot != NULL) &&
        (ops->write_slot != NULL) && (ops->erase_bank != NULL) &&
        (ops->slots_per_bank >= 2U))
    {
        s_ops = ops;
    }
}

bool NVRAM_InitAndValidate(void)
{
    nvram_record_t tmp;
    bool           found     = false;
    uint32_t       best_seq  = 0U;
    uint8_t        best_bank = 0U;
    uint16_t       best_slot = 0U;

    /* 扫描 A/B 双区所有槽位，寻找 CRC32 合法且 seq 最大的最新快照 */
    for (uint8_t b = 0U; b < NVRAM_BANK_COUNT; b++)
    {
        for (uint16_t s = 0U; s < s_ops->slots_per_bank; s++)
        {
            if (s_ops->read_slot(b, s, &tmp, sizeof(tmp)) && is_record_valid(&tmp))
            {
                if (!found || (tmp.seq > best_seq))
                {
                    found     = true;
                    best_seq  = tmp.seq;
                    best_bank = b;
                    best_slot = s;
                    s_cache   = tmp;
                }
            }
        }
    }

    if (found)
    {
        s_active_bank = best_bank;
        /* 定位活动区内下一个全 0xFF 空槽，准备追加写 */
        s_next_slot = (uint16_t)(best_slot + 1U);
        while (s_next_slot < s_ops->slots_per_bank)
        {
            if (s_ops->read_slot(s_active_bank, s_next_slot, &tmp, sizeof(tmp)) && is_slot_erased(&tmp))
            {
                break;
            }
            s_next_slot++;
        }
        s_restored = true;
    }
    else
    {
        /* 冷上电或双区均无合法快照：擦除 A/B 双区并写入初始记录 */
        (void)s_ops->erase_bank(0U);
        (void)s_ops->erase_bank(1U);
        memset(&s_cache, 0, sizeof(s_cache));
        s_active_bank = 0U;
        s_next_slot   = 0U;
        s_restored    = false;
        (void)NVRAM_Commit(&s_cache);
    }

    s_fresh_fault_recover = false;

    /* 检查独立 NMI 故障快照区：若热复位前由 NMI/钩子写入有效 CRC32，则在启动单线程阶段合并进 A/B 持久化引擎 */
    if (s_nmi_snap.magic == NMI_FAULT_MAGIC)
    {
        uint32_t snap_crc = calc_nmi_snap_crc32(&s_nmi_snap);
        if (s_nmi_snap.crc32 == snap_crc)
        {
            nvram_record_t merged = s_cache;
            merged.x_steps         = s_nmi_snap.x_steps;
            merged.y_steps         = s_nmi_snap.y_steps;
            merged.z_steps         = s_nmi_snap.z_steps;
            merged.last_fault_code = s_nmi_snap.fault_code;
            merged.wdt_reset_count++;
            if (NVRAM_Commit(&merged))
            {
                s_restored            = true;
                s_fresh_fault_recover = true;
                s_nmi_snap.magic      = 0UL; /* 仅合并落盘成功后清魔数 */
            }
        }
        else
        {
            /* 损坏或冷上电随机值，清掉魔数 */
            s_nmi_snap.magic = 0UL;
        }
    }

    return s_restored;
}

bool NVRAM_Commit(const nvram_record_t *rec)
{
    if (rec == NULL)
    {
        return false;
    }

    nvram_record_t out = *rec;
    out.magic   = NVRAM_MAGIC;
    out.version = NVRAM_VERSION;
    out.seq     = s_cache.seq + 1U;
    out.crc32   = calc_crc32((const uint8_t *)&out, offsetof(nvram_record_t, crc32));

    /* 1) 当前活动区仍有空槽：直接追加写（零擦除，磨损均衡） */
    if (s_next_slot < s_ops->slots_per_bank)
    {
        if (!s_ops->write_slot(s_active_bank, s_next_slot, &out, sizeof(out)))
        {
            return false;
        }
        s_cache = out;
        s_next_slot++;
        return true;
    }

    /* 2) 当前活动区已满：执行 A/B 乒乓迁移（先写新验证，再擦旧区，防掉电丢数据） */
    uint8_t next_bank = (uint8_t)(1U - s_active_bank);
    if (!s_ops->erase_bank(next_bank))
    {
        return false;
    }
    s_erase_count++;

    if (!s_ops->write_slot(next_bank, 0U, &out, sizeof(out)))
    {
        return false;
    }

    /* 回读校验新槽 CRC32，确保迁移落盘完整 */
    nvram_record_t verify;
    if (!s_ops->read_slot(next_bank, 0U, &verify, sizeof(verify)) || !is_record_valid(&verify))
    {
        return false;
    }

    /* 迁移确认成功后，擦除旧区并切换活动区 */
    (void)s_ops->erase_bank(s_active_bank);
    s_erase_count++;
    s_active_bank = next_bank;
    s_next_slot   = 1U;
    s_cache       = out;
    return true;
}

void NVRAM_SaveOnFault(int32_t x, int32_t y, int32_t z, uint16_t fault_code)
{
    /* 若已有更高优先级钩子（栈溢出/堆不足/Assert）写好合法快照，WDT 随后触发时不覆盖真实根因 */
    if ((fault_code == 1U) && NVRAM_HasPendingFaultSnap())
    {
        return;
    }

    /* NMI / 异常上下文只写独立无锁快照区，绝不重入 NVRAM_Commit() */
    s_nmi_snap.magic      = 0UL;
    s_nmi_snap.fault_code = fault_code;
    s_nmi_snap.reserved   = 0U;
    s_nmi_snap.x_steps    = x;
    s_nmi_snap.y_steps    = y;
    s_nmi_snap.z_steps    = z;
    s_nmi_snap.crc32      = calc_nmi_snap_crc32(&s_nmi_snap);
    __DMB();
    s_nmi_snap.magic      = NMI_FAULT_MAGIC;
}

void NVRAM_RecordSwapDone(void)
{
    nvram_record_t next = s_cache;
    next.swap_count++;
    (void)NVRAM_Commit(&next);
}

const nvram_record_t *NVRAM_GetRecord(void)
{
    return &s_cache;
}

void NVRAM_PrintInfo(void)
{
    printf("=== NVRAM (A/B Ping-Pong + Wear-Leveling + CRC32) ===\r\n");
    printf("  Restored    : %s (seq=%lu, CRC32=0x%08lX)\r\n",
           s_restored ? "YES" : "NO (cold boot)",
           (unsigned long)s_cache.seq,
           (unsigned long)s_cache.crc32);
    printf("  Active Bank : %c  Slots: %u/%u  Erases: %lu\r\n",
           (s_active_bank == 0U) ? 'A' : 'B',
           (unsigned)s_next_slot,
           (unsigned)s_ops->slots_per_bank,
           (unsigned long)s_erase_count);
    printf("  Saved pos   : X=%ld Y=%ld Z=%ld\r\n",
           (long)s_cache.x_steps, (long)s_cache.y_steps, (long)s_cache.z_steps);
    printf("  Swap / Fault: swaps=%u, faults=%u (last_code=%u)\r\n",
           (unsigned)s_cache.swap_count,
           (unsigned)s_cache.wdt_reset_count,
           (unsigned)s_cache.last_fault_code);
}
