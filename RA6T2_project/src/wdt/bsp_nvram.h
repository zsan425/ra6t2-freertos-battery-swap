#ifndef __BSP_NVRAM_H__
#define __BSP_NVRAM_H__

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define NVRAM_MAGIC             (0x52413654UL)   /* "RA6T" */
#define NVRAM_VERSION           (2U)
#define NVRAM_BANK_COUNT        (2U)             /* A / B 乒乓双区 */
#define NVRAM_SLOTS_PER_BANK    (8U)             /* 单区追加槽位数（切换至 16KB Data Flash 时可扩展至 256 槽/区） */

/* 32 字节定长日志槽位（适配 RA6T2 Data Flash 4B 编程粒度 & 64B 擦除块） */
typedef struct {
    uint32_t magic;
    uint32_t seq;                /* 单调递增序号：上电扫描取 CRC32 合法且 seq 最大者 */
    uint16_t version;
    uint16_t last_fault_code;    /* 0=正常, 1=WDT超时, 2=栈溢出, 3=堆不足, 4=Assert */
    int32_t  x_steps;
    int32_t  y_steps;
    int32_t  z_steps;
    uint16_t swap_count;         /* 累计完成换电次数 */
    uint16_t wdt_reset_count;    /* 累计异常复位次数 */
    uint32_t crc32;              /* IEEE 802.3 CRC32 校验（覆盖前 28 字节） */
} nvram_record_t;

/* 可插拔底层存储接口（默认使用 .bss.noinit 乒乓双区；开启 FSP r_flash_hp 后可直接挂接 16KB Data Flash） */
typedef struct {
    bool (*read_slot)(uint8_t bank, uint16_t slot, void *out_buf, size_t len);
    bool (*write_slot)(uint8_t bank, uint16_t slot, const void *in_buf, size_t len);
    bool (*erase_bank)(uint8_t bank);
    uint16_t slots_per_bank;
} nvram_storage_ops_t;

/* 可选：注册外部 Data Flash (r_flash_hp) 后端，须在 NVRAM_InitAndValidate() 前调用 */
void NVRAM_RegisterBackend(const nvram_storage_ops_t *ops);

/* 启动前预检独立 NMI 故障快照是否有效（供 Servo 上电防跌落夹持判定，不修改快照） */
bool NVRAM_HasPendingFaultSnap(void);

/* 上电扫描 A/B 双区，恢复最新有效记录（有效返回 true，冷上电自动格式化并返回 false） */
bool NVRAM_InitAndValidate(void);

/* 本次上电是否刚从 NMI 故障快照合并恢复了异常现场（仅当次有效，防止普通复位误恢复旧坐标） */
bool NVRAM_HasFreshFaultRecovery(void);

/* 追加写入当前记录（满区自动执行 A/B 乒乓迁移 + 回读校验 + 擦除旧区） */
bool NVRAM_Commit(const nvram_record_t *rec);

/* NMI / 异常钩子安全保存当前三轴位置与故障码（ISR 安全，无锁无打印） */
void NVRAM_SaveOnFault(int32_t x, int32_t y, int32_t z, uint16_t fault_code);

/* 换电完成计数 +1 并追加持久化 */
void NVRAM_RecordSwapDone(void);

/* 获取只读记录指针 & 串口打印 A/B 双区磨损统计 */
const nvram_record_t *NVRAM_GetRecord(void);
void NVRAM_PrintInfo(void);

#endif /* __BSP_NVRAM_H__ */
