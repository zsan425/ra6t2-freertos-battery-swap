#include "bsp_wdt.h"
#include "bsp_nvram.h"
#include "motor_axis/bsp_motor_axis.h"

/* noinit：使用 FSP 官方 BSP_SECTION_NOINIT (.bss.noinit)，确保 AC6 放入 UNINIT 段、热复位不被清零 */
uint32_t g_saved_x_steps BSP_PLACE_IN_SECTION(BSP_SECTION_NOINIT);
uint32_t g_saved_y_steps BSP_PLACE_IN_SECTION(BSP_SECTION_NOINIT);
uint32_t g_saved_z_steps BSP_PLACE_IN_SECTION(BSP_SECTION_NOINIT);
uint32_t g_wdt_magic     BSP_PLACE_IN_SECTION(BSP_SECTION_NOINIT);



void WDT_Init(void)
{
    R_DEBUG->DBGSTOPCR_b.DBGSTOP_WDT = 0;
    R_WDT_Open(&g_wdt0_ctrl, &g_wdt0_cfg);
    R_WDT_Refresh(&g_wdt0_ctrl);
}

void WDT_Feed(void)
{
    R_WDT_Refresh(&g_wdt0_ctrl);
}

/* NMI 回调：WDT 超时前最后一刻执行 */
void wdt_callback(wdt_callback_args_t *p_args)
{
    (void)p_args;

    /* 立即停止所有轴输出 */
    R_GPT_OutputDisable((timer_ctrl_t *)g_axis_x.p_ctrl, GPT_IO_PIN_GTIOCB);
    R_GPT_OutputDisable((timer_ctrl_t *)g_axis_y.p_ctrl, GPT_IO_PIN_GTIOCB);
    R_GPT_OutputDisable((timer_ctrl_t *)g_axis_z.p_ctrl, GPT_IO_PIN_GTIOCB);

    /* 保存步数（同时写入带 CRC32 校验的 NVRAM 记录） */
    g_saved_x_steps = (uint32_t)g_axis_x.pos_steps;
    g_saved_y_steps = (uint32_t)g_axis_y.pos_steps;
    g_saved_z_steps = (uint32_t)g_axis_z.pos_steps;
    g_wdt_magic     = WDT_MAGIC;
    NVRAM_SaveOnFault((int32_t)g_axis_x.pos_steps,
                      (int32_t)g_axis_y.pos_steps,
                      (int32_t)g_axis_z.pos_steps,
                      1U);

    /* WDT 超时 → 保存现场后立即复位，保证真卡死能救回来 */
    NVIC_SystemReset();
}