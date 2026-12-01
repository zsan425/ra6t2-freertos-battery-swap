# RA6T2 自动换电系统（FreeRTOS 版）快速上手与面试指南

> **适用版本**：FreeRTOS Kernel V11.1.0 重构优化版（Keil MDK / ARMCLANG V6.24，**0 Error, 0 Warning**）  
> **目标芯片**：Renesas RA6T2（ARM Cortex-M33, 120 MHz, 512 KB Flash, 64 KB SRAM）+ RA2E1（BMS 采集板）

---

## 一、5 分钟快速熟悉最新改动

### 1.1 系统多任务与 IPC 总览

```mermaid
flowchart LR
    subgraph ISR["中断层 (硬件事件)"]
        GPT["三轴步进 GPT7/8/9\n(优先级 2 · 零抖动)"]
        WDT["NMI 看门狗\n(优先级 -2 · 不可屏蔽)"]
        U3["BMS UART0 RX\n(优先级 12)"]
        U9["Debug UART9 RX\n(优先级 11)"]
        US["HMI UART3 TX\n(优先级 12)"]
    end

    subgraph RTOS["FreeRTOS 任务层 (BASEPRI 屏蔽线 = 5)"]
        T_WDT["Task_Watchdog\nPrio 5 · 1KB"]
        T_MOT["Task_Motion\nPrio 4 · 2KB · 5ms"]
        T_BMS["Task_BMS\nPrio 3 · 1.5KB"]
        T_HMI["Task_HMI\nPrio 2 · 2KB · 20ms"]
        T_CLI["Task_DebugCLI\nPrio 2 · 2.5KB"]
        T_CLD["Task_Cloud\nPrio 1 · 3KB · 20ms"]
    end

    U3 -->|"g_bms_rx_sem"| T_BMS
    U9 -->|"s_debug_cmd_queue"| T_CLI
    US -->|"s_screen_tx_sem"| T_HMI

    T_HMI -->|"g_motion_cmd_queue"| T_MOT
    T_CLI -->|"g_motion_cmd_queue"| T_MOT
    T_CLD -->|"g_motion_cmd_queue"| T_MOT

    T_MOT -->|"g_hmi_event_queue"| T_HMI
    T_MOT -->|"g_cloud_event_queue"| T_CLD
    T_CLI -->|"g_cloud_event_queue"| T_CLD

    T_MOT & T_BMS & T_HMI & T_CLD -->|"g_wdt_event_group"| T_WDT
    T_WDT -->|"全部存活才喂狗"| WDT
```

### 1.2 改动文件速查表（按阅读顺序）

| 顺序 | 文件 | 你需要记住的核心改动 |
| :---: | :--- | :--- |
| 1 | `RA6T2_project/src/rtos/FreeRTOSConfig.h` | 内核总配置：120MHz / 1kHz tick / 28KB `heap_4` / `FPU=1` / `SECURE_ONLY=1` / `BASEPRI=5` / 栈溢出检测级别 2 / DWT 运行态 CPU% 统计 |
| 2 | `RA6T2_project/src/rtos/app_rtos.h` & `.c` | 6 个任务主体、4 个队列（含 CLI 行副本队列）、3 个互斥锁、2 个二值信号量、1 个分级看门狗事件组、安全急停钩子、`RTOS_PrintStats()` 诊断打印 |
| 3 | `RA6T2_project/src/hal_entry.c` | 移除裸机 `SysTick_Handler` 和 `while(1)`；保持上电安全顺序（WDT→舵机防跌落→外设→热复位坐标恢复），最后调 `RTOS_InitAndStart()` |
| 4 | `RA6T2_project/ra_gen/hal_data.c` | **中断优先级重排**：三轴 GPT7/8/9 从 `12 → 2`（硬实时零抖动）；ESP UART TXI 从 `0 → 12`（修复优先级倒挂） |
| 5 | `RA6T2_project/src/motor_axis/bsp_motor_axis.h/.c` | ISR 修改的字段全加 `volatile`，新增 `Motor_Axis_GetPos()` 短临界区原子读取 64 位 `pos_steps` 防撕裂 |
| 6 | `RA6T2_project/src/debug_uart/Circular_Queue.h/.c` | `head`/`tail` 加 `volatile` + `__DMB()` 内存屏障，保证 SPSC（单生产者 ISR → 单消费者任务）无锁安全 |
| 7 | `RA6T2_project/src/screen_uart/bsp_screen_uart.c` | 干掉 `for(i=0;i<20000;i++)` 忙等，改为 `s_screen_tx_sem` 信号量等待 + `RTOS_DelayMs(2)` |
| 8 | `RA6T2_project/src/debug_uart/bsp_debug_uart.c` | `printf` 加递归互斥锁防日志交错；ISR 行队列唤醒 CLI（防单缓冲竞态）；新增 `RTOS` / `STATS` 实时诊断命令 |
| 9 | `RA6T2_project/src/network/esp8266.c` & `onenet.c` | AT 延时改为 `vTaskDelay` 让出 CPU；云端下发换电指令通过 `RTOS_SendMotionCmd()` 投递 |
| 10 | `RA6T2_project/ra_cfg/fsp_cfg/bsp/bsp_cfg.h` | 主栈 `BSP_CFG_STACK_MAIN_BYTES` 从 `0x4000`（16 KB）缩减为 `0x1000`（4 KB），释放 12 KB RAM 给 FreeRTOS 堆 |
| 11 | `RA6T2_project/src/motor_axis/bsp_motor_axis.c` | **Q15 定点 S 曲线查表 + XY 同步加减速规划**：消除 16 kHz GPT 中断内全部浮点指令（零 FPU 懒压栈），XY 两轴按位移比缩放频率同时到位 |
| 12 | `RA6T2_project/src/debug_uart/bsp_debug_uart.c` | **1 KB 异步非阻塞日志缓冲**：RTOS 运行后 `printf` 微秒级入队并由 TX_COMPLETE 中断链式发送，绝不阻塞高优先级任务；新增 `NVRAM` 命令 |
| 13 | `RA6T2_project/src/wdt/bsp_nvram.h/.c` | **CRC32 校验 `.noinit` 持久化记录**：热复位坐标恢复防随机 SRAM 误判，同时记录累计换电次数、故障次数与故障码（WDT/栈溢出/堆不足/Assert） |
| 14 | `ra2e1/bms_soc.h/.c` | **OCV 静置校准 + BQ76920 安时积分互补融合 SOC 估算器**：带载防电压骤降跳变，静置 30s 自动向 OCV 收敛消除积分漂移 |

### 1.3 实测资源占用与关键数字（面试背熟这几个数！）

| 指标 | 数值 | 说明 |
| :--- | :--- | :--- |
| **Flash 占用** | **60,380 B（59.0 KB / 512 KB，11.5%）** | Code=50,784 B, RO-data=9,228 B, RW-data=368 B |
| **RAM 占用** | **43,024 B（42.0 KB / 64 KB，65.7%）** | 含 28 KB `heap_4` + 4 KB MSP + 4 KB C 堆 + 580 B `.bss.noinit`，余量 ~22.0 KB |
| **任务数量** | **6 个业务任务 + Idle + Timer** | 总任务栈约 13.8 KB，28 KB 堆余量约 11 KB |
| **硬实时频率** | **最高 16 kHz GPT 步进中断** | 优先级 2，高于 `configMAX_SYSCALL_INTERRUPT_PRIORITY (5)` |
| **运动调度周期** | **5 ms 固定周期**（`vTaskDelayUntil`） | 30+ 状态换电状态机 + 充电状态机 |
| **编译结果** | **0 Error(s), 0 Warning(s)** | ARMCLANG V6.24，开启 `-Wall -Wextra -Wconversion` |

### 1.4 串口实时诊断命令（上板调试/现场演示用）

调试串口（UART9, 115200）发送 `RTOS` 或 `STATS`，即可输出：
- 系统运行时间（`tick` ms）
- FreeRTOS 堆当前余量 & 历史最低余量（`xPortGetMinimumEverFreeHeapSize`）
- 每个任务的 **状态（X/R/B/S）、优先级、实时 CPU 占用率 %（基于 DWT 周期计数器）、栈剩余高水位线（words / bytes）**

---

## 二、中断优先级分层模型（面试画图必杀技）

Cortex-M33（RA6T2 为 4-bit 优先级，0 最高，15 最低）：

```
优先级 -2   [NMI]       WDT 超时回调 wdt_callback() —— 关三轴 GPT 输出 + 写 .noinit 坐标 + 复位（永不被屏蔽）
--------------------------------------------------------------------------------
优先级  2   [硬实时层]  X/Y/Z 步进脉冲 GPT7/8/9 (最高 16 kHz) —— 不调 FreeRTOS API，不受临界区屏蔽，零抖动
--------------------------------------------------------------------------------
=========  configMAX_SYSCALL_INTERRUPT_PRIORITY = 5 (BASEPRI 屏蔽线)  =========
--------------------------------------------------------------------------------
优先级 11   [RTOS管辖]  Debug UART9 RXI —— 收齐一行后 xSemaphoreGiveFromISR 唤醒 Task_DebugCLI
优先级 12   [RTOS管辖]  BMS UART0 / Screen UART3 / ESP UART4 —— 安全调用 FromISR 信号量
优先级 15   [内核最低]  SysTick_Handler (1ms) / PendSV_Handler —— 上下文切换
```

---

## 三、简历写法模板（直接复制微调）

> **全自动电池换电控制系统（2026 瑞萨嵌入式竞赛 国家级三等奖）**  
> **平台与技术栈**：Renesas RA6T2 (Cortex-M33, 120MHz) + RA2E1 / TI BQ76920 / FreeRTOS V11 / Keil MDK / OneNET MQTT
> - **FreeRTOS 多任务与并发架构**：将裸机超循环重构为 6 任务实时架构（Watchdog / Motion / BMS / HMI / DebugCLI / Cloud）；通过命令/事件队列解耦跨任务交互、递归互斥锁保护多任务串口与 BMS 快照、二值信号量/行队列实现 ISR 零轮询唤醒；为 SPSC 环形队列与 64 位步进位置补充 `volatile`、`__DMB()` 内存屏障及原子快照读取。在 64 KB SRAM 约束下完成堆栈预算（总 RAM 占用 42.0 KB / 65.7%，Flash 59.0 KB / 11.5%）。
> - **硬实时运动控制与中断分层**：基于 256 点严格单调 Q15 5 次多项式 S 曲线查表实现三轴步进电机平滑加减速（最高 16 kHz GPT 中断），利用 Cortex-M33 `BASEPRI` 将步进中断置于 `configMAX_SYSCALL_INTERRUPT_PRIORITY`（5）之上，经 `fromelf -c` 反汇编确认 ISR 内 0 条 FPU 指令，消除 RTOS 临界区与 ESP8266 联网重连对运动时序的抖动。
> - **分级看门狗与断电/复位容错**：利用 `EventGroup` 分级监控任务心跳（Motion/BMS/HMI 1.5 s 硬超时停喂触发 NMI 不可屏蔽中断，Cloud 15 s 软超时仅重启联网不误复位机械臂）；在 NMI 回调与栈溢出钩子中立即关断三轴 GPT 输出、将绝对步数写入 `.bss.noinit` 独立快照并合并进 A/B 乒乓 CRC32 存储引擎，热复位后自动恢复坐标并保持机械爪夹持防电池跌落。
> - **双 MCU BMS 与云端诊断**：RA2E1 驱动 BQ76920 完成 5 节电芯电压/NTC 温度采集、奇偶分组被动均衡及 OCV/安时融合 SOC 估算，双板采用 `A5 5A + CMD + LEN + DATA + CRC8(0x07)` 协议与 50 ms 超时重同步通信；重构 ESP8266 `+IPD` 分片重组状态机接入 OneNET MQTT；基于 `DWT->CYCCNT` 接入 FreeRTOS 运行态统计，支持串口 `RTOS` 命令实时查看各任务 CPU% 与栈高水位。

---

## 四、高频面试 10 问（直接背答题框架）

### Q1：为什么原来裸机能拿国奖，后来还要重构上 FreeRTOS？
- **答**：裸机超循环在功能叠加后暴露出 3 个典型问题：① ESP8266 断网重连、串口屏连续刷 VP 帧、大量 `printf` 会拉长单轮循环周期，影响按键/急停响应；② 为了防 WDT 误复位，被迫在 `_write()` 和 `esp_delay_ms()` 里到处喂狗，导致某个模块真卡死时看门狗反而失效；③ 缺乏运行态可观测性（不知道栈用了多少、CPU 耗在哪）。上 FreeRTOS 后按实时性分为 6 个任务，网络放在最低优先级（Prio 1），运动控制 5 ms 固定周期（Prio 4），看门狗改为 `EventGroup` 多任务心跳监督（Prio 5），彻底解耦。

### Q2：FreeRTOS 下看门狗怎么设计才不会“假活”，又不会被网络抖动误复位？
- **答**：绝不能单独建一个高优先级任务无脑喂狗，也不能在各个驱动里随处喂狗。我用 `EventGroup` 给 `Motion`、`BMS`、`HMI`、`Cloud` 分配 4 个心跳位，并做**故障域分级**：`Motion`/`BMS`/`HMI` 三个硬实时任务 1.5 s 内必须全员上报心跳才喂硬件 WDT，任一死锁即停喂触发 NMI 保存坐标并安全复位；而 `Cloud` 走 15 s 软超时监控，超时仅发事件重启 ESP8266 联网，绝不因断网误复位正在夹持电池的机械臂。

### Q3：16 kHz 步进电机中断和 FreeRTOS 调度冲突吗？怎么保证不丢步？
- **答**：利用 ARM Cortex-M33 的 `BASEPRI` 机制做中断分层。`configMAX_SYSCALL_INTERRUPT_PRIORITY` 设为 `5`，三轴步进 GPT7/8/9 中断优先级设为 `2`（高于 5），且 `axis_tick()` 内**绝不调用任何 FreeRTOS API**。这样 FreeRTOS 进入临界区（`taskENTER_CRITICAL` 只屏蔽优先级 ≥ 5 的中断）时，步进脉冲中断依然能立即抢占，实现零抖动；而需要 `xSemaphoreGiveFromISR` 唤醒任务的 UART 中断放在优先级 11/12，受 RTOS 安全管辖。

### Q4：在 32 位 MCU 上，任务和 ISR 共享 `int64_t pos_steps` 有什么坑？怎么解决的？
- **答**：两个坑：① 编译器 `-Os` 优化可能把变量缓存在寄存器里，看不到 ISR 的修改 → 必须加 `volatile`；② 32 位 ARM 读取 64 位整数需要两条 32 位加载指令（`LDR`/`LDRD`），中间若被优先级 2 的 GPT 中断打断并进位，会读到**高低 32 位撕裂的脏值** → 封装了 `Motor_Axis_GetPos()`，用 `__get_PRIMASK()` / `__disable_irq()` 做几条指令的极短关中断快照（注意不用 `taskENTER_CRITICAL()`，因为 `BASEPRI=5` 拦不住优先级 2 的 GPT 中断！）。

### Q5：你的环形队列（`Circular_Queue`）在多任务/中断下安全吗？
- **答**：它是典型的 SPSC（单生产者 UART RX ISR → 单消费者任务）模型。在补上 `volatile` 修饰 `head`/`tail` 以及在写数据后、更新 `tail` 前插入 `__DMB()` 内存屏障后，无需关中断即可保证无锁安全（数据一定先于尾指针发布对消费者可见）。如果是多生产者场景，则必须加互斥锁或改用 FreeRTOS `Queue`/`StreamBuffer`。

### Q6：为什么 `g_bms_mutex` 和 `g_printf_mutex` 用递归互斥锁（Recursive Mutex）而不是普通互斥锁？
- **答**：以 `g_bms_mutex` 为例：`Task_BMS` 在处理周期监测时先持锁，内部调用 `BATMON_Process()` → `uart3_request_data()` → `uart3_send_frame()`，而 `uart3_send_frame()` 本身也可能被 `Task_Motion` 或 `Task_DebugCLI` 直接调用，因此内部也要加锁。如果用普通互斥锁，同一任务重入会直接**自死锁**；改用递归互斥锁（支持优先级继承 + 嵌套计数）既防跨任务并发冲突，又防同任务重入死锁。

### Q7：RA6T2 只有 64 KB SRAM，FreeRTOS 内存怎么规划的？如何防栈溢出？
- **答**：① 启动后主栈 MSP 只服务于复位初始化和中断嵌套，把 `BSP_CFG_STACK_MAIN_BYTES` 从裸机时的 `0x4000`（16 KB）缩到 `0x1000`（4 KB）；② 分配 28 KB `heap_4`（支持相邻空闲块合并，防碎片），总 RAM 占用 40.3 KB（63%），留 23 KB 余量；③ 开启 `configCHECK_FOR_STACK_OVERFLOW = 2`（检测栈底 16 字节魔数）和 `configUSE_MALLOC_FAILED_HOOK = 1`，触发钩子时先关断三轴 GPT 输出再停机；④ 通过串口 `RTOS` 命令实时查看 `uxTaskGetStackHighWaterMark()` 实测高水位线来精细裁剪栈大小。

### Q8：为什么把 `Task_DebugCLI`、`Task_BMS`、`bsp_screen_uart` 改成信号量唤醒而不是轮询？
- **答**：轮询会造成无意义的 CPU 空转和响应延迟。改造后：`Task_DebugCLI` 平时阻塞在 `s_debug_cmd_queue` 行命令队列上（CPU 占用 0%），UART9 ISR 收齐 `\r\n` 后将行副本入队唤醒（同时消除单缓冲覆写竞态）；`Task_BMS` 收到字节立刻被 `g_bms_rx_sem` 唤醒解析帧；串口屏发送干掉了原来 `for(i=0;i<20000;i++)` 空转，改用 `s_screen_tx_sem` + `RTOS_DelayMs(2)`，把 CPU 时间完全释放给其他任务。

### Q9：你的 DWT 运行态统计（CPU%）是怎么实现的？有什么注意事项？
- **答**：利用 Cortex-M33 内核自带的 `DWT->CYCCNT` 硬件周期计数器（120 MHz），无需额外占用硬件定时器。在 `RTOS_GetRunTimeCounter()` 中返回 `DWT->CYCCNT >> 10`（约 117.19 kHz，分辨率 ~8.5 us，32 位溢出周期拉长到约 10.2 小时，避免 120 MHz 原频 35.8 秒就溢出导致统计跳变），再由 `uxTaskGetSystemState()` 计算各任务占比。

### Q10：如果让你把这套系统做到真正的工业量产级，下一步还会改进什么？
- **答**（主动展示架构视野）：① **运动闭环**：目前三轴是开环步进+软限位，量产应加光电回零开关和编码器/堵转检测（如 TMC2209 StallGuard）防止机械卡阻丢步；② **静态内存分配**：将关键任务与队列改为 `xTaskCreateStatic` / `xQueueCreateStatic`（`configSUPPORT_STATIC_ALLOCATION = 1`），消除运行期堆分配不确定性；③ **安全与 OTA**：引入 MCUboot 双区 Bootloader 支持远程升级，给 OneNET MQTT 升级 TLS 加密通信；④ **DMA 日志与掉电落盘**：将 1 KB 异步日志的中断链式发送进一步升级为 DMA 搬运，并将 `bsp_nvram` 后端挂接至片内 16 KB Data Flash（`r_flash_hp`）实现完全掉电不丢。


---

## 五、RA6T2 Flash 与 RAM 内存段速查（结合 `fsp.scat`）

### 5.1 Flash（ROM，掉电不丢，起始地址 `0x00000000`，512 KB）

| 段名（ELF / `.scat`） | Keil 统计项 | 存放内容 | 上电/复位行为 |
| :--- | :--- | :--- | :--- |
| **`.fixed_vectors` / `.application_vectors`** | `RO-data` | 中断向量表（初始 MSP、`Reset_Handler`、`NMI`/`SVC`/`PendSV`/`SysTick` 及外设 IRQ） | 芯片复位后直接从 `0x00000000` 取 MSP 和 `Reset_Handler` |
| **`.text`** | `Code` | 所有函数的编译后机器码指令 | CPU 直接从 Flash 取指执行（XIP） |
| **`.rodata` / `.constdata`** | `RO-data` | `const` 常量、字符串字面量、你的 `s_curve_q15[256]` 查表 | 只读，不占 RAM |
| **`.data` 初始值镜像（Load Region）** | `RW-data`（同时占 Flash 和 RAM） | 有非零初值的全局变量（如 `int x = 5;`）的初始值备份 | 复位时由 C 启动代码 `__main` 从 Flash 拷贝到 RAM 的 `DATA` 区 |
| **Data Flash (`0x08000000`, 16 KB)** | 独立区 | 掉电持久化参数区（支持 `bsp_nvram.c` 通过 `r_flash_hp` 挂接 A/B 乒乓存储） | 掉电永久保存，按 64 B 块擦除 |

### 5.2 RAM（SRAM，掉电丢失，起始地址 `0x20000000`，64 KB）

| 段名（ELF / `.scat`） | Keil 统计项 | 存放内容 | 复位时 `__main` 是否清零？ |
| :--- | :--- | :--- | :---: |
| **`DATA` (`.data`)** | `RW-data` | 有非零初值的全局/静态变量 | **会**（从 Flash 初始镜像重新覆盖） |
| **`BSS` (`.bss`)** | `ZI-data` | 未初始化或初值为 0 的全局/静态变量（含 FreeRTOS 28 KB `ucHeap`、1 KB 异步日志缓冲） | **会**（全部清零 `0x00`） |
| **`NOINIT` (`.bss.noinit`, `UNINIT`)** | `ZI-data` | 你的 `s_noinit_banks`（A/B 双区 512 B）与 `s_nmi_snap`（NMI 独立快照） | **不会！**（热复位保留 SRAM 原值；冷上电为随机值，靠魔数 + CRC32 甄别） |
| **`ARM_LIB_HEAP` (`.bss.heap`)** | `ZI-data` | C 标准库 `malloc`/`free` 堆（4 KB，供 `MqttKit.c` 等使用） | 不会（由分配器管理） |
| **`STACK` (`.bss.stack`)** | `ZI-data` | 主栈 MSP（4 KB，仅服务启动初始化与中断嵌套；任务栈在 FreeRTOS `ucHeap` 中） | 不会（硬件 SP 指向栈顶向下生长） |

> **常用分析命令速记**：
> - 看内存分布：直接打开 `Listings/RA6T2_LED.map` 搜索 `Execution Region`
> - 查 ELF（`.axf`）符号表：`fromelf -s RA6T2_LED.axf`（GCC 对应 `arm-none-eabi-nm` / `readelf -s`）
> - 反汇编查指令：`fromelf -c RA6T2_LED.axf > dis.txt`（GCC 对应 `arm-none-eabi-objdump -d`）

---

## 六、面试王炸排错故事（STAR 模板，直接背熟）

### 故事 1：`.noinit` 热复位坐标恢复失效 —— 揪出 AC6 链接段“幻觉”（最推荐！）

> **面试官问：“你在项目里遇到过最印象深刻的底层 Bug 是什么？怎么定位解决的？”**

- **S（背景）**：换电系统设计了 NMI 看门狗热复位保护——复位前将三轴当前步数和魔数写入 `.noinit` 段，重启后检测到 `WDTRF` 标志自动恢复坐标，避免机械臂带电池重新回零。
- **T（问题现象）**：最初按常见的 GCC 写法写了 `__attribute__((section(".noinit")))`。正常功能跑通时测不出来，但在做**异常边界测试**（故意注入死循环触发 WDT 复位）时，发现重启后 `g_wdt_magic` 每次都是 `0`，坐标恢复逻辑根本没触发。
- **A（定位过程）**：
  1. 先查硬件复位状态寄存器 `RSTSR1.WDTRF`，确认确实发生了 WDT 热复位且 NMI 回调已执行（舵机已触发防跌落夹持）；
  2. 怀疑数据在复位后的 C 运行时启动阶段被清零了，于是用 **`fromelf -s` 查 `.axf`（ELF）符号表**，并核对链接器生成的 **`.map` 文件和分散加载脚本 `fsp.scat`**；
  3. 找到根因：Renesas FSP 的 `fsp.scat` 中，`Execution Region NOINIT (UNINIT)` 只匹配 **`*(.bss.noinit)`**（ARMCLANG AC6 规定未初始化段必须带 `.bss.` 前缀）；而 `section(".noinit")` 未带前缀，被兜底规则 `.ANY(+RW)` 误放进了普通 **`DATA` 段**，导致每次热复位都被 `__main` 启动代码重新初始化清零！
- **R（解决与升级）**：
  - 全部改用 FSP 官方宏 `BSP_PLACE_IN_SECTION(BSP_SECTION_NOINIT)`（展开为 `.bss.noinit`），重编后在 `.map` 中实测确认落在 `Execution Region NOINIT (UNINIT)`；
  - 进一步把单变量升级为 **NMI 独立无锁快照（`__DMB()` + IEEE 802.3 CRC32）+ 启动单线程合并进 A/B 乒乓防磨损存储引擎**，同时消除了冷上电随机噪声误恢复和 NMI 重入竞态。

### 故事 2：16 kHz 步进中断“假去浮点” —— 反汇编揪出子函数隐藏 FPU 压栈

- **S/T**：为消除 16 kHz GPT 中断的 Cortex-M33 FPU 惰性压栈（72 B），将 S 曲线表量化为 Q15 定点数后，在 `axis_tick()` 函数体内确认已无浮点。
- **A**：用 **`fromelf -c`** 对 `.axf` 做完整调用链反汇编审查时发现，`axis_tick()` 末尾调用的 `Motor_Axis_IsAtLimit()` → `mm_to_steps()` 里仍然藏着 `float` 乘除，依然会在中断里触发硬件 FPU 惰性压栈！
- **R**：在 `Motor_Axis_Init()` 中预先算出整型 `max_steps_limit`，让 `Motor_Axis_IsAtLimit()` 改为纯整型比较；再次 `fromelf -c` 反汇编验证，`axis_tick` 与 `Motor_Axis_IsAtLimit` 均实现 **0 条 FPU 指令**，彻底做到硬实时零抖动。
