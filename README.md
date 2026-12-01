<div align="center">

# ⚡ RA6T2 FreeRTOS Auto Battery Swap System

**2026 瑞萨嵌入式竞赛国奖 · RA6T2 + RA2E1 双 MCU 全自动换电控制系统**

[![Award](https://img.shields.io/badge/2026_瑞萨嵌赛-国家级三等奖-gold?style=flat-square)](#)
[![MCU](https://img.shields.io/badge/MCU-Renesas_RA6T2_+_RA2E1-0066CC?style=flat-square)](#)
[![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS_V11.1.0-2EA44F?style=flat-square)](#)
[![Build](https://img.shields.io/badge/ARMCLANG_V6-0_Error_%7C_0_Warning-brightgreen?style=flat-square)](#)
[![CTest](https://img.shields.io/badge/Host_CTest-3%2F3_PASS_(Fault_Injection)-2EA44F?style=flat-square)](#)
[![Footprint](https://img.shields.io/badge/Flash_59.0KB_(11.5%25)-RAM_42.0KB_(65.7%25)-informational?style=flat-square)](#)
[![License](https://img.shields.io/badge/License-MIT-lightgrey?style=flat-square)](#)

[系统架构](#-系统架构) · [实时设计与中断分层](#-freertos-多任务与中断分层) · [核心亮点](#-核心工程亮点) · [快速开始](#-快速开始) · [架构与面试指南](docs/FreeRTOS_架构与面试指南.md)

</div>

---

## ✨ 项目简介

面向无人换电场景，构建一套 **双 MCU 协同 + FreeRTOS 硬实时多任务** 的全自动电池换装系统：

- **RA2E1（BMS 采集节点）**：I2C 驱动 TI **BQ76920** 监控 5 节串联锂电芯，完成电压/NTC 温度/库仑计电流采集、**奇偶分组被动均衡**与 **OCV + 安时积分融合 SOC 估算**，通过自定义校验帧上报主控。
- **RA6T2（主控 + 三轴运控）**：120 MHz ARM Cortex-M33 运行 **FreeRTOS V11.1.0** 6 任务架构，驱动 30+ 状态自动化换电/充电状态机、三轴 42 步进滑台与舵机机械爪，并经 ESP8266 接入 **OneNET MQTT** 云端与串口屏 HMI。

---

## 🧱 系统架构

```mermaid
flowchart TB
    subgraph CLOUD_HMI["交互与云端"]
        CLOUD["OneNET 云平台 (MQTT)<br/>远程换电下发 / 属性上报"]
        HMI["串口屏 (HMI)<br/>电池状态 / 进度 / 触控急停"]
    end

    subgraph RA6T2["RA6T2 主控板 (Cortex-M33 · 120MHz · FreeRTOS V11.1.0)"]
        direction LR
        T_WDT["Task_Watchdog (P5)<br/>EventGroup 心跳监控"]
        T_MOT["Task_Motion (P4 · 5ms)<br/>30+ 状态机 · XY 同步规划"]
        T_BMS["Task_BMS (P3)<br/>ISR 唤醒 · 递归互斥锁"]
        T_HMI["Task_HMI (P2 · 20ms)<br/>按键消抖 · TX 信号量"]
        T_CLI["Task_DebugCLI (P2)<br/>1KB 异步日志 · DWT CPU%"]
        T_CLD["Task_Cloud (P1)<br/>ESP8266 +IPD 重组"]
    end

    subgraph HW["硬实时执行与采集层"]
        GPT["三轴步进 GPT7/8/9<br/>Prio 2 · 16kHz Q15 S曲线"]
        SERVO["舵机机械爪<br/>热复位防跌落夹持"]
        RA2E1["RA2E1 + TI BQ76920<br/>5串采集 · 奇偶均衡 · 融合SOC"]
    end

    CLOUD <-->|"UART4 · ESP8266"| T_CLD
    HMI <-->|"UART3 · CRC16"| T_HMI
    T_HMI & T_CLI & T_CLD -->|"命令队列"| T_MOT
    T_MOT & T_BMS & T_HMI & T_CLD -->|"心跳位"| T_WDT
    T_MOT --> GPT & SERVO
    T_BMS <-->|"UART0 · A5 5A + CRC8"| RA2E1
```

---

## ⚙️ FreeRTOS 多任务与中断分层

### 任务规划（64 KB SRAM 精算：总占用 42.0 KB / 65.7%，余量 ~22.0 KB）

| 任务 | 优先级 | 栈大小 | 触发方式 / IPC | 职责 |
| :--- | :---: | :---: | :--- | :--- |
| `Task_Watchdog` | **5** | 1.0 KB | `EventGroup` 分级心跳 | Motion/BMS/HMI 1.5 s 硬超时停喂触发 NMI 复位；Cloud 15 s 软超时仅重连不误复位机械臂 |
| `Task_Motion` | **4** | 2.0 KB | `vTaskDelayUntil` (5 ms) + 命令队列 | 换电/充电状态机推进，统一消费按键/HMI/CLI/云端指令 |
| `Task_BMS` | **3** | 1.5 KB | ISR 信号量 + 递归互斥锁 | 实时解析 BMS 帧（CRC-8 `0x07` + 50 ms 超时重同步）、电池监测与 20 s 空闲刷新 |
| `Task_HMI` | **2** | 2.0 KB | `vTaskDelayUntil` (20 ms) + TX 信号量 | 物理按键扫描、串口屏触摸与页面同步（零忙等） |
| `Task_DebugCLI` | **2** | 2.5 KB | ISR 行命令队列（平时 0% CPU） | 调试命令交互，队列传副本防竞态，支持 `RTOS`（CPU%/栈水位）与 `NVRAM` 查询 |
| `Task_Cloud` | **1** | 3.0 KB | 事件队列 + `vTaskDelay` | ESP8266/OneNET 非阻塞联网与断线退避重连，绝不阻塞运控 |

### Cortex-M33 中断优先级分层（`BASEPRI = 5`）

| 优先级 | 分层 | 中断源 | 设计意图 |
| :---: | :--- | :--- | :--- |
| **-2** | NMI（不可屏蔽） | WDT 看门狗回调 | 立即关断三轴 GPT 输出 + 写 CRC32 `.noinit` 坐标 + 复位 |
| **2** | **硬实时零抖动层** | 三轴步进 GPT7/8/9（≤ 16 kHz） | 高于 `BASEPRI`，不调 RTOS API、**0 条 FPU 指令**，不受临界区屏蔽 |
| **5** | `BASEPRI` 屏蔽线 | `configMAX_SYSCALL_INTERRUPT_PRIORITY` | FreeRTOS 临界区仅屏蔽优先级 ≥ 5 的中断 |
| **11 / 12** | RTOS 管辖层 | Debug / BMS / HMI / ESP UART | 安全调用 `xSemaphoreGiveFromISR` 唤醒任务 |
| **15** | 内核最低层 | `SysTick` (1 ms) / `PendSV` | 系统节拍与任务上下文切换 |

---

## 🔥 核心工程亮点

- **零 FPU 懒压栈的 Q15 定点 S 曲线 + XY 同步规划**  
  采用严格单调 **256 点 5 次多项式**（`10t³-15t⁴+6t⁵`）Q15 定点 S 曲线表（`0..32768`）与预计算整型限位，`fromelf -c` 反汇编实测 16 kHz `axis_tick()` ISR 内 **0 条 FPU 指令**，消除 Cortex-M33 浮点上下文压栈延迟；`Motor_Axis_MoveXY_Sync()` 按位移比例动态缩放短轴频率实现 XY 同时到位。
- **并发与内存安全加固**  
  ISR 共享字段补齐 `volatile`；32 位 MCU 上读取 64 位步数封装 `Motor_Axis_GetPos()` 短关中断原子快照防高低字撕裂；SPSC 环形队列加入 `__DMB()` 内存屏障；`printf` 采用 **1 KB 异步非阻塞环形缓冲**，高优先级任务微秒级返回。
- **安全看门狗 + CRC32 `.noinit` 热复位自恢复**  
  NMI 看门狗及栈溢出/堆不足钩子先关断电机输出，再将坐标与故障码写入带 IEEE 802.3 CRC32 校验的 `.noinit` NVRAM；热复位后检测 `WDTRF` 立即夹持机械爪防电池跌落，并自动恢复三轴坐标。
- **双 MCU BMS 均衡与融合 SOC**  
  RA2E1 + BQ76920 采用**奇偶分组被动均衡**（避免相邻引线双倍热耗散与检测盲区），`bms_soc.c` 融合库仑计安时积分与静置 OCV 校准，兼顾动态抗压降与长期无漂移。
- **主机侧 CMake/CTest 故障注入回归套件（`tests/`）**  
  对生产 C 源码直接构建离线单元测试（`/W4 /WX` 零警告 3/3 PASS）：覆盖 **A/B 乒乓 NVRAM 1,000 次写入磨损均衡与迁移中途掉电/半写注入 + NMI 故障快照 CRC32 往返**、**128 种 BMS 故障组合 FET 安全不变量穷举 + OCV/安时融合 SOC 换电重置**，以及 **双板多项式 CRC-8 (`0x07`) 比特翻转 / `0xA5 0xA5 0x5A` 重同步 / 256 点 Q15 S 曲线 9 组行程仿真**。
- **可观测的运行态诊断**  
  复用 `DWT->CYCCNT` 硬件周期计数器实现 FreeRTOS 运行态统计，串口输入 `RTOS` 即可实时查看各任务 **CPU 占用率 %、栈高水位、堆最低余量与日志丢包计数**。

---

## 🚀 快速开始

### 1. 编译与烧录
1. 将仓库放在**纯英文路径**下，用 **Keil MDK (ARMCLANG V6)** 打开 `RA6T2_project/RA6T2_Project.uvprojx`（直接编译即为 **0 Error, 0 Warning**）。
2. 如需联网，在 `RA6T2_project/src/network/onenet_config.h` 中填入你的 OneNET 参数与 WiFi 账号密码（仓库默认已脱敏为占位符）。
3. 使用 J-Link 烧录 RA2E1 BMS 板与 RA6T2 主控板，连接调试串口（UART9, `115200 8N1`）。

### 2. 常用串口调试指令

| 指令 | 说明 |
| :--- | :--- |
| `RUN` / `STOP` / `CHARGE` | 启动自动换电 / 急停 / 启动自动充电 |
| `X MOVE 1000` / `Y FREQ8000` | 单轴相对移动 / 调频（支持 `X/Y/Z` 与 `ALL`） |
| `BMS` / `BCHK` / `BEST` | 请求 BMS 数据 / 扫描低电电芯 / 评估最优电池 |
| `CONN` / `ATX <AT>` | 手动重连 OneNET / 透传调试 ESP8266 AT 指令 |
| `RTOS` / `STATS` | 查看各任务状态、**CPU%**、栈高水位、堆余量与日志丢包数 |
| `NVRAM` | 查看 `.noinit` + CRC32 持久化坐标、累计换电与故障计数 |

### 3. 运行主机侧 CMake/CTest 故障注入测试
```bash
cmake -S tests -B tests/build
cmake --build tests/build --config Release
ctest --test-dir tests/build -C Release --output-on-failure -V
```

<details>
<summary>📂 点击展开完整仓库目录结构</summary>

```text
ra6t2-freertos-battery-swap/
├── RA6T2_project/
│   ├── src/
│   │   ├── rtos/              # FreeRTOSConfig.h & app_rtos.c/h (6 任务 / IPC / DWT CPU%)
│   │   ├── bsp_automation/    # 30+ 状态自动换电 & 自动充电状态机
│   │   ├── motor_axis/        # 256 点 Q15 定点 S 曲线 / XY 同步规划 / 64 位原子位置
│   │   ├── servo/             # 舵机机械爪（异常热复位零毛刺初始夹持）
│   │   ├── bms_uart/          # BMS 帧协议 (CRC-8 0x07 / ISR 信号量 / 递归互斥锁快照)
│   │   ├── battery_monitor/   # 电池周期监测
│   │   ├── network/           # ESP8266 (+IPD 分片重组) & OneNET MQTT
│   │   ├── screen_uart/       # 串口屏驱动 (TX 信号量零忙等 / 100ms 触控轮询)
│   │   ├── hmi_manager/       # 页面与步骤状态管理
│   │   ├── debug_uart/        # 1 KB 异步日志 + SPSC 环形队列 + 行队列 CLI
│   │   ├── wdt/               # NMI 看门狗 + A/B 乒乓 CRC32 .bss.noinit NVRAM
│   │   └── hal_entry.c        # 安全启动顺序 & RTOS 启动入口
│   ├── third_party/FreeRTOS-Kernel/   # FreeRTOS Kernel V11.1.0 (ARM_CM33_NTZ + heap_4)
│   ├── ra_gen/ & ra_cfg/      # Renesas FSP 配置与生成代码
│   └── RA6T2_Project.uvprojx  # Keil MDK 工程
├── ra2e1/                     # RA2E1 BMS 源码 (BQ76920 + 布尔安全不变量 + 奇偶均衡 + 融合 SOC)
├── tests/                     # 主机侧 CMake/CTest 单元测试与掉电/协议故障注入套件
├── docs/                      # 完整架构速查与面试指南
└── hardware/                  # BQ76920 BMS PCB (嘉立创 EDA)
```

</details>

---

## 📖 延伸文档与开源协议

- 详细架构拆解与设计说明：[docs/FreeRTOS_架构与面试指南.md](docs/FreeRTOS_架构与面试指南.md)
- 本项目基于 [MIT License](LICENSE) 开源。
