# OpenIMU STM32H5 集成移植指南（STM32H5_PortGuide）

本文档描述将 **OpenIMU BNO086 协议驱动（libOpenIMU）** 集成到 STM32H5（Cortex-M33，本工程 STM32H563）工程中的完整步骤。**参考实现**为 `Core/UserSrc/libOpenIMU_portable.c` / `libOpenIMU_portable.h`（DHCap 工程的 STM32H5 移植层）。

---

## 1. 概述

- **libOpenIMU** 是 OpenIMU BNO086 模组（USART6，3 Mbps）的协议驱动，纯 C 编写、**不含平台相关代码**，平台能力经函数指针结构体 **`libOpenIMU_IO`** 注入。
- 运行状态 `libOpenIMU_TypeDef` 实例由**移植层**持有，通过 `libOpenIMU_Init( io, inst, uploadFormat, IMU_rawType, targetBaud )` 传入。
- 本工程 STM32H5 移植层位于 `Core/UserSrc/libOpenIMU_portable.c`，是移植到其它 STM32H5 工程的**直接参考模板**。

### 目录结构

| 文件 | 作用 | 平台相关？ |
|------|------|-----------|
| `libOpenIMU/include/libopenimu.h` | 公共头：`libOpenIMU_Frame`、`XFPK_Type`、`IMU_rawType`、`libOpenIMU_State`、`libOpenIMU_IO`、`libOpenIMU_TypeDef`、API | 否 |
| `libOpenIMU/src/libopenimu.c` | 协议逻辑：初始化状态机（含波特率探测/目标波特率配置）、AT 指令、帧解析、超时重试 | **否（纯算法）** |
| `Core/UserInc/libOpenIMU_portable.h` | 移植层接口（Init/Poll/GetFrame/读取接口） | 是 |
| `Core/UserSrc/libOpenIMU_portable.c` | 移植层实现：实例化 `libOpenIMU_IO` + 状态，实现平台函数与开机时序 | 是 |
| `Core/UserSrc/libOpenIMU_errorDetector.c` | 上层异常检测（可选，业务层） | 是 |
| `cmake/openimu/CMakeLists.txt` | 把子模块编成静态库 `openimu`（子模块不带 CMakeLists） | 是 |

---

## 2. 平台抽象接口（libOpenIMU_IO）

**必须**实现：时间（`getTickMs`/`getUs`/`delayMs`）与串口（`rxAvailable`/`read`/`write`）；**可选**：`setBaudrate`、`powerOn`/`powerOff`、`bootInitDelayMs`、`getXfpkType`。

| 成员 | 语义要求 | STM32H5 参考实现（`libOpenIMU_portable.c`） |
|------|----------|----------------------------------------------|
| `getTickMs` | 毫秒计数，支持 32 位回绕 | `HAL_GetTick()` |
| `getUs` | **64 位单调递增微秒数（自开机起累计）**；用于稳态 3 ms 帧等待窗口与应答突发（包边界）判定 | `user_tmr_get_us()`（TIM5 1 MHz + 64 位溢出基准） |
| `delayMs` | 忙等延时，基于 `getTickMs` 计时 | `libOpenIMU_Portable_DelayMs`（tick 差值忙等） |
| `rxAvailable` | 接收缓冲可读字节数 | `uart_manager_rx_available(UART_MANAGER_UART6)` |
| `read` | 从接收缓冲读取，返回实际字节数 | `uart_manager_read(UART_MANAGER_UART6, ...)` |
| `write` | 发送 len 字节 | `uart_manager_send_blocking(...)`（见 §4） |
| `setBaudrate` | 主机串口波特率切换；为 NULL 时跳过探测 | `uart_manager_set_baud(...)` + 排空 RX |
| `powerOn`/`powerOff` | 模组电源控制（可选） | 74HC595 GLV 通道 `user_hc595_glvCtl_imu_power_on/off()`（IMU_PWR_EN，**低电平通电**） |
| `bootInitDelayMs` | 上电等待模组初始化（默认 300；本工程 500） | 初始化器填 `LIBOPENIMU_BOOT_INIT_DELAY_MS` |
| `getXfpkType` | 算法滤波类型查询（预留；不决定姿态 token，token 由调用方在 `raw_type` 显式指定） | 按 `user_deviceConfig` 的 `algFilterType`：`XFPK_Base`→Base，否则 Additional |

> ⚠️ `getUs()` 返回 **64 位单调递增微秒数**（uint64_t，自开机起累计，回绕周期约 58.4 万年）；库内经过时间直接相减，不再需要回绕修正。

---

## 3. 集成步骤

### 3.1 添加子模块与 CMake 目标

```bash
git submodule add <libOpenIMU 仓库> third_party/libOpenIMU
```

工程根 `CMakeLists.txt` 经 `add_subdirectory(cmake/openimu)` 引入静态库（参考 `cmake/openimu/CMakeLists.txt`）：

```cmake
set(OPENIMU_DIR "${CMAKE_CURRENT_LIST_DIR}/../../third_party/libOpenIMU")
add_library(openimu STATIC "${OPENIMU_DIR}/src/libopenimu.c")
target_include_directories(openimu PUBLIC "${OPENIMU_DIR}/include")
```

主工程链接 `openimu`，并把移植层 `Core/UserSrc/libOpenIMU_portable.c` 加入主目标源文件。`libOpenIMU` 仅依赖标准 C 头，不依赖 STM32/HAL 头。

### 3.2 实现移植层（`libOpenIMU_portable.c/.h`）

平台函数按 §2 表格实现，实例化：

```c
static libOpenIMU_IO g_libopenimu_io = {
    .getTickMs   = libOpenIMU_Portable_GetTickMs,
    .getUs       = libOpenIMU_Portable_GetUs,
    .delayMs     = libOpenIMU_Portable_DelayMs,
    .rxAvailable = libOpenIMU_Portable_RxAvailable,
    .read        = libOpenIMU_Portable_Read,
    .write       = libOpenIMU_Portable_Write,
    .setBaudrate = libOpenIMU_Portable_SetBaudrate,
    .powerOn     = libOpenIMU_Portable_PowerOn,
    .powerOff    = libOpenIMU_Portable_PowerOff,
    .bootInitDelayMs = LIBOPENIMU_BOOT_INIT_DELAY_MS,
    .getXfpkType = libOpenIMU_Portable_GetXfpkType,
};
static libOpenIMU_TypeDef g_libopenimu;
```

`libOpenIMU_Portable_Init` 开机时序（参考实现）：

```c
void libOpenIMU_Portable_Init(libOpenIMU_UploadFormat uploadFormat,
                              IMU_rawType raw_type,
                              libOpenIMU_BaudRate targetBaud)
{
    const device_config_t *cfg = user_deviceConfig_get();

    /* 配置关闭：不执行 TX 自检/电源循环/波特率探测/格式配置，模组保持断电 */
    if ((cfg == NULL) || (cfg->isOpenIMUEnable == 0U))
    {
        libOpenIMU_Portable_PowerOff();
        printf("[OpenIMU] disabled by device config (isOpenIMUEnable=0)\r\n");
        return;
    }

    /* 开机 TX 自检（模组上电前发出，逻辑分析仪可在 PC6 看到波形） */
    (void)uart_manager_send_blocking(UART_MANAGER_UART6, "AT\r\n", 4U);

    /* 开机时序：断电 100 ms → 上电 → 等待模组启动（bootInitDelayMs） */
    libOpenIMU_Portable_PowerOff();
    libOpenIMU_Portable_DelayMs(LIBOPENIMU_PWR_CYCLE_DELAY_MS);
    libOpenIMU_Portable_PowerOn();
    libOpenIMU_Portable_DelayMs(g_libopenimu_io.bootInitDelayMs);

    libOpenIMU_Init(&g_libopenimu_io, &g_libopenimu, uploadFormat,
                    raw_type, targetBaud);
    s_libopenimu_ready = 1U;
}
```

- `raw_type` 的姿态 token 必须显式指定（无通用意图位）：调用方按 `algFilterType` 选 `IMU_QUAT_BASE`（XFPK_Base）或 `IMU_QUAT_ADDITIONAL`（其余）；库对无姿态/多姿态组合有安全回退（补/回退为 `quat_additional`）。
- 运行期关闭（`isOpenIMUEnable=0`）在 `Poll()` 里检测：清 `ready` 标志并断电，重新开启需复位。
- 稳态逐帧请求按 `deviceConfig.openIMUReadHz`（1..1000 Hz，异常兜底 100）节流，异常值兜底。

### 3.3 初始化与周期轮询

```c
/* main() 中，user_deviceConfig_init() 之后调用一次（阻塞式：含断电/上电/探测） */
libOpenIMU_Portable_Init(LIBOPENIMU_UPLOAD_FORMAT_STRING,
                         (IMU_rawType)(IMU_QUAT_BASE | IMU_ACCEL_CALI |
                                       IMU_GYRO_CALI),
                         LIBOPENIMU_BAUD_3000000);

/* 主循环中反复调用 */
libOpenIMU_Portable_Poll();
```

- 初始化后状态机首先进入 **`DETECT_BAUDRATE`（设备发现，非阻塞）**：每次 Poll 推进一步——切换主机波特率 → 排空 RX → 发 `AT` → 等 OK（每档 100 ms）；候选从上一次已知波特率开始（模组波特率断电保持），整轮失败从头继续，直到设备应答。命中后自动完成 config 模式 →（可选）目标波特率 → LED 关闭 → 上传格式 → 校验 → requestMeasurement 稳态。
- **稳态数据看门狗**：`MEASUREMENT` 下连续 `LIBOPENIMU_DATA_TIMEOUT_MS`（1000 ms）未解析到帧（模组断电/波特率变更），自动重新进入 `DETECT_BAUDRATE` 重新发现设备；恢复全程非阻塞，无需应用干预。
- 稳态每次 Poll 发 `AT+requestFrame` 并 ≤3 ms 解析一帧。

### 3.4 读取数据

```c
libOpenIMU_Frame frame;
if (libOpenIMU_Portable_GetFrame(&frame))
{
    /* 帧字段与 IMU_rawType token 一一对应（字段名 = token 去 IMU_ 前缀）：
     * frame.quat_base[4]/quat_additional[4]/euler_base[3]/euler_additional[3]/
     * accel_raw[3]/accel_cali[3]/gyro_raw[3]/gyro_cali[3]/mag_raw[3]/mag_cali[3]，
     * 仅初始化选中的 token 字段被填充，其余保持 0（姿态 token 互斥） */
    /* frame.timestampMs 为收到该帧的 ms 时间戳；rtcHour/rtcMinute/rtcSecond/
     * rtcMillisecond 为 RTC 时分秒毫秒（getTime 回调缺失或未就绪时全 0） */
}
```

也可用定标接口 `libOpenIMU_Portable_GetQuat_I/GetAccel_I/GetGyro_I/GetMag_I`（int16，乘固定比例）。

**通用打印**（库内置，跨工程复用）：

- `libOpenIMU_PrintFrameGroups(const libOpenIMU_Frame *pFrame)`：按配置的 `IMU_rawType` 打印帧内被选中的数据组，组名与 `IMU_rawType_e` token 一致（如 `quat_additional:x=... | accel_cali:x=...`），未选中的组不打印；不带前缀与换行，调用方自行补时间戳并追加 `\r\n`。
- `libOpenIMU_PrintFrame(void)`：直接打印库内最新有效帧（前缀 `[OpenIMU] t=<ms>`）。

### 3.5 目标波特率配置（OK 确认式切换）

`targetBaud` 传具体枚举（如 `LIBOPENIMU_BAUD_3000000`）即把模组配置到目标值；与探测值相同或传 `LIBOPENIMU_BAUD_UNKNOWN` 时跳过。

**STM32H5 移植层的关键差异**：实测模组收到 `AT+UARTCFG=<target>` 后**立即切到新波特率再回 OK**，OK 的换行字节可能落在切换窗口里，库按 `\n` 行解析会拿不到完整 OK，导致主机停在旧波特率反复重发（死锁）。移植层的对策（见 `libOpenIMU_portable.c` 的 `s_uartcfg_*` 状态）：

1. `write` 里识别 `AT+UARTCFG=<baud>`，进入“等待从机 OK”状态；
2. `read` 时直接在**原始字节流**中逐字节扫描 `OK`（不依赖 `\n` 行解析）；
3. 确认 OK 后：切主机波特率（`setBaudrate`）→ 清空库内 `rxBuf` → 注入一条规范化 `OK\n`，让库状态机只推进一次；
4. 未确认 OK 时不切换、不延时，由库原有 200 ms 超时重发 `AT+UARTCFG`。

---

## 4. 串口要求（USART6）

| 项 | 要求 | 本工程参考 |
|----|------|-----------|
| 外设 | 任意可用 UART | USART6（**PC6=TX，PC7=RX**） |
| 波特率 | 3 Mbps | `uart_manager_set_baud` |
| 接收 | `rxAvailable`/`read`；推荐 DMA 循环 + IDLE 入环形缓冲，防丢字节 | uart_manager：GPDMA 循环接收 + 环形缓冲 |
| 发送 | `write` | `uart_manager_send_blocking()`（阻塞 `HAL_UART_Transmit`）。**不要**走 FIFO+TXFTIE 中断链路：AT 命令只有几十字节，中断链路在未触发时 TXDR 无波形，不利调试 |
| 语义 | `read` 返回实际读取数；接收侧不可丢帧（响应为 `\r\n<data>\r\n\r\nOK\r\n`） | `uart_manager_read` |

> printf 调试输出经 `__io_putchar` 重定向到其它串口管理器（本工程 UART3）。注意打印必须在该串口管理器 `init` 之后，否则被丢弃。

---

## 5. 时间要求

| 项 | 要求 | 本工程参考 |
|----|------|-----------|
| 毫秒 | 1 ms tick，32 位回绕安全 | `HAL_GetTick()`（SysTick） |
| 微秒 | **64 位单调递增微秒数**（1 MHz 计数 + 溢出基准扩展，自开机起累计） | `user_tmr_get_us()`（TIM5 + 更新中断基准） |

---

## 6. 可配置项（本工程 deviceConfig 联动）

| 配置 | 位置 | 说明 |
|------|------|------|
| 使能开关 | `deviceConfig.isOpenIMUEnable` | 0=关闭：跳过整个初始化（含探测/格式读取），模组保持断电 |
| 读取帧率 | `deviceConfig.openIMUReadHz` | 稳态 `AT+requestFrame` 节流（移植层 Poll） |
| 滤波类型 | `deviceConfig.algFilterType` | 调用方据此选姿态 token：`XFPK_Base`→`IMU_QUAT_BASE`（六轴），其余→`IMU_QUAT_ADDITIONAL`（九轴） |
| 上传格式 | `libOpenIMU_Init` 的 `uploadFormat` | `LIBOPENIMU_UPLOAD_FORMAT_STRING`（CSV）或 `HEX`（JustFloat） |
| 上传内容 | `libOpenIMU_Init` 的 `IMU_rawType` 位域 | 见下方 ⚠️ |
| 目标波特率 | `targetBaud` 参数 | 见 §3.5 |
| 调试打印 | `LIBOPENIMU_DEBUG_PRINT`（libopenimu.c） | 置 1 打印原始 RX/响应行/超时状态 |

> ⚠️ **上传内容组合必须与模组实际输出一致**。实测 BNO086 模组配置里可写 `mag_cali`，但数据流**不输出**磁力计 token（10 个浮点：quat 4 + accel 3 + gyro 3）。若按 `IMU_ALL`（期望 13 浮点）配置，`ParseFrame` 因数值不足整帧丢弃，表现为状态已进 `MEASUREMENT` 但永远取不到帧。本工程采用：
>
> ```c
> IMU_QUAT_BASE | IMU_ACCEL_CALI | IMU_GYRO_CALI   /* 10 浮点 */
> ```
>
> 另需 `LIBOPENIMU_RX_BUF_SIZE >= LIBOPENIMU_LINE_BUF_SIZE`（已把 128→192）：行累积缓冲过小时长数据帧行首被丢弃，`\n` 到达后行被截断、解析失败。

---

## 7. 协议状态机（简介）

```
INIT
  → DETECT_BAUDRATE         (设备发现：非阻塞逐候选 → setBaudrate → AT → 等 OK；
                             稳态数据超时 1000ms 亦回到此状态)
  → SET_CONFIG_MODE         (AT+MODE=config)
  → SET_BAUDRATE            (可选；OK 确认式切换见 §3.5)
  → SET_LED_OFF             (AT+SETLED=OFF)
  → SET_UPLOADFORMAT        (AT+UPLOADFORMAT=string,quat_*,accel_cali,gyro_cali)
  → VERIFY_UPLOADFORMAT     (AT+UPLOADFORMAT=? 校验期望串)
  → SET_REQUEST_MEASUREMENT (AT+MODE=requestMeasurement)
  → MEASUREMENT             (稳态：AT+requestFrame 逐帧请求解析；
                             数据超时 1000ms → 回到 DETECT_BAUDRATE)
```

- 每状态等 `OK`，超时重试，超上限自动重新初始化，不阻塞任务；初始化阶段命令发送有 100 ms 最小间隔节流；设备发现阶段每候选 100 ms 超时，全部轮询非阻塞。

---

## 8. 常见问题（FAQ）

| 现象 | 原因/排查 |
|------|-----------|
| `state=7` 但持续 `no fresh frame`（总线上有数据） | 上传组合与模组实际输出不符（如 mag 未输出）或行缓冲截断，见 §6 ⚠️；本工程移植层提供 `libOpenIMU_Portable_GetLastRxLine()` 打印最近一行原文辅助定位 |
| 模组运行中断电后自动恢复 | 正常：稳态数据看门狗（1000 ms 无帧）触发，状态机回到 `DETECT_BAUDRATE` 重新发现设备（从上一次已知波特率起探测），日志可见 `no data for 1000ms, re-enter device discovery` |
| 波特率切换后主机仍用旧波特率重发 `AT+UARTCFG` | 模组先切波特率再回 OK，OK 行被截断；按 §3.5 用原始字节流确认 OK 后再切主机波特率 |
| `baud probe failed` 全部失败后命中某一档 | 正常：模组已持久化波特率（断电不失），只有该档能收到 OK |
| 初始化日志/启动版本打印丢失 | printf 重定向到串口管理器，必须在该管理器 `init` 之后输出 |
| 开机无 TX 波形 | `write` 用阻塞发送；检查是否误用中断/FIFO 链路 |
| 某些字段恒为 0 | `IMU_rawType` 未选中的组不上传/解析，保持 0 |

---

## 9. 相关文件索引

| 位置 | 内容 |
|------|------|
| `third_party/libOpenIMU/include/libopenimu.h` | 公共头/API/类型定义 |
| `third_party/libOpenIMU/src/libopenimu.c` | 协议逻辑（纯算法，git 子模块） |
| `Core/UserSrc/libOpenIMU_portable.c/.h` | **STM32H5 参考移植层** |
| `Core/Src/main.c` | `libOpenIMU_Portable_Init()` / `Poll()` 调用点与加速度打印 |
| `Core/UserSrc/user_deviceConfig.c/.h` | isOpenIMUEnable / openIMUReadHz / algFilterType |
| `cmake/openimu/CMakeLists.txt` | 子模块静态库目标 |
| `third_party/libUartMgr` | uart_manager（USART6 收发/波特率） |
| `AT32_PortGuide.md` | AT32 版移植指南（对照参考） |

---

*注：移植时以 `libOpenIMU` 公共头与参考移植层为准；本文档基于 DHCap（STM32H563）实测行为编写，特别是 §3.5 的波特率切换时序与 §6 的上传组合陷阱。*
