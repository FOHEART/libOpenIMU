/**
 * @file    libopenimu.c
 * @brief   OpenIMU BNO086 module (UART6) protocol driver | OpenIMU BNO086 模组（UART6）协议驱动
 * @details Implementation of the OpenIMU BNO086 protocol driver over UART6 | OpenIMU BNO086模组通过UART6的协议驱动实现
 * @author  MaoxiaoHu
 * @date    2016-01-01
 * @version 1.0
 * @copyright Copyright (C), 2015-2020, BEIJING FOHEART Tech. Co., Ltd.
 *
 * @par 修订历史
 * <table>
 * <tr><th>作者</th><th>时间</th><th>版本</th><th>描述</th></tr>
 * <tr><td>MaoxiaoHu</td><td>16/01/01</td><td>1.0</td><td>build this moudle</td></tr>
 * </table>
 */

/* Includes ------------------------------------------------------------------*/
#include "libopenimu.h"
#include "libopenimu_mem.h"     /* 安全内存/字符串辅助（禁用 libc 直接调用） */
#include <stdlib.h>             /* malloc / free（初始化期临时缓冲） */

/** @name AT commands (all end with \r\n) | AT指令（均以\r\n结尾）
 * @{
 */
/**
 * @brief AT command: enter config mode | AT指令：进入配置模式
 */
#define LIBOPENIMU_CMD_SET_CONFIG_MODE "AT+MODE=config\r\n"
/**
 * @brief AT command: turn off the status LED | AT指令：关闭状态LED
 */
#define LIBOPENIMU_CMD_SET_LED_OFF "AT+SETLED=OFF\r\n"
/**
 * @brief AT command: query the upload format | AT指令：查询上传格式
 */
#define LIBOPENIMU_CMD_QUERY_UPLOADFORMAT "AT+UPLOADFORMAT=?\r\n"
/**
 * @brief AT command: set request-measurement mode | AT指令：设置为测量模式（requestMeasurement）
 */
#define LIBOPENIMU_CMD_SET_REQUEST_MEASUREMENT "AT+MODE=requestMeasurement\r\n"
/**
 * @brief AT command: request one data frame | AT指令：请求一帧数据
 */
#define LIBOPENIMU_CMD_REQUEST_FRAME "AT+requestFrame\r\n"
/** @} */

/* 上传格式（字符串/二进制）由 libOpenIMU_Init 参数传入，经 libOpenIMU_TypeDef.uploadFormat 运行时选择；
 * 上传内容期望 float 个数由 IMU_rawType 在 libOpenIMU_ResolveUploadFormat 运行时生成 */

/** @name Timing / retry configuration | 时序与重试配置
 * @{
 */
/**
 * @brief Response timeout per state during initialization, in ms | 初始化阶段每状态等待响应超时（单位：ms）
 * @note Valid range: positive integer; default 200 | 有效范围：正整数；默认200
 */
#define LIBOPENIMU_RESP_TIMEOUT_MS (200)
/**
 * @brief Maximum retry count per state | 每状态最大重试次数
 * @note When exceeded, the init state machine restarts from INIT | 超过后初始化状态机从INIT重新开始
 */
#define LIBOPENIMU_MAX_RETRY (3)
/**
 * @brief Max wait after a frame request in steady state, in ms | 稳态请求帧后最多等待时间（单位：ms）
 * @note Default 3 | 默认3
 */
#define LIBOPENIMU_FRAME_TIMEOUT_MS (3)
/**
 * @brief Quiet window marking the end of a HEX response burst, in us | 判定HEX应答突发（数据包）结束的安静窗口（单位：µs）
 * @details requestFrame is 1 request → 1 response frame; after the last byte
 *          of the response the line stays idle. 500us is far above the byte
 *          time even at 115200 baud (~87us), so intra-frame gaps never trigger
 *          it, while still leaving enough of the 3ms window for a retry. |
 *          requestFrame 严格 1 请求→1 应答帧；应答最后一字节后线路空闲。
 *          500µs 远大于 115200 波特率下的字节时间（~87µs），不会误判帧内间隙，
 *          同时在 3ms 应答窗口内仍留有足够重试时间
 */
#define LIBOPENIMU_FRAME_QUIET_US (500)
/**
 * @brief Min interval between AT commands to the module during init, in ms | 初始化阶段向模组发送AT命令的最小间隔（单位：ms）
 * @details Gives the module reaction time and avoids immediate retry/back-to-back sends | 给模组反应时间，避免立即重试/连发
 */
#define LIBOPENIMU_CMD_SEND_INTERVAL_MS (100)
/**
 * @brief Steady-state data watchdog timeout, in ms | 稳态数据看门狗超时（单位：ms）
 * @details If no frame is parsed for this long in MEASUREMENT, the state machine
 *          re-enters DETECT_BAUDRATE (device discovery: probe AT\r\n at each
 *          supported baudrate, non-blocking) to recover from module power loss
 *          or baudrate change. | 稳态 MEASUREMENT 下连续这么长时间未解析到帧，
 *          状态机重新进入 DETECT_BAUDRATE（设备发现：逐波特率非阻塞发 AT\\r\\n
 *          探测），用于从模组断电/波特率变更中恢复
 */
#define LIBOPENIMU_DATA_TIMEOUT_MS (1000)
/**
 * @brief Max expected float count (all 10 tokens: quat4+accel/gyro/mag raw+cali 6*3=22), for the local parse buffer | 最大期望float个数（全10 token：quat4+accel/gyro/mag的raw+cali共6*3=22），局部解析缓冲用
 * @note The actual expected count is generated at runtime from the IMU_rawType bitmask in libOpenIMU_ResolveUploadFormat and stored in frameFloatCount | 实际期望个数由IMU_rawType位掩码在libOpenIMU_ResolveUploadFormat运行时生成并存入frameFloatCount
 */
#define LIBOPENIMU_FRAME_FLOAT_CNT_MAX (22)
/**
 * @brief Caller line buffer size (one AT response / data-frame line) | 调用方行缓冲大小（AT响应/数据帧一行）
 * @note Full 10-token string frame is at most ~176 chars + \r\n + NUL, so 192 is safe | 全10 token字符串帧最长约176字节+\r\n+NUL，192足够
 */
#define LIBOPENIMU_LINE_BUF_SIZE (192)
/** @} */

/**
 * @brief Debug switch: print raw bytes and response lines received on UART6 | 调试开关：打印UART6收到的原始数据与响应行
 * @details Used to localize initialization failures | 用于定位初始化失败问题
 * @note 1=enable, 0=disable | 1=使能，0=关闭
 */
#define LIBOPENIMU_DEBUG_PRINT (0)

/** @name Baudrate detection | 波特率探测
 * @{
 */
/**
 * @brief Number of baudrate candidates (excluding the LIBOPENIMU_BAUD_UNKNOWN sentinel) | 波特率探测候选数（不含LIBOPENIMU_BAUD_UNKNOWN哨兵）
 */
#define LIBOPENIMU_BAUD_COUNT ((int)(LIBOPENIMU_BAUD_UNKNOWN - LIBOPENIMU_BAUD_115200))
/**
 * @brief Response wait timeout per baudrate candidate, in ms | 波特率探测每档等待响应超时（单位：ms）
 */
#define LIBOPENIMU_BAUD_DETECT_TIMEOUT_MS (100)
/**
 * @brief AT online-test command used for baudrate detection | 波特率探测用的AT在线测试命令
 */
#define LIBOPENIMU_CMD_AT "AT\r\n"
/** @} */

/**
 * @brief Pointer to the module runtime-state instance | 模块运行状态实例指针
 * @details Instance is provided by libOpenIMU_portable and passed via libOpenIMU_Init | 实例由libOpenIMU_portable提供，经libOpenIMU_Init传入
 * @note NULL until libOpenIMU_Init() is called | 调用libOpenIMU_Init()前为NULL
 */
static libOpenIMU_TypeDef *sLibOpenIMU;
/**
 * @brief Pointer to the platform IO abstraction | 平台IO抽象指针
 * @details Time, UART read/write and baudrate callbacks; provided by libOpenIMU_portable | 时间、串口读写与波特率回调，由libOpenIMU_portable提供
 * @note NULL until libOpenIMU_Init() is called | 调用libOpenIMU_Init()前为NULL
 */
static const libOpenIMU_IO *sLibOpenIMU_IO;

/**
 * @brief Runtime log print switch (1=on, 0=off, default off) | 运行日志打印开关（默认关）
 * @details Gates library status logs (baud probe, state machine progress, retries,
 *          format fallbacks...). Frame data printing (libOpenIMU_PrintFrameGroups)
 *          is NOT gated here; applications control it by whether they call it. | 仅控制状态日志（波特率探测、状态机进度、重试、格式回退等）；数据帧打印不在此开关内，由应用层决定是否调用打印接口
 */
static uint8_t sLibOpenIMU_LogEnable = 0U;

/** @brief Log-gated print macro with RTC timestamp | 带时间戳的日志开关打印宏
 *  @details Output format: "[OpenIMU] hh:mm:ss.mss <message>" when the
 *           libOpenIMU_IO.getTime callback is provided (returns nonzero);
 *           otherwise falls back to "[OpenIMU][t=<ms>]" from getTickMs.
 *           Guarded against pre-Init calls. | 提供getTime回调且返回非0时输出
 *           "[OpenIMU] hh:mm:ss.mss <message>"（RTC 时间戳），否则回退
 *           "[OpenIMU][t=<ms>]"（getTickMs）；含 Init 前指针判空保护，
 *           由 AT+IMULOG 开关门控
 */
#define LIBOPENIMU_LOG(...)                                                   \
    do                                                                        \
    {                                                                         \
        if (sLibOpenIMU_LogEnable != 0U)                                      \
        {                                                                     \
            if ((sLibOpenIMU_IO != NULL) && (sLibOpenIMU_IO->getTime != NULL)) \
            {                                                                 \
                uint8_t logHou = 0U, logMin = 0U, logSec = 0U;                \
                uint16_t logMs = 0U;                                          \
                if (sLibOpenIMU_IO->getTime(&logHou, &logMin, &logSec,        \
                                            &logMs) != 0U)                    \
                {                                                             \
                    printf("[OpenIMU] %02u:%02u:%02u.%03u ",                  \
                           (unsigned int)logHou, (unsigned int)logMin,        \
                           (unsigned int)logSec, (unsigned int)logMs);        \
                }                                                             \
                else                                                          \
                {                                                             \
                    printf("[OpenIMU][t=%ums] ",                              \
                           (unsigned int)sLibOpenIMU_IO->getTickMs());        \
                }                                                             \
            }                                                                 \
            else if (sLibOpenIMU_IO != NULL)                                  \
            {                                                                 \
                printf("[OpenIMU][t=%ums] ",                                  \
                       (unsigned int)sLibOpenIMU_IO->getTickMs());            \
            }                                                                 \
            printf(__VA_ARGS__);                                              \
        }                                                                     \
    } while (0)

void libOpenIMU_SetLogEnable( uint8_t enable )
{
    sLibOpenIMU_LogEnable = ( enable != 0U ) ? 1U : 0U;
}

uint8_t libOpenIMU_GetLogEnable( void )
{
    return sLibOpenIMU_LogEnable;
}

uint32_t libOpenIMU_GetPollErrCount( void )
{
    return (sLibOpenIMU != NULL) ? sLibOpenIMU->pollErrCount : 0U;
}

void libOpenIMU_SetDataPrintEnable( uint8_t enable )
{
    if (sLibOpenIMU != NULL)
    {
        sLibOpenIMU->dataPrintEnable = (enable != 0U) ? 1U : 0U;
    }
}

uint8_t libOpenIMU_GetDataPrintEnable( void )
{
    return (sLibOpenIMU != NULL) ? sLibOpenIMU->dataPrintEnable : 0U;
}

void libOpenIMU_SetLedBlinkEnable( uint8_t enable )
{
    if (sLibOpenIMU != NULL)
    {
        sLibOpenIMU->ledBlinkEnable = (enable != 0U) ? 1U : 0U;
    }
}

uint8_t libOpenIMU_GetLedBlinkEnable( void )
{
    return (sLibOpenIMU != NULL) ? sLibOpenIMU->ledBlinkEnable : 0U;
}

/**
 * @brief Record the last execution error code | 记录最近一次执行的错误码
 * @param err Error code to record | 待记录的错误码
 * @return void
 * @note Stored in the module instance (cleared on re-Init and on entering
 *       MEASUREMENT); retrievable via libOpenIMU_GetLastError() | 存入模块实例
 *       （重新 Init 或进入稳态 MEASUREMENT 时清零），可经 libOpenIMU_GetLastError() 查询
 */
static void libOpenIMU_SetLastError(libOpenIMU_Error err)
{
    if (sLibOpenIMU != NULL)
    {
        sLibOpenIMU->lastError = (uint8_t)err;
    }
}

libOpenIMU_Error libOpenIMU_GetLastError( void )
{
    return (sLibOpenIMU != NULL)
               ? (libOpenIMU_Error)sLibOpenIMU->lastError
               : LIBOPENIMU_OK; /* 未初始化：尚无执行错误可查 */
}

/* 私有函数声明 */
static void libOpenIMU_SetState(libOpenIMU_State state);
static void libOpenIMU_Retry(void);
static void libOpenIMU_DrainRx(void);
static void libOpenIMU_SetLastError(libOpenIMU_Error err);
static void libOpenIMU_SendCmd(const char *cmd);
static void libOpenIMU_RxAccumulateBytes(void);
static bool libOpenIMU_RxReadLine(char *outLine, uint16_t outMax);
static const char *libOpenIMU_CmdForState(libOpenIMU_State state,
                                          char *cmdBuf, size_t bufSize);
static libOpenIMU_Error libOpenIMU_InitStep(void);
static void libOpenIMU_InitStepSetBaudrate(void);
static void libOpenIMU_InitStepDetectBaudrate(void);
static void libOpenIMU_ResolveUploadFormat(IMU_rawType rawType);
static void libOpenIMU_BuildUploadFormatCmd(char *cmdBuf, size_t bufSize);
static void libOpenIMU_BuildUploadFormatExpected(char *expectedBuf, size_t bufSize);
static void libOpenIMU_RequestFrame(void);
static uint64_t libOpenIMU_TmrElapsedUs(uint64_t startUs);
/* 字符串与二进制解析函数均编译，运行时按 sLibOpenIMU->uploadFormat 选择 */
static bool libOpenIMU_TryParseFrame(void);
static bool libOpenIMU_ParseFrame(const char *line);
static float libOpenIMU_BytesToFloatLE(const uint8_t *p);
static void libOpenIMU_ParseHexFrameData(libOpenIMU_Frame *pFrame, const uint8_t *data);
static bool libOpenIMU_TryParseHexFrame(void);

/**
 * @brief Baudrate enum → numeric value lookup table | 波特率枚举→数值映射表
 * @details Index matches the libOpenIMU_BaudRate enum order; excludes LIBOPENIMU_BAUD_UNKNOWN | 下标与libOpenIMU_BaudRate枚举序一致，不含LIBOPENIMU_BAUD_UNKNOWN
 * @note Units: baud; valid values: 115200..3000000 | 单位：波特；有效范围：115200..3000000
 */
static const uint32_t libOpenIMU_BaudValue[LIBOPENIMU_BAUD_COUNT] = {
    115200, 230400, 256000, 460800, 921600,
    1000000, 1500000, 2000000, 3000000};

/**
 * @brief Switch state and reset state-related fields | 切换状态并重置该状态相关字段
 * @param state New state to enter | 要进入的新状态
 * @return void
 * @note Resets cmdPending/retryCount/formatSeen/rxLen/baudStep and records stateStartMs | 重置cmdPending/retryCount/formatSeen/rxLen/baudStep并记录stateStartMs
 */
static void libOpenIMU_SetState(libOpenIMU_State state)
{
    /* 模组状态 LED 闪烁开启时跳过 AT+SETLED=OFF，直接进入上传格式配置 */
    if ((state == LIBOPENIMU_STATE_SET_LED_OFF) && (sLibOpenIMU->ledBlinkEnable != 0U))
    {
        LIBOPENIMU_LOG("status LED blink enabled, skip SETLED=OFF\r\n");
        state = LIBOPENIMU_STATE_SET_UPLOADFORMAT;
    }
    sLibOpenIMU->state = state;
    sLibOpenIMU->cmdPending = false;
    sLibOpenIMU->retryCount = 0;
    sLibOpenIMU->formatSeen = false;
    sLibOpenIMU->rxLen = 0;
    sLibOpenIMU->baudStep = 0;
    sLibOpenIMU->uartcfgWaitOk = 0U;
    sLibOpenIMU->uartcfgOkSeen = 0U;
    sLibOpenIMU->uartcfgOkScan = 0U;
    sLibOpenIMU->stateStartMs = sLibOpenIMU_IO->getTickMs();
    if (state == LIBOPENIMU_STATE_MEASUREMENT)
    {
        /* 进入稳态：此前初始化期间的错误码视为已恢复，清零；
         * 数据看门狗从进入稳态时刻起算 */
        sLibOpenIMU->lastError = (uint8_t)LIBOPENIMU_OK;
        sLibOpenIMU->lastFrameTickMs = sLibOpenIMU->stateStartMs;
    }
    if (state == LIBOPENIMU_STATE_DETECT_BAUDRATE)
    {
        /* 设备发现：优先从上一次已知的波特率开始探测
         * （模组波特率断电保持，恢复时大概率与断电前一致，可立即命中） */
        sLibOpenIMU->baudStep = (sLibOpenIMU->baud != LIBOPENIMU_BAUD_UNKNOWN)
                                    ? (uint8_t)sLibOpenIMU->baud
                                    : 0U;
    }
}

/**
 * @brief Current-state timeout/failure handling | 当前状态超时/失败处理
 * @details Retries by resending the command, or re-initializes when the retry limit is reached | 重发命令重试，达到重试上限时重新初始化
 * @return void
 * @note On reaching LIBOPENIMU_MAX_RETRY it drains RX and restarts from the INIT state | 达到LIBOPENIMU_MAX_RETRY时清空RX并从INIT状态重新开始
 */
static void libOpenIMU_Retry(void)
{
    sLibOpenIMU->retryCount++;
    if (sLibOpenIMU->retryCount >= LIBOPENIMU_MAX_RETRY)
    {
        LIBOPENIMU_LOG("init retry exceeded, re-init.\r\n");
        libOpenIMU_DrainRx();
        libOpenIMU_SetState(LIBOPENIMU_STATE_INIT);
    }
    else
    {
        sLibOpenIMU->cmdPending = false;
        sLibOpenIMU->formatSeen = false;
        sLibOpenIMU->rxLen = 0;
        sLibOpenIMU->stateStartMs = sLibOpenIMU_IO->getTickMs();
    }
}

/**
 * @brief Discard residual data in the UART6 RX | 丢弃UART6 RX中残留数据
 * @details Drains all pending bytes, e.g. module startup messages | 清空所有待读字节（如模组启动消息）
 * @return void
 * @note Resets rxLen to 0 after draining | 清空后rxLen复位为0
 */
static void libOpenIMU_DrainRx(void)
{
    uint8_t tmp[16];
    uint32_t avail;

    while ((avail = sLibOpenIMU_IO->rxAvailable()) > 0)
    {
        sLibOpenIMU_IO->read(tmp, avail > sizeof(tmp) ? sizeof(tmp) : avail);
    }
    sLibOpenIMU->rxLen = 0;
}

/**
 * @brief Send an AT command over UART6 | 通过UART6发送一条AT指令
 * @param cmd Null-terminated AT command string | 以'\0'结尾的AT指令字符串
 * @return void
 */
static void libOpenIMU_SendCmd(const char *cmd)
{
    if (sLibOpenIMU_IO->onTxStart != NULL)
    {
        sLibOpenIMU_IO->onTxStart();
    }
    sLibOpenIMU_IO->write((const uint8_t *)cmd, libOpenIMU_strlen(cmd));
}

/**
 * @brief Debug: print received raw bytes as hex + printable chars | 调试：以十六进制+可读字符打印收到的原始字节
 * @param tag Tag prefix for the log line | 日志行的标签前缀
 * @param buf Pointer to the raw byte buffer | 原始字节缓冲区指针
 * @param len Number of bytes to print | 要打印的字节数
 * @return void
 * @note Only active when LIBOPENIMU_DEBUG_PRINT == 1 | 仅当LIBOPENIMU_DEBUG_PRINT == 1时生效
 */
static void libOpenIMU_DebugDumpHex(const char *tag, const uint8_t *buf, uint32_t len)
{
    printf("[OpenIMU][%s] len=%lu:", tag, (unsigned long)len);
    for (uint32_t i = 0; i < len; i++)
    {
        printf(" %02X", buf[i]);
    }
    printf(" | ");
    for (uint32_t i = 0; i < len; i++)
    {
        uint8_t c = buf[i];
        if (c >= 0x20 && c < 0x7F)
        {
            printf("%c", (char)c);
        }
        else if (c == '\r')
        {
            printf("\\r");
        }
        else if (c == '\n')
        {
            printf("\\n");
        }
        else
        {
            printf(".");
        }
    }
    printf("\r\n");
}

/**
 * @brief Move all UART6 RX bytes into the internal accumulation buffer | 把UART6 RX中所有数据搬入内部累积缓冲
 * @details Preserves data that has not yet formed a complete line/frame | 保留未成行/未成帧的数据
 * @return void
 * @note When the buffer is full, the oldest byte is discarded to make room | 缓冲满时丢弃最早一个字节腾出空间
 */
static void libOpenIMU_RxAccumulateBytes(void)
{
    uint8_t tmp[16];
    uint32_t avail;

    while ((avail = sLibOpenIMU_IO->rxAvailable()) > 0)
    {
        uint32_t n = sLibOpenIMU_IO->read(tmp, avail > sizeof(tmp) ? sizeof(tmp) : avail);
#if (LIBOPENIMU_DEBUG_PRINT == 1)
        libOpenIMU_DebugDumpHex("rx", tmp, n);
#endif
        for (uint32_t i = 0; i < n; i++)
        {
            const uint8_t c = tmp[i];

            if (sLibOpenIMU->rxLen < LIBOPENIMU_RX_BUF_SIZE)
            {
                sLibOpenIMU->rxBuf[sLibOpenIMU->rxLen++] = c;
            }
            else
            {
                /* 累积缓冲满：丢弃最早一个字节，腾出空间 */
                libOpenIMU_memmove(sLibOpenIMU->rxBuf, sLibOpenIMU->rxBuf + 1, LIBOPENIMU_RX_BUF_SIZE - 1);
                sLibOpenIMU->rxBuf[LIBOPENIMU_RX_BUF_SIZE - 1] = c;
            }

            /* AT+UARTCFG 等待期：在原始字节流中确认从机 OK——模组回 OK 后
             * 可能立即切换波特率，OK 的换行字节可能丢失，不能依赖行解析 */
            if ((sLibOpenIMU->uartcfgWaitOk != 0U) && (sLibOpenIMU->uartcfgOkSeen == 0U))
            {
                if (c == (uint8_t)'O')
                {
                    sLibOpenIMU->uartcfgOkScan = 1U;
                }
                else if ((sLibOpenIMU->uartcfgOkScan != 0U) && (c == (uint8_t)'K'))
                {
                    sLibOpenIMU->uartcfgOkSeen = 1U;
                    sLibOpenIMU->uartcfgOkScan = 0U;
                }
                else
                {
                    sLibOpenIMU->uartcfgOkScan = 0U;
                }
            }
        }
    }
}

/**
 * @brief Read UART6 RX into the line buffer and extract one line | 读取UART6 RX到行缓冲，取出一行
 * @details Lines end with '\n'; tolerates leading CRLF and fragmented arrival | 以'\n'结尾的行，容忍前导CRLF与分片
 * @param outLine Output buffer for the extracted line | 输出行缓冲区
 * @param outMax Size of the output buffer | 输出缓冲区大小
 * @return true = one line obtained (outLine contains no newline); false = no complete line yet | true=已得到一行（outLine不含换行符）；false=暂无完整行
 * @note The consumed line (including '\n') is removed from the accumulation buffer | 已消费的一行（含'\n'）会从累积缓冲中移除
 */
static bool libOpenIMU_RxReadLine(char *outLine, uint16_t outMax)
{
    uint16_t lineEnd;

    /* 1) 把 UART6 RX 中所有数据搬入内部累积缓冲（保留未成行数据） */
    libOpenIMU_RxAccumulateBytes();

    /* 2) 从累积缓冲中取出以 \n 结尾的一行 */
    lineEnd = 0;
    while (lineEnd < sLibOpenIMU->rxLen && sLibOpenIMU->rxBuf[lineEnd] != '\n')
    {
        lineEnd++;
    }
    if (lineEnd < sLibOpenIMU->rxLen)
    {
        uint16_t len = lineEnd;
        if (len > 0 && sLibOpenIMU->rxBuf[len - 1] == '\r')
        {
            len--;
        }
        if (len < outMax)
        {
            libOpenIMU_memcpy(outLine, sLibOpenIMU->rxBuf, len);
            outLine[len] = 0;
        }
        else
        {
            outLine[0] = 0;
        }
        /* 移除已消费的一行（含 \n） */
        sLibOpenIMU->rxLen -= (lineEnd + 1);
        libOpenIMU_memmove(sLibOpenIMU->rxBuf, sLibOpenIMU->rxBuf + lineEnd + 1, sLibOpenIMU->rxLen);
        return true;
    }
    return false;
}

/**
 * @brief Return the AT command to send for the current state | 返回当前状态应发送的AT指令
 * @param state Current initialization state | 当前初始化状态
 * @return Command string, or NULL for states with no command | 指令字符串；无指令的状态返回NULL
 * @note SET_UPLOADFORMAT command depends on the runtime-configured uploadFormat/IMU_rawType | SET_UPLOADFORMAT指令取决于运行时配置的uploadFormat/IMU_rawType
 */
static const char *libOpenIMU_CmdForState(libOpenIMU_State state,
                                          char *cmdBuf, size_t bufSize)
{
    switch (state)
    {
    case LIBOPENIMU_STATE_SET_CONFIG_MODE:
        return LIBOPENIMU_CMD_SET_CONFIG_MODE;
    case LIBOPENIMU_STATE_SET_LED_OFF:
        return LIBOPENIMU_CMD_SET_LED_OFF;
    case LIBOPENIMU_STATE_SET_UPLOADFORMAT:
        /* 按需生成 AT+UPLOADFORMAT 命令（仅在初始化阶段使用，不再常驻结构体） */
        if ((cmdBuf == NULL) || (bufSize == 0U))
        {
            return NULL;
        }
        libOpenIMU_memset(cmdBuf, 0, bufSize);
        libOpenIMU_BuildUploadFormatCmd(cmdBuf, bufSize);
        return cmdBuf;
    case LIBOPENIMU_STATE_VERIFY_UPLOADFORMAT:
        return LIBOPENIMU_CMD_QUERY_UPLOADFORMAT;
    case LIBOPENIMU_STATE_SET_REQUEST_MEASUREMENT:
        return LIBOPENIMU_CMD_SET_REQUEST_MEASUREMENT;
    default:
        return NULL;
    }
}

/**
 * @brief Single-step advance of the init state machine | 初始化状态机单步推进
 * @details Sends the state command, then waits for the response with timeout/retry | 发送状态命令，然后等待响应（超时重试）
 * @return LIBOPENIMU_OK 本轮处理正常；LIBOPENIMU_ERR_NO_MEMORY 堆内存不足，
 *         本轮被跳过（命令保持 pending，下一轮 Poll 自动重试）
 * @note Command sending is throttled by LIBOPENIMU_CMD_SEND_INTERVAL_MS | 命令发送受LIBOPENIMU_CMD_SEND_INTERVAL_MS间隔节流
 */
static libOpenIMU_Error libOpenIMU_InitStep(void)
{
    const char *cmd;
    libOpenIMU_Error ret = LIBOPENIMU_OK;
    /* 行缓冲/校验串仅在初始化阶段使用，改为堆上动态开辟，用完即释放，
     * 避免占用栈峰值内存；分配失败则上报错误码并由下一轮 Poll 重试。 */
    char *line = (char *)malloc(LIBOPENIMU_LINE_BUF_SIZE);
    char *expectedBuf = NULL;

    if (line == NULL)
    {
        libOpenIMU_SetLastError(LIBOPENIMU_ERR_NO_MEMORY);
        return LIBOPENIMU_ERR_NO_MEMORY; /* 堆内存不足：本轮跳过 */
    }
    /* 缓冲使用前清空（含校验串），避免残留数据干扰比较 */
    libOpenIMU_memset(line, 0, LIBOPENIMU_LINE_BUF_SIZE);

    /* 校验状态需要期望串：按需生成（仅初始化阶段使用） */
    if (sLibOpenIMU->state == LIBOPENIMU_STATE_VERIFY_UPLOADFORMAT)
    {
        expectedBuf = (char *)malloc(LIBOPENIMU_UPLOADFORMAT_BUF_SIZE);
        if (expectedBuf != NULL)
        {
            libOpenIMU_memset(expectedBuf, 0, LIBOPENIMU_UPLOADFORMAT_BUF_SIZE);
            libOpenIMU_BuildUploadFormatExpected(expectedBuf, LIBOPENIMU_UPLOADFORMAT_BUF_SIZE);
        }
        else
        {
            /* 校验串分配失败：本轮无法比对，上报错误码并保持命令 pending，
             * 等待超时重试后再分配 */
            libOpenIMU_SetLastError(LIBOPENIMU_ERR_NO_MEMORY);
            ret = LIBOPENIMU_ERR_NO_MEMORY;
            goto done;
        }
    }

    /* 首次进入该状态：发送命令（受发送间隔节流，给模组反应时间） */
    if (!sLibOpenIMU->cmdPending)
    {
        char cmdBuf[LIBOPENIMU_UPLOADFORMAT_BUF_SIZE];

        libOpenIMU_memset(cmdBuf, 0, sizeof(cmdBuf));
        if (sLibOpenIMU_IO->getTickMs() - sLibOpenIMU->lastCmdSendMs < LIBOPENIMU_CMD_SEND_INTERVAL_MS)
        {
            goto done; /* 未到发送间隔：等待下一轮再发 */
        }
        cmd = libOpenIMU_CmdForState(sLibOpenIMU->state, cmdBuf, sizeof(cmdBuf));
        if (cmd == NULL)
        {
            libOpenIMU_SetState(LIBOPENIMU_STATE_INIT);
            goto done;
        }
        libOpenIMU_SendCmd(cmd);
        sLibOpenIMU->lastCmdSendMs = sLibOpenIMU_IO->getTickMs();
        sLibOpenIMU->cmdPending = true;
        sLibOpenIMU->stateStartMs = sLibOpenIMU_IO->getTickMs();
#if (LIBOPENIMU_DEBUG_PRINT == 1)
        LIBOPENIMU_LOG("send: %s", cmd);
#endif
    }

    /* 轮询读取响应 */
    while (libOpenIMU_RxReadLine(line, LIBOPENIMU_LINE_BUF_SIZE))
    {
#if (LIBOPENIMU_DEBUG_PRINT == 1)
        LIBOPENIMU_LOG("line='%s'\r\n", line);
#endif
        if (libOpenIMU_strcmp(line, "ERROR") == 0)
        {
            LIBOPENIMU_LOG("cmd ERROR, retry.\r\n");
            libOpenIMU_Retry();
            goto done;
        }

        if (sLibOpenIMU->state == LIBOPENIMU_STATE_VERIFY_UPLOADFORMAT)
        {
            /* 校验：需先看到期望的 +UploadFormat 行（按 IMU_rawType 动态生成的校验串），再看到 OK；
             * 校验串分配失败时跳过该行比对，等待 OK 超时后重试 */
            if ((expectedBuf != NULL) &&
                libOpenIMU_strncmp(line, "+UploadFormat:", libOpenIMU_strlen("+UploadFormat:")) == 0 &&
                libOpenIMU_strstr(line, expectedBuf) != NULL)
            {
                sLibOpenIMU->formatSeen = true;
                LIBOPENIMU_LOG("upload format verified: %s\r\n", line);
            }
            if (libOpenIMU_strcmp(line, "OK") == 0 && sLibOpenIMU->formatSeen)
            {
                libOpenIMU_SetState(LIBOPENIMU_STATE_SET_REQUEST_MEASUREMENT);
                goto done;
            }
        }
        else
        {
            if (libOpenIMU_strcmp(line, "OK") == 0)
            {
                libOpenIMU_SetState((libOpenIMU_State)(sLibOpenIMU->state + 1));
                goto done;
            }
        }
    }

    /* 超时重试 */
    if (sLibOpenIMU_IO->getTickMs() - sLibOpenIMU->stateStartMs >= LIBOPENIMU_RESP_TIMEOUT_MS)
    {
#if (LIBOPENIMU_DEBUG_PRINT == 1)
        LIBOPENIMU_LOG("timeout: rxBuf='%.*s' rxLen=%u rxAvail=%lu\r\n",
               (int)sLibOpenIMU->rxLen, (const char *)sLibOpenIMU->rxBuf,
               (unsigned int)sLibOpenIMU->rxLen,
               (unsigned long)sLibOpenIMU_IO->rxAvailable());
#endif
        LIBOPENIMU_LOG("cmd timeout, retry.\r\n");
        libOpenIMU_Retry();
    }

done:
    if (expectedBuf != NULL)
    {
        free(expectedBuf);
    }
    free(line);
    return ret;
}

/**
 * @brief SET_BAUDRATE state handling | SET_BAUDRATE状态处理
 * @details Switches the module/host to the target baudrate in baudStep sub-steps and verifies it | 按baudStep子步将模组/主机切换到目标波特率并验证
 * @return void
 * @note Sub-step 0 = AT confirms current baud; sub-step 1 = AT+UARTCFG=<target> plus host baud switch;
 *       sub-step 2 = AT verifies target baud. Skip conditions: UNKNOWN target, target == detected, or setBaudrate == NULL | 子步0=AT确认当前波特率；子步1=AT+UARTCFG=<target>并同步切换主机波特率；子步2=AT验证目标波特率。跳过条件：目标为UNKNOWN、目标==探测值或setBaudrate==NULL
 */
static void libOpenIMU_InitStepSetBaudrate(void)
{
    char line[LIBOPENIMU_LINE_BUF_SIZE];

    /* 缓冲使用前清空，避免残留数据干扰比较 */
    libOpenIMU_memset(line, 0, sizeof(line));

    /* 首次进入该状态：跳过判定 */
    if (!sLibOpenIMU->cmdPending && sLibOpenIMU->baudStep == 0)
    {
        if (sLibOpenIMU->targetBaud == LIBOPENIMU_BAUD_UNKNOWN)
        {
            /* 未指定目标波特率：保持探测值 */
            libOpenIMU_SetState(LIBOPENIMU_STATE_SET_LED_OFF);
            return;
        }
        if (sLibOpenIMU->targetBaud == sLibOpenIMU->baud)
        {
            LIBOPENIMU_LOG("target baud == detected baud, skip.\r\n");
            libOpenIMU_SetState(LIBOPENIMU_STATE_SET_LED_OFF);
            return;
        }
        if (sLibOpenIMU_IO->setBaudrate == NULL)
        {
            LIBOPENIMU_LOG("setBaudrate not provided, skip baud change.\r\n");
            libOpenIMU_SetState(LIBOPENIMU_STATE_SET_LED_OFF);
            return;
        }
    }

    /* 首次进入当前子步：发送该子步命令（受发送间隔节流，给模组反应时间） */
    if (!sLibOpenIMU->cmdPending)
    {
        char cmd[LIBOPENIMU_LINE_BUF_SIZE];

        if (sLibOpenIMU_IO->getTickMs() - sLibOpenIMU->lastCmdSendMs < LIBOPENIMU_CMD_SEND_INTERVAL_MS)
        {
            return; /* 未到发送间隔：等待下一轮再发 */
        }
        if (sLibOpenIMU->baudStep == 1)
        {
            snprintf(cmd, sizeof(cmd), "AT+UARTCFG=%lu\r\n",
                     (unsigned long)libOpenIMU_BaudValue[sLibOpenIMU->targetBaud]);
        }
        else
        {
            /* 子步 0 / 2：当前波特率与目标波特率下的 AT 在线确认 */
            libOpenIMU_strcpy(cmd, LIBOPENIMU_CMD_AT);
        }
        libOpenIMU_SendCmd(cmd);
        sLibOpenIMU->lastCmdSendMs = sLibOpenIMU_IO->getTickMs();
        sLibOpenIMU->cmdPending = true;
        sLibOpenIMU->stateStartMs = sLibOpenIMU_IO->getTickMs();
        if (sLibOpenIMU->baudStep == 1)
        {
            /* 发出 AT+UARTCFG=<baud>：武装"等待从机 OK"状态（每次重发都会
             * 重新武装），由 RX 累积路径在原始字节流中确认 OK */
            sLibOpenIMU->uartcfgWaitOk = 1U;
            sLibOpenIMU->uartcfgOkSeen = 0U;
            sLibOpenIMU->uartcfgOkScan = 0U;
            sLibOpenIMU->uartcfgTargetBaud = libOpenIMU_BaudValue[sLibOpenIMU->targetBaud];
        }
#if (LIBOPENIMU_DEBUG_PRINT == 1)
        LIBOPENIMU_LOG("send len: %zu, cmd: %s", libOpenIMU_strlen(cmd), cmd);
#endif
    }

    /* AT+UARTCFG 等待期：在原始字节流中确认 OK 后切换主机波特率并推进子步
     * （不依赖行解析——模组回 OK 后可能立即切波特率，OK 的换行字节可能丢失）；
     * 置 rxLen=0 清除旧波特率残留，验证子步重新发 AT。未收到 OK 时不切换、
     * 不等待固定时间，由超时重试机制重发 UARTCFG */
    if ((sLibOpenIMU->uartcfgWaitOk != 0U) && (sLibOpenIMU->uartcfgOkSeen != 0U) &&
        (sLibOpenIMU->baudStep == 1))
    {
        const uint32_t targetBaud = sLibOpenIMU->uartcfgTargetBaud;

        sLibOpenIMU->uartcfgWaitOk = 0U;
        sLibOpenIMU->uartcfgOkSeen = 0U;
        sLibOpenIMU->rxLen = 0U;
        sLibOpenIMU_IO->setBaudrate(targetBaud);
        LIBOPENIMU_LOG("OK received, host baud switched to %lu\r\n",
               (unsigned long)targetBaud);
        sLibOpenIMU->baudStep = 2;
        sLibOpenIMU->cmdPending = false;
        sLibOpenIMU->stateStartMs = sLibOpenIMU_IO->getTickMs();
        return;
    }

    /* 轮询读取响应 */
    while (libOpenIMU_RxReadLine(line, sizeof(line)))
    {
#if (LIBOPENIMU_DEBUG_PRINT == 1)
        LIBOPENIMU_LOG("line='%s'\r\n", line);
#endif
        if (libOpenIMU_strcmp(line, "ERROR") == 0)
        {
            LIBOPENIMU_LOG("baud cmd ERROR, retry.\r\n");
            libOpenIMU_Retry();
            return;
        }
        if (libOpenIMU_strcmp(line, "OK") == 0)
        {
            if (sLibOpenIMU->baudStep == 0)
            {
                /* 当前波特率确认通过 → 进入设置波特率子步 */
                sLibOpenIMU->baudStep = 1;
                sLibOpenIMU->cmdPending = false;
                sLibOpenIMU->stateStartMs = sLibOpenIMU_IO->getTickMs();
                return;
            }
            if (sLibOpenIMU->baudStep == 1)
            {
                /* 模组已切换波特率 → 主机串口同步切换 → 进入验证子步
                 *（行解析兜底路径：同时解除原始字节流扫描武装，避免双推进） */
                sLibOpenIMU->uartcfgWaitOk = 0U;
                sLibOpenIMU->uartcfgOkSeen = 0U;
                sLibOpenIMU->uartcfgOkScan = 0U;
                sLibOpenIMU_IO->setBaudrate(libOpenIMU_BaudValue[sLibOpenIMU->targetBaud]);
                LIBOPENIMU_LOG("host baud switched to %lu\r\n",
                       (unsigned long)libOpenIMU_BaudValue[sLibOpenIMU->targetBaud]);
                sLibOpenIMU->baudStep = 2;
                sLibOpenIMU->cmdPending = false;
                sLibOpenIMU->stateStartMs = sLibOpenIMU_IO->getTickMs();
                return;
            }
            /* baudStep == 2：目标波特率验证通过 → 更新 baud 并进入下一状态 */
            sLibOpenIMU->baud = sLibOpenIMU->targetBaud;
            LIBOPENIMU_LOG("baud change verified: %lu\r\n",
                   (unsigned long)libOpenIMU_BaudValue[sLibOpenIMU->targetBaud]);
            libOpenIMU_SetState(LIBOPENIMU_STATE_SET_LED_OFF);
            return;
        }
        /* 其它行（残留响应）忽略 */
    }

    /* 超时重试 */
    if (sLibOpenIMU_IO->getTickMs() - sLibOpenIMU->stateStartMs >= LIBOPENIMU_RESP_TIMEOUT_MS)
    {
        LIBOPENIMU_LOG("baud cmd timeout, retry.\r\n");
        libOpenIMU_Retry();
    }
}

/** @brief 上传 token 映射（bit → 模组 token 名 → float 个数），按固定输出顺序排列 */
typedef struct
{
    IMU_rawType bit;      /*!< 位掩码 */
    const char *token;    /*!< 模组 token 名 */
    uint8_t     floats;   /*!< 该 token 的 float 个数 */
} IMU_TokenMap_TypeDef;

/** @brief 固定输出顺序：姿态 → accel_raw → accel_cali → gyro_raw → gyro_cali → mag_raw → mag_cali
 * （与 ATCMD.md §6.1 模组输出顺序一致，命令按同序生成）
 */
static const IMU_TokenMap_TypeDef IMU_TokenTable[] =
{
    { IMU_QUAT_BASE,        "quat_base",        4 },
    { IMU_QUAT_ADDITIONAL,  "quat_additional",  4 },
    { IMU_EULER_BASE,       "euler_base",       3 },
    { IMU_EULER_ADDITIONAL, "euler_additional", 3 },
    { IMU_ACCEL_RAW,        "accel_raw",        3 },
    { IMU_ACCEL_CALI,       "accel_cali",       3 },
    { IMU_GYRO_RAW,         "gyro_raw",         3 },
    { IMU_GYRO_CALI,        "gyro_cali",        3 },
    { IMU_MAG_RAW,          "mag_raw",          3 },
    { IMU_MAG_CALI,         "mag_cali",         3 },
};
#define IMU_TOKEN_TABLE_SIZE ( sizeof( IMU_TokenTable ) / sizeof( IMU_TokenTable[0] ) )

/**
 * @brief Normalize the IMU_rawType bitmask and store frame length only | 归一化IMU_rawType位掩码并存储期望帧长
 * @param rawType Selected token bitmask | 选中的 token 位掩码
 * @return void
 * @note Illegal masks are safely resolved: empty→IMU_ALL, multiple attitude→quat_additional,
 *       no attitude→prepend quat_additional. AT commands / expected strings are NOT stored here;
 *       they are generated on demand during the init state machine (stack buffers), so no
 *       configuration-only RAM stays resident in libOpenIMU_TypeDef. | 非法位掩码安全回退（空→全选、多姿态→quat_additional、无姿态→补quat_additional）；AT命令与校验串不在此存储，由初始化状态机按需生成到栈缓冲，配置期临时数据不再常驻内存
 */
static void libOpenIMU_ResolveUploadFormat(IMU_rawType rawType)
{
    uint8_t floatCount = 0;
    uint8_t attitudeCount = 0;

    /* 空组合安全策略：未选中任何数据组时回退全选（保持既有全量行为） */
    if (rawType == 0)
    {
        LIBOPENIMU_LOG("IMU_rawType=0, fallback to IMU_ALL.\r\n");
        rawType = IMU_ALL;
    }

    /* 显式姿态位计数（互斥校验） */
    attitudeCount = (uint8_t)( ((rawType & IMU_QUAT_BASE)        ? 1 : 0)
                             + ((rawType & IMU_QUAT_ADDITIONAL)  ? 1 : 0)
                             + ((rawType & IMU_EULER_BASE)       ? 1 : 0)
                             + ((rawType & IMU_EULER_ADDITIONAL) ? 1 : 0) );

    if (attitudeCount > 1)
    {
        /* 多个姿态 token：模组只允许一个，回退为 quat_additional */
        LIBOPENIMU_LOG("multiple attitude tokens, fallback to quat_additional.\r\n");
        rawType &= ~IMU_ATTITUDE_MASK;
        rawType |= IMU_QUAT_ADDITIONAL;
    }
    else if (attitudeCount == 0)
    {
        /* 有附加传感器但无姿态位：模组要求必须含姿态 token，否则其它数据无法读取，补 quat_additional */
        LIBOPENIMU_LOG("no attitude token, prepend quat_additional.\r\n");
        rawType |= IMU_QUAT_ADDITIONAL;
    }
    sLibOpenIMU->IMU_rawType = rawType;

    /* 期望 float 个数与二进制帧字节数（按归一化后的位掩码计算） */
    for (size_t i = 0; i < IMU_TOKEN_TABLE_SIZE; i++)
    {
        if (rawType & IMU_TokenTable[i].bit)
        {
            floatCount += IMU_TokenTable[i].floats;
        }
    }
    sLibOpenIMU->frameFloatCount = floatCount;
    sLibOpenIMU->hexFrameBytes = (uint16_t)((uint32_t)floatCount * (uint32_t)sizeof(float));
}

/**
 * @brief Build the comma-separated token list of the configured IMU_rawType | 按配置的IMU_rawType生成逗号分隔token列表
 * @param pList Output buffer (NUL-terminated) | 输出缓冲区（NUL 结尾）
 * @param size  Output buffer size | 输出缓冲区大小
 * @return Selected float count | 选中组的 float 总数
 */
static uint8_t libOpenIMU_BuildTokenList(char *pList, size_t size)
{
    char *p = pList;
    size_t rem = size;
    uint8_t floatCount = 0;

    for (size_t i = 0; i < IMU_TOKEN_TABLE_SIZE; i++)
    {
        if (sLibOpenIMU->IMU_rawType & IMU_TokenTable[i].bit)
        {
            int n = snprintf(p, rem, "%s%s", (p == pList) ? "" : ",", IMU_TokenTable[i].token);
            p += n;
            rem -= (size_t)n;
            floatCount += IMU_TokenTable[i].floats;
        }
    }
    return floatCount;
}

/**
 * @brief Generate "AT+UPLOADFORMAT=<fmt>,<list>\r\n" on demand | 按需生成上传格式AT命令
 * @param cmdBuf  Output buffer | 输出缓冲区
 * @param bufSize Output buffer size | 输出缓冲区大小
 * @return void
 * @note Called by libOpenIMU_CmdForState in SET_UPLOADFORMAT state (init phase only) | 由 libOpenIMU_CmdForState 在 SET_UPLOADFORMAT 状态（仅初始化阶段）调用
 */
static void libOpenIMU_BuildUploadFormatCmd(char *cmdBuf, size_t bufSize)
{
    char list[LIBOPENIMU_UPLOADFORMAT_BUF_SIZE];
    const char *fmtName = (sLibOpenIMU->uploadFormat == LIBOPENIMU_UPLOAD_FORMAT_STRING) ? "string" : "hex";

    libOpenIMU_memset(list, 0, sizeof(list));
    (void)libOpenIMU_BuildTokenList(list, sizeof(list));
    snprintf(cmdBuf, bufSize, "AT+UPLOADFORMAT=%s,%s\r\n", fmtName, list);
}

/**
 * @brief Generate the expected "<fmt>,<list>" verification string on demand | 按需生成期望校验串
 * @param expectedBuf Output buffer | 输出缓冲区
 * @param bufSize     Output buffer size | 输出缓冲区大小
 * @return void
 * @note Called by libOpenIMU_InitStep in VERIFY_UPLOADFORMAT state (init phase only) | 由 libOpenIMU_InitStep 在 VERIFY_UPLOADFORMAT 状态（仅初始化阶段）调用
 */
static void libOpenIMU_BuildUploadFormatExpected(char *expectedBuf, size_t bufSize)
{
    char list[LIBOPENIMU_UPLOADFORMAT_BUF_SIZE];
    const char *fmtName = (sLibOpenIMU->uploadFormat == LIBOPENIMU_UPLOAD_FORMAT_STRING) ? "string" : "hex";

    libOpenIMU_memset(list, 0, sizeof(list));
    (void)libOpenIMU_BuildTokenList(list, sizeof(list));
    snprintf(expectedBuf, bufSize, "%s,%s", fmtName, list);
}

/**
 * @brief Microseconds elapsed since startUs | 自startUs起经过的微秒数
 * @details getUs returns a monotonic 64-bit count (µs since boot), so elapsed
 *          time is a plain subtraction; no wraparound handling is needed
 *          (uint64 wraps after ~584,000 years). | getUs 返回 64 位单调递增
 *          微秒计数（自开机起累计），经过时间即直接相减，无需回绕处理
 *          （uint64 回绕周期约 58.4 万年）
 * @param startUs Start timestamp in us | 起始时间戳（微秒）
 * @return Elapsed microseconds | 经过的微秒数
 */
static uint64_t libOpenIMU_TmrElapsedUs(uint64_t startUs)
{
    return sLibOpenIMU_IO->getUs() - startUs;
}

/**
 * @brief Stamp a frame with the host receive time | 为帧打上主机接收时间戳
 * @details timestampMs is taken from getTickMs; RTC hour/minute/second/millisecond
 *          fields come from the optional getTime callback — all zero when the
 *          callback is missing or RTC is not ready (returns 0). | timestampMs
 *          取自 getTickMs；RTC 时/分/秒/毫秒取自可选 getTime 回调，回调缺失或
 *          RTC 未就绪（返回 0）时全 0
 * @param pFrame Target frame | 目标帧指针
 * @return void
 */
static void libOpenIMU_FrameStamp(libOpenIMU_Frame *pFrame)
{
    pFrame->timestampMs = sLibOpenIMU_IO->getTickMs();

    pFrame->rtcHour = 0U;
    pFrame->rtcMinute = 0U;
    pFrame->rtcSecond = 0U;
    pFrame->rtcMillisecond = 0U;

    if (sLibOpenIMU_IO->getTime != NULL)
    {
        if (sLibOpenIMU_IO->getTime(&pFrame->rtcHour, &pFrame->rtcMinute,
                                    &pFrame->rtcSecond,
                                    &pFrame->rtcMillisecond) == 0U)
        {
            /* RTC 未就绪（返回 0）：清零回退 */
            pFrame->rtcHour = 0U;
            pFrame->rtcMinute = 0U;
            pFrame->rtcSecond = 0U;
            pFrame->rtcMillisecond = 0U;
        }
    }
}

/* === 字符串（STRING）格式解析 === */
/**
 * @brief Copy n floats from values (starting at *idx) into dst | 从values（*idx起）复制n个float到dst
 * @return void
 */
static void libOpenIMU_DispatchCopy(const float *values, int *idx, float *dst, uint8_t n)
{
    for (uint8_t i = 0; i < n; i++)
    {
        dst[i] = values[(*idx)++];
    }
}

/**
 * @brief Dispatch parsed float values into libOpenIMU_Frame by the fixed token order | 按固定token顺序把解析值分发到libOpenIMU_Frame各字段
 * @details Order matches the module output order (attitude → accel_raw → accel_cali → gyro_raw → gyro_cali → mag_raw → mag_cali).
 *          Each selected token is written into its one-to-one frame field
 *          (field name = token name minus the IMU_ prefix); unselected
 *          fields stay 0 (zeroed at init). | 顺序与模组输出一致；每个 token
 *          写入与之一一对应的帧字段（字段名 = token 去 IMU_ 前缀），未选中
 *          字段保持 0
 * @param values Parsed float array | 解析后的float数组
 * @param idx Pointer to the read offset (advanced) | 读取偏移（自动推进）
 * @return void
 */
static void libOpenIMU_DispatchTokens(const float *values, int *idx, libOpenIMU_Frame *pFrame)
{
    IMU_rawType rt = sLibOpenIMU->IMU_rawType;

    /* 姿态 token（互斥，已由 BuildUploadFormat 校验）：写入对应 token 的专属字段 */
    if (rt & IMU_QUAT_BASE)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->quat_base, 4);
    }
    if (rt & IMU_QUAT_ADDITIONAL)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->quat_additional, 4);
    }
    if (rt & IMU_EULER_BASE)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->euler_base, 3);
    }
    if (rt & IMU_EULER_ADDITIONAL)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->euler_additional, 3);
    }
    /* 附加传感器：raw 与 cali */
    if (rt & IMU_ACCEL_RAW)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->accel_raw, 3);
    }
    if (rt & IMU_ACCEL_CALI)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->accel_cali, 3);
    }
    if (rt & IMU_GYRO_RAW)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->gyro_raw, 3);
    }
    if (rt & IMU_GYRO_CALI)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->gyro_cali, 3);
    }
    if (rt & IMU_MAG_RAW)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->mag_raw, 3);
    }
    if (rt & IMU_MAG_CALI)
    {
        libOpenIMU_DispatchCopy(values, idx, pFrame->mag_cali, 3);
    }
}

/**
 * @brief Parse one line of a string-format frame into libOpenIMU_Frame | 解析一行字符串帧到libOpenIMU_Frame
 * @details Parses the comma-separated floats (count = frameFloatCount) | 解析逗号分隔浮点数（个数=frameFloatCount）
 * @param line Pointer to the frame line | 帧行字符串指针
 * @return true = parsed OK and the latest valid frame was updated; false = parse failed | true=解析成功并更新最新有效帧；false=解析失败
 * @note Only the tokens selected in IMU_rawType are filled; unselected groups stay 0 | 仅填充IMU_rawType选中的token，未选中组保持0
 */
static bool libOpenIMU_ParseFrame(const char *line)
{
    float values[LIBOPENIMU_FRAME_FLOAT_CNT_MAX];
    int count = 0;
    int idx = 0;
    const char *p = line;

    /* 按动态期望个数（frameFloatCount）解析逗号分隔浮点数 */
    while (*p != 0 && count < sLibOpenIMU->frameFloatCount)
    {
        char *end;
        values[count] = strtof(p, &end);
        if (end == p)
        {
            /* 非数字 */
            return false;
        }
        count++;
        if (*end == ',')
        {
            p = end + 1;
        }
        else if (*end == 0)
        {
            break;
        }
        else
        {
            return false;
        }
    }

    if (count < sLibOpenIMU->frameFloatCount)
    {
        /* 数值不足 */
        return false;
    }

    libOpenIMU_FrameStamp(&sLibOpenIMU->frame);
    sLibOpenIMU->lastFrameTickMs = sLibOpenIMU->frame.timestampMs;

    /* 按固定 token 顺序分发到被选中组，未选中组保持 0（初始化已清零） */
    libOpenIMU_DispatchTokens(values, &idx, &sLibOpenIMU->frame);

    sLibOpenIMU->frameValid = true;
    return true;
}

/**
 * @brief Read complete lines and try to parse a data frame | 读取完整行并尝试解析为数据帧
 * @return true = one valid frame was parsed; false = no valid frame yet | true=已解析到一帧有效数据；false=暂无有效帧
 * @note Invalid lines (e.g. residual OK) are ignored and reading continues | 无效行（如残留OK）被忽略并继续读取
 */
static bool libOpenIMU_TryParseFrame(void)
{
    char line[LIBOPENIMU_LINE_BUF_SIZE];

    while (libOpenIMU_RxReadLine(line, sizeof(line)))
    {
        if (libOpenIMU_ParseFrame(line))
        {
            // libOpenIMU_PrintFrame();
            return true;
        }
        /* 无效行（如残留 OK）忽略，继续读 */
    }
    return false;
}
/* === 二进制（HEX）格式解析 === */

/**
 * @brief Convert 4 bytes to float in little-endian order | 按小端序将4字节转换为float
 * @details Byte-order safe and independent of the host endianness | 跨平台安全，不依赖主机字节序
 * @param p Pointer to 4 bytes of little-endian float data | 4字节小端float数据指针
 * @return The converted float value | 转换后的float值
 */
static float libOpenIMU_BytesToFloatLE(const uint8_t *p)
{
    float f;
    uint8_t *dst = (uint8_t *)&f;

    dst[0] = p[0];
    dst[1] = p[1];
    dst[2] = p[2];
    dst[3] = p[3];
    return f;
}

/**
 * @brief Parse binary-format frame data | 解析二进制格式帧数据
 * @details Contains only little-endian floats of the IMU_rawType-selected tokens, no trailer | 仅含IMU_rawType选中token的小端float，无帧尾
 * @param data Pointer to the raw frame bytes | 原始帧数据指针
 * @return void
 * @note Order matches the fixed token order (attitude → accel_raw → accel_cali → gyro_raw → gyro_cali → mag_raw → mag_cali) | 顺序与固定token顺序一致
 */
static void libOpenIMU_ParseHexFrameData(libOpenIMU_Frame *pFrame, const uint8_t *data)
{
    float values[LIBOPENIMU_FRAME_FLOAT_CNT_MAX];
    uint32_t off = 0;
    int idx = 0;

    /* 按帧内 float 总数（frameFloatCount）读取 little-endian float */
    for (uint8_t i = 0; i < sLibOpenIMU->frameFloatCount; i++)
    {
        values[i] = libOpenIMU_BytesToFloatLE(data + off);
        off += 4;
    }

    libOpenIMU_FrameStamp(pFrame);

    /* 按固定 token 顺序分发到被选中组，未选中组保持 0 */
    libOpenIMU_DispatchTokens(values, &idx, pFrame);
}

/**
 * @brief Plausibility check of a decoded HEX frame candidate | HEX 候选帧物理合理性校验
 * @details HEX framing has no header/trailer, so any stray byte shifts the
 *          alignment and would forever yield garbage. Checks that the selected
 *          groups are finite and within physical bounds; used for byte-wise
 *          resynchronization. | HEX 定帧无帧头帧尾，任何残留/丢失字节都会永久错位。
 *          校验被选中组数值有限且在物理范围内，用于逐字节滑动重同步
 * @param pFrame Candidate frame | 候选帧
 * @return true = plausible; false = misaligned garbage | true=合理；false=错位垃圾数据
 */
static bool libOpenIMU_HexFramePlausible(const libOpenIMU_Frame *pFrame)
{
    const IMU_rawType rt = sLibOpenIMU->IMU_rawType;
    const float *f;

    /* NaN 检测（x != x）+ 各被选组幅值平方上界（同时排除 inf 与离谱值） */
    if (rt & ( IMU_QUAT_BASE | IMU_QUAT_ADDITIONAL ))
    {
        float n2 = 0.0f;
        /* 姿态 token 互斥：按被选 token 取对应的专属字段 */
        const float *q = ( rt & IMU_QUAT_BASE ) ? pFrame->quat_base : pFrame->quat_additional;

        for (uint8_t i = 0U; i < 4U; i++)
        {
            f = &q[i];
            if (( *f != *f ) || ( *f > 8.0f ) || ( *f < -8.0f ))
            {
                return false;
            }
            n2 += *f * *f;
        }
        if (( n2 < 0.04f ) || ( n2 > 4.0f )) /* |norm| 需在 0.2 ~ 2 */
        {
            return false;
        }
    }
    if (rt & ( IMU_EULER_BASE | IMU_EULER_ADDITIONAL ))
    {
        const float *e = ( rt & IMU_EULER_BASE ) ? pFrame->euler_base : pFrame->euler_additional;

        for (uint8_t i = 0U; i < 3U; i++)
        {
            f = &e[i];
            if (( *f != *f ) || ( *f > 400.0f ) || ( *f < -400.0f ))
            {
                return false;
            }
        }
    }
    if (rt & ( IMU_ACCEL_RAW | IMU_ACCEL_CALI ))
    {
        const float *a = ( rt & IMU_ACCEL_RAW ) ? pFrame->accel_raw : pFrame->accel_cali;
        float n2 = 0.0f;

        for (uint8_t i = 0U; i < 3U; i++)
        {
            if (( a[i] != a[i] ) || ( a[i] > 100.0f ) || ( a[i] < -100.0f ))
            {
                return false;
            }
            n2 += a[i] * a[i];
        }
        if (n2 > 400.0f) /* 合成幅值 ≤ 20 g */
        {
            return false;
        }
    }
    if (rt & ( IMU_GYRO_RAW | IMU_GYRO_CALI ))
    {
        const float *g = ( rt & IMU_GYRO_RAW ) ? pFrame->gyro_raw : pFrame->gyro_cali;
        float n2 = 0.0f;

        for (uint8_t i = 0U; i < 3U; i++)
        {
            if (( g[i] != g[i] ) || ( g[i] > 4000.0f ) || ( g[i] < -4000.0f ))
            {
                return false;
            }
            n2 += g[i] * g[i];
        }
        if (n2 > 4.0e6f) /* 合成幅值 ≤ 2000 dps */
        {
            return false;
        }
    }
    if (rt & ( IMU_MAG_RAW | IMU_MAG_CALI ))
    {
        const float *m = ( rt & IMU_MAG_RAW ) ? pFrame->mag_raw : pFrame->mag_cali;
        float n2 = 0.0f;

        for (uint8_t i = 0U; i < 3U; i++)
        {
            if (( m[i] != m[i] ) || ( m[i] > 2000.0f ) || ( m[i] < -2000.0f ))
            {
                return false;
            }
            n2 += m[i] * m[i];
        }
        if (n2 > 1.0e6f) /* 合成幅值 ≤ 1000 µT */
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief Receive and parse one binary-format frame | 接收并解析一帧二进制格式数据
 * @details Frame length is dynamic per IMU_rawType (hexFrameBytes), no header or
 *          trailer marker. A candidate frame is first decoded into a temporary
 *          frame and plausibility-checked; on failure the head byte is dropped
 *          and alignment retried (byte-wise resync), so stray bytes or lost
 *          bytes self-heal instead of corrupting every following frame. |
 *          帧长按IMU_rawType动态（hexFrameBytes），无帧头帧尾。候选帧先解码到
 *          临时帧并做合理性校验，不合法则丢弃头部1字节重试对齐（逐字节重同步），
 *          残留/丢失字节可自愈而不会污染后续所有帧
 * @return true = one valid frame was parsed; false = frame not yet complete | true=已解析到一帧有效数据；false=暂未收满一帧
 * @note Binary data may contain 0x0A, so line parsing cannot be used; framing must be by dynamic length | 二进制数据可能含0x0A，不能走行解析，必须按动态帧长定帧
 */
static bool libOpenIMU_TryParseHexFrame(void)
{
    /* 帧长按 IMU_rawType 动态生成（hexFrameBytes = 选中 float 个数 × 4，无帧头/帧尾） */
    const uint32_t hexFrameDataBytes = sLibOpenIMU->hexFrameBytes;
    libOpenIMU_Frame candidate;

    /* 1) 搬入原始字节（不做行解析） */
    libOpenIMU_RxAccumulateBytes();

    /* 2) 按动态帧长定帧（仅含被选中组），收满一帧候选即解析校验 */
    if (sLibOpenIMU->rxLen >= hexFrameDataBytes)
    {
        libOpenIMU_memset(&candidate, 0, sizeof(candidate));
        libOpenIMU_ParseHexFrameData(&candidate, sLibOpenIMU->rxBuf);

        if (libOpenIMU_HexFramePlausible(&candidate))
        {
            sLibOpenIMU->frame = candidate;
            sLibOpenIMU->frameValid = true;
            sLibOpenIMU->lastFrameTickMs = candidate.timestampMs;
            sLibOpenIMU->rxLen -= hexFrameDataBytes;
            libOpenIMU_memmove(sLibOpenIMU->rxBuf, sLibOpenIMU->rxBuf + hexFrameDataBytes, sLibOpenIMU->rxLen);
            return true;
        }

        /* 候选帧不合理：帧对齐错位，丢弃头部 1 字节重新同步（等待后续字节继续尝试） */
        sLibOpenIMU->rxLen--;
        libOpenIMU_memmove(sLibOpenIMU->rxBuf, sLibOpenIMU->rxBuf + 1, sLibOpenIMU->rxLen);
        return false;
    }
    return false;
}

/**
 * @brief Steady state: send AT+requestFrame and wait ≤3ms for one frame | 稳态：发送AT+requestFrame并在≤3ms内等待并解析一帧
 * @details HEX mode additionally frames by response burst: the requestFrame
 *          protocol is strictly 1 request → 1 response frame, so a quiet gap
 *          (no new byte for LIBOPENIMU_FRAME_QUIET_US) marks the end of the
 *          response packet. A burst that ends without a valid frame is dropped
 *          entirely (never carried across bursts), so stray/lost bytes cannot
 *          contaminate the next response. | HEX 模式按应答突发定帧：requestFrame
 *          协议严格 1 请求→1 应答帧，安静超过 LIBOPENIMU_FRAME_QUIET_US 即视为
 *          本应答包结束；包尾仍未凑满/未通过校验则整包丢弃（不跨包保留），
 *          残留/丢失字节不会污染下一次应答
 * @return void
 * @note Wait window is LIBOPENIMU_FRAME_TIMEOUT_MS | 等待窗口为LIBOPENIMU_FRAME_TIMEOUT_MS
 * @note Records lastHostTxStartUs / lastSlaveRxUs / lastRttUs (µs) on each
 *       successfully parsed response; onRxComplete fires once as soon as new
 *       bytes are detected in the UART RX buffer, before any parsing | 每次成功
 *       解析应答时记录主机发送起始时刻、收到回复时刻与两者时间差（µs）；
 *       onRxComplete 在检测到 UART RX 缓冲区有新字节时（解析前）触发一次
 */
static void libOpenIMU_RequestFrame(void)
{
    uint64_t startUs;
    uint64_t lastRxUs;
    uint64_t txStartUs;
    bool rxPulsed = false;

    /* 记录最近一次主机发送数据包的起始时间（µs） */
    txStartUs = sLibOpenIMU_IO->getUs();
    sLibOpenIMU->lastHostTxStartUs = txStartUs;
    libOpenIMU_SendCmd(LIBOPENIMU_CMD_REQUEST_FRAME);

    startUs = txStartUs;
    lastRxUs = startUs;
    do
    {
        /* 不搬运、不解析：仅检测 UART 接收缓冲区已有新消息，
         * 在 TryParseFrame / TryParseHexFrame 之前先输出一次 onRxComplete 脉冲；
         * 每次请求只触发一次，避免同一突发重复打脉冲。 */
        if (!rxPulsed && (sLibOpenIMU_IO->rxAvailable() > 0U))
        {
            rxPulsed = true;
            if (sLibOpenIMU_IO->onRxComplete != NULL)
            {
                sLibOpenIMU_IO->onRxComplete();
            }
        }
        if (sLibOpenIMU->uploadFormat == LIBOPENIMU_UPLOAD_FORMAT_STRING)
        {
            if (libOpenIMU_TryParseFrame())
            {
                sLibOpenIMU->lastSlaveRxUs = sLibOpenIMU_IO->getUs();
                sLibOpenIMU->lastRttUs = sLibOpenIMU->lastSlaveRxUs - txStartUs;
                return;
            }
        }
        else
        {
            const uint16_t rxLenBefore = sLibOpenIMU->rxLen;

            if (libOpenIMU_TryParseHexFrame())
            {
                sLibOpenIMU->lastSlaveRxUs = sLibOpenIMU_IO->getUs();
                sLibOpenIMU->lastRttUs = sLibOpenIMU->lastSlaveRxUs - txStartUs;
                return;
            }
            if (sLibOpenIMU->rxLen != rxLenBefore)
            {
                /* 本轮有新字节：刷新突发计时 */
                lastRxUs = sLibOpenIMU_IO->getUs();
            }
            else if ((sLibOpenIMU->rxLen > 0U) &&
                     (libOpenIMU_TmrElapsedUs(lastRxUs) >= LIBOPENIMU_FRAME_QUIET_US))
            {
                /* 突发（应答包）已结束但未凑满/未通过校验：整包丢弃，
                 * 下一请求的应答从干净对齐开始 */
                sLibOpenIMU->rxLen = 0U;
            }
        }
    } while (libOpenIMU_TmrElapsedUs(startUs) < (LIBOPENIMU_FRAME_TIMEOUT_MS * 1000));

    /* 应答窗口超时仍有残留：整包丢弃，避免污染下一次应答 */
    sLibOpenIMU->rxLen = 0U;
}

/**
 * @brief Device discovery: non-blocking per-baudrate AT probe | 设备发现：非阻塞逐波特率AT探测
 * @details Used at boot and on steady-state data timeout (module power loss /
 *          baudrate change). Each Poll advances the probe by one step:
 *          switch host baud -> drain RX -> send AT\r\n -> wait OK for
 *          LIBOPENIMU_BAUD_DETECT_TIMEOUT_MS. On OK the candidate baudrate is
 *          adopted and the machine proceeds to SET_CONFIG_MODE. Candidates
 *          start from the last known baudrate (module baud persists across
 *          power cycles) and wrap through all supported values; a full failed
 *          sweep restarts from the first candidate (device offline). |
 *          开机与稳态数据超时恢复共用。每次 Poll 推进一步：切主机波特率 →
 *          排空 RX → 发 AT\r\n → 等 OK（LIBOPENIMU_BAUD_DETECT_TIMEOUT_MS）。
 *          命中即采用该波特率并进入 SET_CONFIG_MODE。候选从上一次已知波特率
 *          开始（模组波特率断电保持），依次轮询全部支持值；整轮失败则从头
 *          继续探测（设备离线）
 * @return void
 * @note Requires libOpenIMU_IO.setBaudrate; without it the machine proceeds
 *       with the current baudrate unchanged. | 需 setBaudrate 回调；未提供时
 *       保持当前波特率直接进入后续配置
 */
static void libOpenIMU_InitStepDetectBaudrate(void)
{
    char line[LIBOPENIMU_LINE_BUF_SIZE];

    libOpenIMU_memset(line, 0, sizeof(line));

    /* 未提供波特率切换回调：无法探测，保持当前波特率直接进入配置 */
    if (sLibOpenIMU_IO->setBaudrate == NULL)
    {
        LIBOPENIMU_LOG("baud detect skipped: setBaudrate not provided.\r\n");
        sLibOpenIMU->baud = LIBOPENIMU_BAUD_UNKNOWN;
        libOpenIMU_SetState(LIBOPENIMU_STATE_SET_CONFIG_MODE);
        return;
    }

    if (!sLibOpenIMU->cmdPending)
    {
        /* 本轮：切换主机到候选波特率，排空旧波特率残留，发 AT 探测 */
        sLibOpenIMU_IO->setBaudrate(libOpenIMU_BaudValue[sLibOpenIMU->baudStep]);
        libOpenIMU_DrainRx();
        libOpenIMU_SendCmd(LIBOPENIMU_CMD_AT);
        sLibOpenIMU->lastCmdSendMs = sLibOpenIMU_IO->getTickMs();
        sLibOpenIMU->cmdPending = true;
        sLibOpenIMU->stateStartMs = sLibOpenIMU->lastCmdSendMs;
        return;
    }

    /* 等待候选波特率下的 OK 应答（libOpenIMU_RxReadLine 已剥 CRLF） */
    while (libOpenIMU_RxReadLine(line, sizeof(line)))
    {
        if (libOpenIMU_strcmp(line, "OK") == 0)
        {
            sLibOpenIMU->baud = (libOpenIMU_BaudRate)sLibOpenIMU->baudStep;
            LIBOPENIMU_LOG("baud detected: %lu\r\n",
                   (unsigned long)libOpenIMU_BaudValue[sLibOpenIMU->baudStep]);
            libOpenIMU_SetState(LIBOPENIMU_STATE_SET_CONFIG_MODE);
            return;
        }
        /* 其他行（乱码/非 OK 响应）忽略 */
    }

    /* 单档探测超时：切下一候选（整轮失败则从头继续探测，直到设备上线） */
    if (sLibOpenIMU_IO->getTickMs() - sLibOpenIMU->stateStartMs >= LIBOPENIMU_BAUD_DETECT_TIMEOUT_MS)
    {
        LIBOPENIMU_LOG("baud probe failed: no OK response @ %lu\r\n",
               (unsigned long)libOpenIMU_BaudValue[sLibOpenIMU->baudStep]);
        sLibOpenIMU->cmdPending = false;
        sLibOpenIMU->baudStep++;
        if (sLibOpenIMU->baudStep >= (uint8_t)LIBOPENIMU_BAUD_COUNT)
        {
            sLibOpenIMU->baudStep = 0U;
        }
    }
}

/**
 * @brief Initialize the module and reset the state machine to INIT | 初始化模块并复位状态机到INIT
 * @details Resets the runtime state; baudrate discovery runs non-blocking in
 *          the DETECT_BAUDRATE state after the first Poll calls (no blocking
 *          probe inside Init). | 复位运行状态；波特率探测在首次 Poll 后由
 *          DETECT_BAUDRATE 状态非阻塞执行（Init 内不阻塞探测）
 * @param pIo Platform IO abstraction (time, UART read/write) | 平台IO抽象（时间与串口读写回调）
 * @param pInst Module state instance to operate on | 模块运行状态实例
 * @param uploadFormat Upload format (string or hex) | 上传格式（字符串或十六进制）
 * @param IMU_rawType Selected data-group bitmask | 上传内容组合位域
 * @param targetBaud Target baudrate; LIBOPENIMU_BAUD_UNKNOWN keeps the detected value | 目标波特率；LIBOPENIMU_BAUD_UNKNOWN表示保持探测值
 * @return void
 * @note Requires the underlying UART6 to be initialized before calling | 调用前需完成底层串口（UART6）初始化
 */
void libOpenIMU_Init(libOpenIMU_IO *pIo, libOpenIMU_TypeDef *pInst, libOpenIMU_UploadFormat uploadFormat, IMU_rawType IMU_rawType, libOpenIMU_BaudRate targetBaud)
{
    sLibOpenIMU_IO = pIo;
    sLibOpenIMU = pInst;
    libOpenIMU_memset(sLibOpenIMU, 0, sizeof(*sLibOpenIMU));
    sLibOpenIMU->uploadFormat = uploadFormat;

    /* 保存上传内容组合并计算期望帧长（未选中组在帧内保持 0）；
     * 姿态 token 必须由调用方显式指定（无通用意图位），驱动不读取 algFilterType */
    sLibOpenIMU->IMU_rawType = IMU_rawType;
    libOpenIMU_ResolveUploadFormat(IMU_rawType);

    /* 保存目标波特率（UNKNOWN=不更改，保持探测值）；SET_BAUDRATE 状态按此配置模组波特率 */
    sLibOpenIMU->targetBaud = targetBaud;

    /* 主机端初始化完成标志（仅表示实例/IO 就绪，不代表从机在线）；
     * 实时数据帧打印开关默认关闭（AT+IMUDATA 运行期开启） */
    sLibOpenIMU->hostInited = 1U;
    sLibOpenIMU->dataPrintEnable = 0U;
    sLibOpenIMU->ledBlinkEnable = 0U;

    libOpenIMU_SetState(LIBOPENIMU_STATE_INIT);
}

/**
 * @brief State machine advance, called every loop by IMUSample_task | 状态机推进（由IMUSample_task每轮调用）
 * @return LIBOPENIMU_OK 本轮处理正常；LIBOPENIMU_ERR_NO_MEMORY 初始化期临时缓冲
 *         分配失败（本轮被跳过，后续自动重试；错误码同时记录于 lastError）
 * @note Must be called periodically | 需周期性调用
 */
libOpenIMU_Error libOpenIMU_Poll(void)
{
    libOpenIMU_Error ret = LIBOPENIMU_OK;

    switch (sLibOpenIMU->state)
    {
    case LIBOPENIMU_STATE_INIT:
        /* 上电/启动等待已由移植层 libOpenIMU_Portable_Init（bootInitDelayMs）完成，
         * 进入设备发现阶段：非阻塞逐波特率探测（也作为数据超时的恢复入口） */
        libOpenIMU_SetState(LIBOPENIMU_STATE_DETECT_BAUDRATE);
        break;

    case LIBOPENIMU_STATE_DETECT_BAUDRATE:
        libOpenIMU_InitStepDetectBaudrate();
        break;

    case LIBOPENIMU_STATE_SET_BAUDRATE:
        libOpenIMU_InitStepSetBaudrate();
        break;

    case LIBOPENIMU_STATE_SET_CONFIG_MODE:
    case LIBOPENIMU_STATE_SET_UPLOADFORMAT:
    case LIBOPENIMU_STATE_VERIFY_UPLOADFORMAT:
    case LIBOPENIMU_STATE_SET_REQUEST_MEASUREMENT:
        ret = libOpenIMU_InitStep();
        break;

    case LIBOPENIMU_STATE_SET_LED_OFF:
        /* 运行期开启闪烁：若尚未离开该状态，直接跳过 SETLED=OFF */
        if (sLibOpenIMU->ledBlinkEnable != 0U)
        {
            /* 可能已有 SETLED=OFF 命令在途：丢弃其残余应答，避免误当作下一步的 OK */
            libOpenIMU_DrainRx();
            libOpenIMU_SetState(LIBOPENIMU_STATE_SET_UPLOADFORMAT);
            break;
        }
        ret = libOpenIMU_InitStep();
        break;

    case LIBOPENIMU_STATE_MEASUREMENT:
        /* 数据看门狗：连续 LIBOPENIMU_DATA_TIMEOUT_MS 未解析到帧（模组断电/
         * 波特率变更等），回到设备发现阶段重新探测波特率 */
        if (sLibOpenIMU_IO->getTickMs() - sLibOpenIMU->lastFrameTickMs >= LIBOPENIMU_DATA_TIMEOUT_MS)
        {
            LIBOPENIMU_LOG("no data for %ums, re-enter device discovery.\r\n",
                   (unsigned int)LIBOPENIMU_DATA_TIMEOUT_MS);
            libOpenIMU_SetState(LIBOPENIMU_STATE_DETECT_BAUDRATE);
            break;
        }
        libOpenIMU_RequestFrame();
        break;

    default:
        libOpenIMU_SetState(LIBOPENIMU_STATE_INIT);
        break;
    }

    /* 错误码边沿统计与限频日志：非 OK 累计计数；进入错误时记录一次、
     * 恢复时记录一次，避免堆持续紧张时每轮刷屏 */
    if (ret != LIBOPENIMU_OK)
    {
        if (sLibOpenIMU->pollErrCount < 0xFFFFFFFFUL)
        {
            sLibOpenIMU->pollErrCount++;
        }
        if (sLibOpenIMU->pollErrActive == 0U)
        {
            sLibOpenIMU->pollErrActive = 1U;
            LIBOPENIMU_LOG("poll err=%u, skipped this round (auto retry), count=%lu\r\n",
                   (unsigned int)ret, sLibOpenIMU->pollErrCount);
        }
    }
    else if (sLibOpenIMU->pollErrActive != 0U)
    {
        sLibOpenIMU->pollErrActive = 0U;
        LIBOPENIMU_LOG("poll recovered, err count total=%lu\r\n",
               sLibOpenIMU->pollErrCount);
    }

    return ret;
}

/**
 * @brief Get the latest valid frame data | 获取最新有效帧数据
 * @param pFrame Output buffer for the frame; must not be NULL | 输出帧数据缓冲区，不能为NULL
 * @return true = one valid frame was copied; false = no valid frame available or bad pointer | true=已成功获取一帧有效数据；false=暂无有效帧或指针无效
 * @note The returned frame is a copy of the internal latest frame | 返回的帧为内部最新帧的拷贝
 */
bool libOpenIMU_GetFrame(libOpenIMU_Frame *pFrame)
{
    if (pFrame == NULL || !sLibOpenIMU->frameValid)
    {
        return false;
    }
    *pFrame = sLibOpenIMU->frame;
    return true;
}

/**
 * @brief Print selected data groups of a frame per the configured IMU_rawType | 按配置的IMU_rawType打印帧内被选中的数据组
 * @param pFrame Frame to print; must not be NULL | 待打印帧指针，不能为NULL
 * @details Prints only the groups selected in the configured IMU_rawType, with
 *          group names identical to the IMU_rawType_e tokens
 *          (quat_base/quat_additional/euler_base/euler_additional/accel_raw/
 *          accel_cali/gyro_raw/gyro_cali/mag_raw/mag_cali), separated by " | ".
 *          Units: euler in deg, accel in g, gyro in dps, mag in uT.
 *          No prefix and no newline are printed, so callers can prepend their
 *          own timestamp/tag and append "\r\n". | 仅打印IMU_rawType选中的数据组，组名与IMU_rawType_e token一致，组间以" | "分隔；不带前缀与换行，调用方自行补时间戳前缀与"\r\n"
 */
void libOpenIMU_PrintFrameGroups( const libOpenIMU_Frame *pFrame )
{
    const IMU_rawType rt = sLibOpenIMU->IMU_rawType;
    int sep = 0;

    if ( pFrame == NULL )
    {
        return;
    }

    if ( rt & IMU_QUAT_BASE )
    {
        printf( "%squat_base:w=%.4f x=%.4f y=%.4f z=%.4f",
                ( sep++ ) ? " | " : "",
                pFrame->quat_base[0], pFrame->quat_base[1],
                pFrame->quat_base[2], pFrame->quat_base[3] );
    }
    if ( rt & IMU_QUAT_ADDITIONAL )
    {
        printf( "%squat_additional:w=%.4f x=%.4f y=%.4f z=%.4f",
                ( sep++ ) ? " | " : "",
                pFrame->quat_additional[0], pFrame->quat_additional[1],
                pFrame->quat_additional[2], pFrame->quat_additional[3] );
    }
    if ( rt & IMU_EULER_BASE )
    {
        printf( "%seuler_base:x=%.3f y=%.3f z=%.3f",
                ( sep++ ) ? " | " : "",
                pFrame->euler_base[0], pFrame->euler_base[1],
                pFrame->euler_base[2] );
    }
    if ( rt & IMU_EULER_ADDITIONAL )
    {
        printf( "%seuler_additional:x=%.3f y=%.3f z=%.3f",
                ( sep++ ) ? " | " : "",
                pFrame->euler_additional[0], pFrame->euler_additional[1],
                pFrame->euler_additional[2] );
    }
    if ( rt & IMU_ACCEL_RAW )
    {
        printf( "%saccel_raw:x=%.3f y=%.3f z=%.3f",
                ( sep++ ) ? " | " : "",
                pFrame->accel_raw[0], pFrame->accel_raw[1],
                pFrame->accel_raw[2] );
    }
    if ( rt & IMU_ACCEL_CALI )
    {
        printf( "%saccel_cali:x=%.3f y=%.3f z=%.3f",
                ( sep++ ) ? " | " : "",
                pFrame->accel_cali[0], pFrame->accel_cali[1],
                pFrame->accel_cali[2] );
    }
    if ( rt & IMU_GYRO_RAW )
    {
        printf( "%sgyro_raw:x=%.3f y=%.3f z=%.3f",
                ( sep++ ) ? " | " : "",
                pFrame->gyro_raw[0], pFrame->gyro_raw[1],
                pFrame->gyro_raw[2] );
    }
    if ( rt & IMU_GYRO_CALI )
    {
        printf( "%sgyro_cali:x=%.3f y=%.3f z=%.3f",
                ( sep++ ) ? " | " : "",
                pFrame->gyro_cali[0], pFrame->gyro_cali[1],
                pFrame->gyro_cali[2] );
    }
    if ( rt & IMU_MAG_RAW )
    {
        printf( "%smag_raw:x=%.3f y=%.3f z=%.3f",
                ( sep++ ) ? " | " : "",
                pFrame->mag_raw[0], pFrame->mag_raw[1],
                pFrame->mag_raw[2] );
    }
    if ( rt & IMU_MAG_CALI )
    {
        printf( "%smag_cali:x=%.3f y=%.3f z=%.3f",
                ( sep++ ) ? " | " : "",
                pFrame->mag_cali[0], pFrame->mag_cali[1],
                pFrame->mag_cali[2] );
    }
}

/**
 * @brief Print the latest valid frame data (debug) | 打印最新有效帧数据（调试用）
 * @details Prefixes "[OpenIMU] t=<ms>" then prints the selected groups via
 *          libOpenIMU_PrintFrameGroups(), ends with "\r\n". | 前缀 "[OpenIMU] t=<ms>"，经 libOpenIMU_PrintFrameGroups() 打印选中数据组，以 "\r\n" 结尾
 */
void libOpenIMU_PrintFrame(void)
{
    if ( !sLibOpenIMU->frameValid )
    {
        printf( "[OpenIMU] no valid frame yet\r\n" );
        return;
    }

    printf( "[OpenIMU] t=%lu ", (unsigned long)sLibOpenIMU->frame.timestampMs );
    libOpenIMU_PrintFrameGroups( &sLibOpenIMU->frame );
    printf( "\r\n" );
}

