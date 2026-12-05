/**
 * @file    libopenimu.h
 * @brief   OpenIMU BNO086 模组（UART6）协议驱动
 * @details 提供 OpenIMU BNO086 模组通过 UART6 进行协议驱动的初始化、轮询、
 *          帧获取与帧打印接口。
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
#ifndef __LIBOPENIMU_H
#define __LIBOPENIMU_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <limits.h>
#include <stdbool.h>
#include <ctype.h>
#include <math.h>
#include <assert.h>

/** @name 枚举类型定义
 * @{
 */

/** @brief OpenIMU 旋转矢量算法类型（决定四元数 token：XFPK_Base→quat_base，XFPK_Additional→quat_additional） */
typedef enum {
	XFPK_Base = 0,        /**< 游戏旋转矢量（仅陀螺仪+加速度计，对应 quat_base） */
	XFPK_Additional = 1   /**< 标准旋转矢量（陀螺仪+加速度计+磁力计，默认，对应 quat_additional） */
}XFPK_Type;

/** @brief OpenIMU 上传格式（经 libOpenIMU_Init 参数指定，替代编译期宏） */
typedef enum {
	LIBOPENIMU_UPLOAD_FORMAT_STRING = 0,  /**< 字符串（CSV，float 个数随 IMU_rawType 变化） */
	LIBOPENIMU_UPLOAD_FORMAT_HEX = 1      /**< 二进制 JustFloat（帧长随 IMU_rawType 变化） */
}libOpenIMU_UploadFormat;

/** @brief OpenIMU 上传内容位域（按 bit 自由组合，经 libOpenIMU_Init 参数指定）
 * 位掩码决定上传哪几组数据，按新 AT+UPLOADFORMAT 格式映射为模组 token，可任意按位或组合：
 *   姿态 token（互斥，必须显式选一个）：quat_base / quat_additional / euler_base / euler_additional
 *   附加传感器：accel/gyro/mag 的 raw 与 cali
 */
typedef enum IMU_rawType_e {
	IMU_RAW_QUAT_BASE        = ( 1 << 0 ),  /**< 游戏旋转矢量四元数 quat_base（4 个 float） */
	IMU_RAW_QUAT_ADDITIONAL  = ( 1 << 1 ),  /**< 标准旋转矢量四元数 quat_additional（4 个 float） */
	IMU_RAW_EULER_BASE       = ( 1 << 2 ),  /**< 游戏旋转矢量欧拉角 euler_base（3 个 float） */
	IMU_RAW_EULER_ADDITIONAL = ( 1 << 3 ),  /**< 标准旋转矢量欧拉角 euler_additional（3 个 float） */
	IMU_RAW_ACCEL_RAW        = ( 1 << 4 ),  /**< 加速度计原始值 accel_raw（3 个 float） */
	IMU_RAW_ACCEL_CALI       = ( 1 << 5 ),  /**< 加速度计校准值 accel_cali（3 个 float） */
	IMU_RAW_GYRO_RAW         = ( 1 << 6 ),  /**< 陀螺仪原始值 gyro_raw（3 个 float） */
	IMU_RAW_GYRO_CALI        = ( 1 << 7 ),  /**< 陀螺仪校准值 gyro_cali（3 个 float） */
	IMU_RAW_MAG_RAW          = ( 1 << 8 ),  /**< 磁力计原始值 mag_raw（3 个 float） */
	IMU_RAW_MAG_CALI         = ( 1 << 9 ),  /**< 磁力计校准值 mag_cali（3 个 float） */
	IMU_RAW_ALL              = ( IMU_RAW_QUAT_ADDITIONAL | IMU_RAW_ACCEL_CALI | IMU_RAW_GYRO_CALI | IMU_RAW_MAG_CALI )  /**< 全量（quat_additional + cali 三件套） */
}IMU_rawType;

/** @def IMU_RAW_ATTITUDE_MASK
 * @brief 显式姿态 token 位掩码（互斥，只能选一个）
 */
#define IMU_RAW_ATTITUDE_MASK ( IMU_RAW_QUAT_BASE | IMU_RAW_QUAT_ADDITIONAL | IMU_RAW_EULER_BASE | IMU_RAW_EULER_ADDITIONAL )

/** @brief OpenIMU 模组支持的 UART 波特率（与 AT+UARTCFG 取值一致） */
typedef enum {
	LIBOPENIMU_BAUD_115200  = 0,  /**< 115200 */
	LIBOPENIMU_BAUD_230400  = 1,  /**< 230400 */
	LIBOPENIMU_BAUD_256000  = 2,  /**< 256000 */
	LIBOPENIMU_BAUD_460800  = 3,  /**< 460800 */
	LIBOPENIMU_BAUD_921600  = 4,  /**< 921600 */
	LIBOPENIMU_BAUD_1000000 = 5,  /**< 1000000 */
	LIBOPENIMU_BAUD_1500000 = 6,  /**< 1500000 */
	LIBOPENIMU_BAUD_2000000 = 7,  /**< 2000000 */
	LIBOPENIMU_BAUD_3000000 = 8,  /**< 3000000 */
	LIBOPENIMU_BAUD_UNKNOWN  = 9  /**< 未探测到/未知（探测失败） */
}libOpenIMU_BaudRate;

/** @brief OpenIMU 开机初始化状态机 */
typedef enum {
	LIBOPENIMU_STATE_INIT                    = 0,  /*!< 上电/复位后初始，等待模组启动完成 */
	LIBOPENIMU_STATE_SET_CONFIG_MODE         = 1,  /*!< 发送 AT+MODE=config，等待 OK */
	LIBOPENIMU_STATE_SET_BAUDRATE            = 2,  /*!< 按目标波特率配置模组波特率（可选，AT+UARTCFG） */
	LIBOPENIMU_STATE_SET_LED_OFF             = 3,  /*!< 发送 AT+SETLED=OFF，关闭状态 LED */
	LIBOPENIMU_STATE_SET_UPLOADFORMAT        = 4,  /*!< 发送 AT+UPLOADFORMAT=string,quat_additional,accel_cali,gyro_cali,mag_cali，等待 OK */
	LIBOPENIMU_STATE_VERIFY_UPLOADFORMAT     = 5,  /*!< 发送 AT+UPLOADFORMAT=?，校验上传格式生效 */
	LIBOPENIMU_STATE_SET_REQUEST_MEASUREMENT = 6,  /*!< 发送 AT+MODE=requestMeasurement，等待 OK */
	LIBOPENIMU_STATE_MEASUREMENT             = 7,  /*!< 稳态：AT+requestFrame 逐帧请求并解析 */
	LIBOPENIMU_STATE_DETECT_BAUDRATE         = 8   /*!< 设备发现：非阻塞逐波特率发 AT\\r\\n 探测设备是否在线（开机与数据超时恢复共用） */
}libOpenIMU_State;

/** @brief 库函数执行错误码
 * @details 动态内存（初始化期临时缓冲）分配失败等执行错误通过该码上报；
 *          libOpenIMU_Poll 返回最近一次执行的错误码，亦可经
 *          libOpenIMU_GetLastError() 随时查询。
 */
typedef enum {
	LIBOPENIMU_OK          = 0,  /*!< 执行成功 */
	LIBOPENIMU_ERR_NO_MEMORY = 1, /*!< 堆内存不足：初始化期临时缓冲（行缓冲/校验串）分配失败，本轮处理被跳过，库将在后续 Poll 中自动重试 */
}libOpenIMU_Error;

/** @} */

/** @name 结构体类型定义
 * @{
 */

/** @brief OpenIMU BNO086 一帧已解析数据 */
#pragma pack(1)
typedef struct
{
	uint32_t timestampMs;        /*!< 接收到该帧的时间 ms */
	float    quat_wxyz[4];       /*!< 四元数 w,x,y,z（quat_base / quat_additional） */
	float    euler_deg[3];       /*!< 欧拉角 x,y,z（°）（euler_base / euler_additional） */
	float    accel_raw_g[3];     /*!< 加速度计原始值 x,y,z（g） */
	float    accel_g[3];         /*!< 加速度计校准值 x,y,z（g） */
	float    gyro_raw_dps[3];    /*!< 陀螺仪原始值 x,y,z（°/s） */
	float    gyro_dps[3];        /*!< 陀螺仪校准值 x,y,z（°/s） */
	float    mag_raw_uT[3];      /*!< 磁力计原始值 x,y,z（µT） */
	float    mag_uT[3];          /*!< 磁力计校准值 x,y,z（µT） */
}libOpenIMU_Frame;
#pragma pack()

/** @brief 平台抽象：时间（ms/us）、串口读写与模组电源控制
 * 由 portable 层实现并通过 libOpenIMU_Init 传入
 */
#pragma pack(1)
typedef struct
{
	uint32_t ( *getTickMs )( void );                     /*!< 获取当前毫秒（支持 32 位回绕） */
	uint64_t ( *getUs )( void );                         /*!< 获取当前微秒（64 位单调递增，自开机起累计，不做 32 位截断） */
	void ( *delayMs )( uint32_t ms );                    /*!< 延时等待（ms），基于 getTickMs 计时，由移植层实现 */
	uint32_t ( *rxAvailable )( void );                   /*!< 串口可读字节数 */
	uint32_t ( *read )( uint8_t *pBuf, uint32_t len );   /*!< 串口读，返回实际读取字节数 */
	uint32_t ( *write )( const uint8_t *pData, uint32_t len ); /*!< 串口写 */
	void ( *setBaudrate )( uint32_t baud );              /*!< 主机串口波特率切换（波特率探测用），由移植层实现 */
	void ( *powerOn )( void );                           /*!< 模组电源开启，由移植层实现 */
	void ( *powerOff )( void );                          /*!< 模组电源关闭，由移植层实现 */
	uint32_t bootInitDelayMs;                            /*!< 上电后等待模组初始化完成延时（ms），默认 LIBOPENIMU_BOOT_INIT_DELAY_MS */
	XFPK_Type ( *getXfpkType )( void );                  /*!< 读取节点配置的算法滤波类型 */
}libOpenIMU_IO;
#pragma pack()

/** @def LIBOPENIMU_RX_BUF_SIZE
 * @brief UART6 接收累积缓冲大小（缓存未成行/未成帧的数据）
 * @note 必须 >= LIBOPENIMU_LINE_BUF_SIZE（192）：IMU_RAW_ALL 的 13 个浮点
 *       字符串帧在带符号/小数时可能超过 128 字节，缓冲过小会丢掉行首字节，
 *       导致 '\n' 到达时行被截断、ParseFrame 数值不足而整帧被丢弃。
 * @note 缓冲同时是 HEX 模式的定帧缓冲：缓冲满时会丢弃最旧字节（破坏帧对齐），
 *       40 字节帧 @100Hz（4KB/s）下 512 字节可吸收约 128ms 的主机阻塞/模组
 *       停顿，配合库内的候选帧校验+逐字节重同步可自愈。主机侧另有更早的
 *       DMA 环形缓冲（uart_manager，应 >= 本缓冲），两级缓冲按阻塞容忍时间配置。
 */
#define LIBOPENIMU_RX_BUF_SIZE (512)

/** @def LIBOPENIMU_BOOT_INIT_DELAY_MS
 * @brief 上电后等待模组初始化完成的延时（ms），默认 300ms
 *        承载于 libOpenIMU_IO.bootInitDelayMs，由移植层上电流程使用
 */
#define LIBOPENIMU_BOOT_INIT_DELAY_MS (500)

/** @def LIBOPENIMU_PWR_CYCLE_DELAY_MS
 * @brief 断电保持延时（ms）：移植层断开模组电源后、重新上电前的等待时间，
 *        保证模组彻底掉电复位。与上电后的 bootInitDelayMs 各自独立，互不影响。
 *        移植层若需调整电源时序应修改本宏，不要复用 bootInitDelayMs。
 */
#define LIBOPENIMU_PWR_CYCLE_DELAY_MS (100)

/** @def LIBOPENIMU_UPLOADFORMAT_BUF_SIZE
 * @brief 上传格式命令/校验串缓冲区大小
 *        按新 token 全选最大长度计（姿态 1 个 + accel/gyro/mag 的 raw/cali 共 7 个 token）：
 *        "AT+UPLOADFORMAT=string,quat_additional,accel_raw,accel_cali,gyro_raw,gyro_cali,mag_raw,mag_cali\r\n"
 *        共约 99 字节 + NUL，取 128 足够
 */
#define LIBOPENIMU_UPLOADFORMAT_BUF_SIZE (128)

/** @brief OpenIMU 模块运行状态
 * 由 portable 层实例化，指针传入 libOpenIMU_Init
 */
#pragma pack(1)
typedef struct
{
	libOpenIMU_State state;                /*!< 当前状态 */
	uint8_t retryCount;                    /*!< 当前状态重试计数 */
	uint32_t stateStartMs;                 /*!< 进入当前状态的时刻 ms */
	bool cmdPending;                       /*!< 当前状态已发送命令，等待响应 */
	bool formatSeen;                       /*!< 校验状态：已看到期望的 +UploadFormat 行 */
	bool frameValid;                       /*!< 最新帧是否有效 */
	libOpenIMU_UploadFormat uploadFormat;  /*!< 上传格式（libOpenIMU_Init 参数传入） */
	IMU_rawType IMU_rawType;               /*!< 上传内容组合位域（libOpenIMU_Init 参数传入，经安全回退归一化） */
	uint8_t frameFloatCount;               /*!< 期望 float 个数 = Σ 选中组 float 数 */
	uint16_t hexFrameBytes;                /*!< 二进制帧字节数 = frameFloatCount * 4 */
	libOpenIMU_BaudRate baud;              /*!< 探测到的模组当前波特率（DETECT_BAUDRATE 状态探测确定） */
	libOpenIMU_BaudRate targetBaud;        /*!< 目标波特率（libOpenIMU_Init 参数传入；UNKNOWN=不更改，保持探测值） */
	uint8_t baudStep;                      /*!< SET_BAUDRATE 状态多步序列子步计数 / DETECT_BAUDRATE 状态当前探测候选索引 */
	uint32_t lastCmdSendMs;                /*!< 上一次向模组发送命令的时间 ms（非 MEASUREMENT 发送间隔节流用） */
	uint32_t lastFrameTickMs;              /*!< 最近一次成功解析到帧的时刻 ms（稳态数据超时恢复用） */
	libOpenIMU_Frame frame;                /*!< 最新有效帧 */
	uint8_t rxBuf[LIBOPENIMU_RX_BUF_SIZE]; /*!< UART6 接收累积缓冲 */
	uint16_t rxLen;                        /*!< 累积缓冲有效长度 */
	uint8_t lastError;                     /*!< 最近一次执行错误码（libOpenIMU_Error；经 GetLastError 查询） */
}libOpenIMU_TypeDef;
#pragma pack()

/** @} */

/**
 * @brief 初始化 OpenIMU 模组驱动
 * @param pIo          平台 IO 抽象（时间与串口读写回调），不能为 NULL
 * @param pInst        模块运行状态实例，不能为 NULL
 * @param uploadFormat 上传格式（字符串 CSV 或二进制 JustFloat）
 * @param IMU_rawType  上传内容组合位域（姿态 token 必须显式指定一个：quat_base/quat_additional/
 *                     euler_base/euler_additional；附加传感器按位或自由组合；IMU_RAW_ALL=全量）
 * @param targetBaud   目标波特率（传具体值如 LIBOPENIMU_BAUD_3000000 时，探测后把模组配置为该波特率；传 LIBOPENIMU_BAUD_UNKNOWN 表示不更改，保持探测值）
 * @note 需在调用本函数前完成底层串口（UART6）初始化与 setBaudrate 回调配置。
 *       波特率探测不在本函数内阻塞执行：Init 后状态机首先进入
 *       LIBOPENIMU_STATE_DETECT_BAUDRATE（非阻塞逐波特率发 AT\\r\\n 探测），
 *       命中后自动继续 config → 上传格式 → requestMeasurement 稳态。
 */
void libOpenIMU_Init(
	 libOpenIMU_IO *pIo, 
	libOpenIMU_TypeDef *pInst, 
	libOpenIMU_UploadFormat uploadFormat, 
	IMU_rawType IMU_rawType, 
	libOpenIMU_BaudRate targetBaud
 );

/**
 * @brief 轮询处理 OpenIMU 模组（状态机推进、数据接收与解析）
 * @retval LIBOPENIMU_OK          本轮处理正常
 * @retval LIBOPENIMU_ERR_NO_MEMORY 初始化期临时缓冲分配失败，本轮被跳过
 *         （命令保持 pending，后续 Poll 自动重试；亦可经 GetLastError 查询）
 * @note 需周期性调用
 */
libOpenIMU_Error libOpenIMU_Poll( void );

/**
 * @brief 查询最近一次执行的错误码（libOpenIMU_Error）
 * @retval LIBOPENIMU_OK 自上次错误清除后无错误；进入稳态 MEASUREMENT 或
 *         重新 Init 时错误码会被清零
 */
libOpenIMU_Error libOpenIMU_GetLastError( void );

/**
 * @brief 获取最新有效帧数据
 * @param pFrame 输出帧数据缓冲区，不能为 NULL
 * @retval true  已成功获取一帧有效数据
 * @retval false 暂无可用的有效帧
 */
bool libOpenIMU_GetFrame( libOpenIMU_Frame *pFrame );

/**
 * @brief 设置库运行日志打印开关（波特率探测/配置状态机/校验等非数据打印）
 * @param enable 1=打印（默认），0=关闭；数据帧打印不受此开关影响，
 *               由应用层决定是否调用 libOpenIMU_PrintFrameGroups() 等接口。
 * @note 运行期开关，不复位不持久；复位后恢复默认开启。
 */
void libOpenIMU_SetLogEnable( uint8_t enable );

/**
 * @brief 获取库运行日志打印开关（1=开，0=关）
 */
uint8_t libOpenIMU_GetLogEnable( void );

/**
 * @brief 打印最新有效帧数据（调试用）
 * @note 前缀 "[OpenIMU] t=<ms>"，按配置的 IMU_rawType 打印选中数据组，以 "\r\n" 结尾
 */
void libOpenIMU_PrintFrame( void );

/**
 * @brief 按配置的 IMU_rawType 打印帧内被选中的数据组（通用打印函数）
 * @param pFrame 待打印帧指针，不能为 NULL
 * @note 组名与 IMU_rawType_e 的 token 完全一致（quat_base/quat_additional/
 *       euler_base/euler_additional/accel_raw/accel_cali/gyro_raw/gyro_cali/
 *       mag_raw/mag_cali），仅打印被选中的组，组间以 " | " 分隔。
 *       单位：euler 为 °，accel 为 g，gyro 为 °/s，mag 为 µT。
 *       不打印前缀与换行，便于调用方自定义时间戳前缀后调用并自行补 "\r\n"。
 *       配套 libOpenIMU_PrintFrame() 内部即调用本函数。
 */
void libOpenIMU_PrintFrameGroups( const libOpenIMU_Frame *pFrame );

#ifdef __cplusplus
}
#endif

#endif /* __LIBOPENIMU_H */
