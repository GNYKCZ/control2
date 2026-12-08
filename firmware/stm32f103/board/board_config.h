/** 阅读定位：编译期实验边界的唯一集中入口：ARM默认REF/Q20、ADC250、一次250ms；host默认保持历史零参考以隔离回归。常量不等于硬件额定或已验证保护，变更物理边界需单独授权。 */
/** 本批固定参数：来自板卡连接、STM32 配置和 MT6701 协议；配置值不等于实测值。
 * 输入：编译期常量；输出：board、runtime、测试共用同一约束；不持有动态状态。 */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#define BOARD_FIRMWARE_VERSION "03-14-50" /**< 2026-12-03 14:50 Asia/Shanghai */
#ifndef CONTROL2_MODE
#define CONTROL2_MODE 0
#endif
/* 0 历史基线、1 有感速度/SMO 并行、2 独立无感速度、3 无感速度并记录 SSI 对照。 */
#if CONTROL2_MODE < 0 || CONTROL2_MODE > 3
#error "Invalid CONTROL2_MODE"
#endif
#define CONTROL2_ROTATION (CONTROL2_MODE != 0)
#define CONTROL2_SENSORLESS (CONTROL2_MODE >= 2)
#define CONTROL2_WITNESS (CONTROL2_MODE == 3)
/* 接管后的速度控制器，0 PI、1 PI＋DOB、2 MPC。 */
#ifndef CONTROL2_SPEED_MODE
#define CONTROL2_SPEED_MODE 0
#endif
#if CONTROL2_SPEED_MODE < 0 || CONTROL2_SPEED_MODE > 2 || (CONTROL2_SPEED_MODE && !CONTROL2_SENSORLESS)
#error "Speed comparison is available only for the sensorless targets"
#endif
#ifndef CONTROL2_DIRECTION
#define CONTROL2_DIRECTION 1
#endif
#if CONTROL2_DIRECTION != 1 && CONTROL2_DIRECTION != -1
#error "Invalid CONTROL2_DIRECTION"
#endif
#define CONTROL2_ACTION_US 2500000u
#ifndef CONTROL2_ENCODER_ZERO
#define CONTROL2_ENCODER_ZERO 7453u
#endif
#if CONTROL2_ENCODER_ZERO > 16383u
#error "Control2 encoder zero outside MT6701 single turn range"
#endif
#define CONTROL2_TRACE_STRIDE 20u
#ifndef CONTROL2_ACQUIRE_RPM
#define CONTROL2_ACQUIRE_RPM 72
#endif
#if CONTROL2_ACQUIRE_RPM < 50 || CONTROL2_ACQUIRE_RPM > 82
#error "Control2 acquisition RPM outside the commissioning envelope"
#endif
#ifndef CONTROL2_TARGET_RPM
#define CONTROL2_TARGET_RPM 90
#endif
#if CONTROL2_TARGET_RPM < 10 || CONTROL2_TARGET_RPM > 105 || (CONTROL2_SENSORLESS && CONTROL2_TARGET_RPM < 65)
#error "Control2 target RPM outside the commissioning envelope"
#endif
#define CONTROL2_POSITION_LIMIT 81920
#define BOARD_DQ_CCR_MIN 848u
#define BOARD_DQ_CCR_MAX 952u
#define BOARD_DQ_CCR_COUNT (BOARD_DQ_CCR_MAX - BOARD_DQ_CCR_MIN + 1u)
#define BOARD_DEVICE_TIME_HZ 1000000u       /**< 设备时间：每 tick 为 1 us。 */
#define BOARD_SAMPLING_PROFILE_ID 0x00030001u /**< 20kHz PWM、175us SSI/225us ADC、1kHz原始流；单U400ms配置。 */
#ifndef BOARD_REF_KP_MILLI
#define BOARD_REF_KP_MILLI 1000
#endif
#if BOARD_REF_KP_MILLI != 500 && BOARD_REF_KP_MILLI != 1000
#error "Unsupported Kp comparison"
#endif
#ifndef BOARD_DQ_REFERENCE_MA
#define BOARD_DQ_REFERENCE_MA (CONTROL2_ROTATION ? 0 : 20)
#endif
#if (CONTROL2_ROTATION && BOARD_DQ_REFERENCE_MA != 0) || \
    (BOARD_DQ_REFERENCE_MA != 0 && BOARD_DQ_REFERENCE_MA != 20)
#error "Fixed current reference is available only in the baseline"
#endif
#if CONTROL2_ROTATION
#define BOARD_DQ_PROFILE_ID (0x00050000u + CONTROL2_MODE)
#else
#define BOARD_DQ_PROFILE_ID (BOARD_DQ_REFERENCE_MA==20 ? (BOARD_REF_KP_MILLI==1000 ? 0x00040009u : 0x00040008u) : 0x00040007u)
#endif

/* 外设时钟/ARR/RCR/比较值只由 m1_sampling.ioc 生成，不在本头复制第二套参数。 */
#define BOARD_ENCODER_TRANSFER_LIMIT_US 40u /**< 24 bit / 1.125 MHz 约 21.34 us，40 us 为软件上限。 */
#define BOARD_ENCODER_AGE_LIMIT_US 200u     /**< 从读取开始到 ADC 完成的最大年龄，未实测。 */
#define BOARD_SAMPLE_GAP_LIMIT_US 3000u     /**< 当前配置正常1000 us；超出即判输入失步。 */
#define BOARD_BOOT_SAMPLE_LIMIT_US 10000u   /**< 测试配置首个完整有效帧最多等待 10 ms，时间由设备计数。 */
#define BOARD_SERIAL_BUFFER_BYTES 256u     /**< M3B3协议最长169B；任意16个uint32也至多237B。 */
#define BOARD_FEEDBACK_DIVIDER 10u         /**< 每10个完整有效原始帧交接一次，测试配置约100Hz，非严格周期保证。 */
#define BOARD_FEEDBACK_GAP_LIMIT_US 30000u /**< 测试配置抽帧实际中点间隔上限，不能覆盖原始流失帧。 */
#define BOARD_FEEDBACK_MAX_SPEED_RAD_S 100.0 /**< 仅估算先验：约955rpm，非实测速度保护。 */
#define BOARD_FEEDBACK_WINDOW 9u           /**< 9点窗口，正常跨8个约10ms间隔；真实dt另记。 */
#define BOARD_ADC_MAX_COUNT 4095u          /**< 12 bit ADC 原始值最大值，不代表电流已标定。 */
#define BOARD_ENCODER_MAX_COUNT 16383u     /**< 14 bit 单圈原始计数最大值。 */
/* 来自参考conf.h的标称参数，非本板实测；ADC满量程分母4096，非4095。
 * INA199A1名义50 V/V、20mΩ；无独立电流基准/母线ADC，电气正方向尚未验证。 */
#define BOARD_NOMINAL_ADC_REFERENCE_V 3.3f
#define BOARD_NOMINAL_SHUNT_OHM 0.02f
#define BOARD_NOMINAL_AMPLIFIER_GAIN 50.0f
#define BOARD_NOMINAL_A_PER_COUNT (BOARD_NOMINAL_ADC_REFERENCE_V / (4096.0f * BOARD_NOMINAL_SHUNT_OHM * BOARD_NOMINAL_AMPLIFIER_GAIN))

#endif
