#ifndef MOTOR_RUNTIME_H
#define MOTOR_RUNTIME_H
#include "sample_frame.h"
#include "sensor_input.h"

typedef enum {
    MOTOR_RUNTIME_BOOT = 0,     /**< 尚未确认外设初始化完成，禁止 PWM。 */
    MOTOR_RUNTIME_DISABLED = 1, /**< 当前只采样，不使能PWM；新本地手势仍须完整资格检查。 */
    MOTOR_RUNTIME_FAULT = 2,    /**< 故障锁存，仍禁止 PWM，本批无自动复位。 */
    MOTOR_RUNTIME_STARTING = 4, /**< 资格已消耗，等自然UEV与共同低窗。 */
    MOTOR_RUNTIME_ACTIVE = 5    /**< 已通过最终事务；非电气输出证明。 */
} motor_runtime_state_t;

typedef enum {
    MOTOR_FAULT_NONE = 0u,         /**< 无已锁存故障，不代表硬件已验证正常。 */
    MOTOR_FAULT_INITIALIZATION = 1u,/**< 时钟/外设初始化或启动失败。 */
    MOTOR_FAULT_SAMPLE = 2u,       /**< 完整帧内容、CRC、时间或序号无效。 */
    MOTOR_FAULT_DEVICE = 4u,       /**< DMA/ADC 调度或驱动 nFAULT 异常。 */
    MOTOR_FAULT_FEEDBACK = 8u,     /**< 原始流断续、抽帧邮箱积压或反馈估算拒绝；锁存不自动恢复。 */
    MOTOR_FAULT_COMMUNICATION = 16u, /**< 受保护状态中的UART/帧错误，立即撤销资格/输出。 */
    MOTOR_FAULT_EXPERIMENT = 32u, /**< 电流或累计位移触发本次实验的保护阈值。 */
    MOTOR_FAULT_START_WINDOW = 64u, /**< 启动事务共同低窗检查拒绝；同时保留DEVICE位。 */
    MOTOR_FAULT_START_INPUT = 128u, /**< 最终代次/输入/资格检查拒绝；同时保留DEVICE位。 */
    MOTOR_FAULT_START_TIME = 256u, /**< 最终开门前期限检查拒绝；同时保留DEVICE位。 */
} motor_fault_t;

/* 串口与主机验证需要的只读状态，内部采样和反馈状态由 runtime 持有。 */
typedef struct {
    motor_runtime_state_t state;
    uint32_t fault_flags, sequence, completed_us;
    bool feedback_is_ready;
} motor_log_snapshot_t;

/** 前台首次初始化；归零状态，先禁止 PWM，再建立 BOOT；不得在采样启动后重入。 */
void motor_runtime_init(void);
/** 前台完成初始化握手；devices_are_ready=true 才从 BOOT 转 DISABLED。
 * false 锁存初始化故障；重复调用/在其他状态调用锁存故障，不自动恢复。 */
void motor_runtime_finish_boot(bool devices_are_ready);
/** ADC 完成路径提交一个完整 sample（允许 NULL，以故障处理）。
 * 检查已由板层判定的有效性及跨帧时间/序号。首次帧最多等待 10 ms。
 * 不调用串口，不保存指针；故障后仍可记录样本但不自动退出 FAULT。 */
void motor_runtime_handle_sample(const motor_sample_t *sample);
/** 前台检查采样是否失联；now_us 必须取设备 1 MHz 时间。
 * 测试配置启动超过10ms无有效帧、已有有效帧后超过3000us无新包，锁存采样故障。
 * 短临界区内只比较整数；BOOT 阶段不检查；故障不自动清除。 */
void motor_runtime_check_deadline(uint32_t now_us);
/** 仅前台调用：短临界区取单槽邮箱，在临界区外计算double反馈，再原子发布。
 * 每10个连续有效帧产生一个输入；前台尽快消费，无严格1kHz/WCET声明。
 * 重入/并发前台调用不允许；状态独占，任何中途IRQ故障均阻止结果重新有效。 */
void motor_runtime_poll_feedback(void);
/** 外部 STOP 即刻撤销输出及本次上电的 PA12 启动资格。 */
void motor_runtime_cancel(void);
/** 前台约1ms采样PA12低有效电平。非阻塞去抖/新鲜释放，启动按住不触发，每启动最多1次尝试。 */
void motor_runtime_poll_button(bool pressed, uint32_t now_us);
/** 前台周期日志资格：受保护输出状态暂停旧M3B3，真实回执用P1R2。 */
bool motor_runtime_output_is_busy(void);
/** board已持锁，单U自然UEV励磁时标/其他模式MOE写后/清MOE后的设备时间标记；不证明电气边沿已被外部观测。 */
void motor_runtime_record_gate(bool opened, uint32_t now_us);
typedef enum { MOTOR_ACTION_NONE=0, MOTOR_ACTION_REJECTED=1, MOTOR_ACTION_WAIT_START=2,
    MOTOR_ACTION_ACTIVE=3, MOTOR_ACTION_DURATION=4, MOTOR_ACTION_STOP=5, MOTOR_ACTION_FAULT=6 } motor_action_reason_t;
typedef struct { uint32_t id, requested_us, started_us, ended_us; motor_action_reason_t reason;
    uint8_t timing_flags; /**< 0x80开始时标有效，0x40结束时标有效；0时刻也合法。 */
} motor_action_t;
/** 同一短锁同时冻结旧状态与最近一次动作槽，供P1R2回执；不格式化、不提供可写内部指针。 */
bool motor_runtime_read_reply(motor_log_snapshot_t *status, motor_action_t *action);
/** 完整512帧零偏候选的只读快照；不自动应用或标为已校准。 */
typedef struct { sensor_offset_t offset; uint32_t began_us, ended_us, profile_id, scale_nA;
    uint8_t flags; /**< bit0满批、bit1中止、bit2静止辅助、bit3名义增益、bit4显式重开批次。 */
} motor_zero_snapshot_t;
bool motor_runtime_read_zero(motor_log_snapshot_t *status, motor_zero_snapshot_t *zero);
/** 仅DISABLED/无故障/新鲜静止/尚无动作时重开候选批，不改变输出资格。 */
bool motor_runtime_restart_zero(void);
/** 前台只读资格；与PA12启动使用同一完整零偏/静止/新鲜度/无故障门槛。 */
bool motor_runtime_zero_is_ready(void);
/** 等待UEV时调用者持锁：只读检查本次代次、输入新鲜度和绝对期限。 */
bool motor_runtime_start_is_valid_at(uint32_t generation, uint32_t now_us);
/** 最终启动事务：调用者持锁并提供刚取得的设备时间；仅查运行态/代次/资格，不读硬件或重取时间。 */
bool motor_runtime_commit_output_at(uint32_t generation, uint32_t now_us);
/** 电流环提交前持锁检查运行态/代次/当前输入；不改变状态。 */
bool motor_runtime_current_is_active(uint32_t generation);
/** 提交必须仍对应最新完整原始帧，禁止前台旧计算覆盖新输入。 */
bool motor_runtime_current_sample_matches(uint32_t generation,uint32_t sequence,uint32_t sample_us);
/** UART错误/格式/CRC/超时：仅STARTING/ACTIVE锁存通信故障并先停。 */
void motor_runtime_communication_error(void);
/** IRQ 故障入口：先禁止 PWM，再锁存非零 fault；不清故障，不使能输出。 */
void motor_runtime_latch_fault(motor_fault_t fault);
#endif
