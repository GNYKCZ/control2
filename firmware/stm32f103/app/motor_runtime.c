/** 阅读定位：生命周期所有者：BOOT→DISABLED/READY→STARTING→ACTIVE，故障锁存为FAULT。新PA12手势才允许一次动作，Reset/串口本身不启动；STOP撤销代次、禁止PWM。ADC/IRQ与main间状态均通过短临界区交接，估算器计算在main锁外。 */
/** 运行状态所有者。前台与 ADC/故障 IRQ 共享下列静态状态，统一以短临界区互斥。
 * 生产仅固定本地按键profile；串口无使能入口。主机回归复用同一运行状态机。 */
#include "motor_runtime.h"
#include "board_config.h"
#include "board_io.h"
#include "current_loop.h"
#include <stddef.h>
#include <string.h>

static motor_action_t last_action;
static uint32_t zero_began_us, zero_ended_us;
static bool zero_explicit;
static bool button_spent, button_raw, button_seen, still_seen, fault_seen;
static unsigned button_phase; /**< 0等稳定释放，1READY，2PRESSED；spent独立锁住本启动机会。 */
static uint32_t button_last_us, button_changed_us, still_since_us;
static uint16_t position_previous;
static int32_t position_count, still_min, still_max, action_origin;
static uint32_t output_generation, arm_deadline_us, pulse_deadline_us;

static struct {
    motor_runtime_state_t state;
    uint32_t fault_flags, feedback_completed_us;
    motor_sample_t sample;
    sensor_offset_t estimated_offset;
    bool has_valid_sample, offset_is_aborted, feedback_is_ready;
} runtime_status;

static void stop_output(bool report_idle_fault);

static bool output_is_protected(void)
{
    return runtime_status.state==MOTOR_RUNTIME_STARTING || runtime_status.state==MOTOR_RUNTIME_ACTIVE;
}
static uint32_t first_sample_time_us; /**< 首包时刻，用于启动等待界限。 */
static uint32_t boot_completed_us; /**< 启动握手时间，检测完全没有 ADC 事件的情况。 */
static bool has_received_sample; /**< 是否收到过完整包；不能用会回绕的统计计数判断首次。 */
static board_encoder_frame_t feedback_mailbox; /**< 单槽值交接；所有访问持runtime短临界区。 */
static bool feedback_pending;
/* 只验证编码器反馈是否可用。电角差分和速度控制归 sl_step。 */
static board_encoder_frame_t previous_feedback;
static uint32_t previous_feedback_midpoint_us;
static unsigned valid_feedback_count;
static bool feedback_has_raw; /**< 首个有效原始帧建立基线，不要求ADC与encoder序号相等。 */
static uint32_t feedback_raw_sequence;
static uint32_t feedback_adc_sequence;
static uint32_t feedback_divider;

/** 当前DISABLED或受保护状态都继续处理反馈；FAULT/BOOT不得重新发布有效。 */
static bool input_is_monitored(void)
{
    return runtime_status.state==MOTOR_RUNTIME_DISABLED || output_is_protected();
}

static uint32_t next_output_deadline(void)
{
    return runtime_status.state==MOTOR_RUNTIME_STARTING ? arm_deadline_us : pulse_deadline_us;
}

/** 调用者持锁。采样、反馈和动作期限均受 TIM3 约束。 */
static void expire_output(uint32_t now)
{
    if (!output_is_protected()) { return; }
    if (now-runtime_status.sample.current_completed_us>BOARD_SAMPLE_GAP_LIMIT_US) {
        motor_runtime_latch_fault(MOTOR_FAULT_SAMPLE);
    } else if (!CONTROL2_SENSORLESS && now-runtime_status.feedback_completed_us>BOARD_FEEDBACK_GAP_LIMIT_US) {
        motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);
    } else if ((int32_t)(now-next_output_deadline())>=0) {
        if (runtime_status.state==MOTOR_RUNTIME_ACTIVE) {
            last_action.reason=MOTOR_ACTION_DURATION;
            stop_output(false);
        } else {
            motor_runtime_latch_fault((motor_fault_t)(MOTOR_FAULT_DEVICE | MOTOR_FAULT_START_TIME));
        }
    }
}

/** 已持锁：绝对期限不随新命令续期；失败立即撤销，禁止递归重试或等16bit下一圈。 */
static void schedule_output_deadline(void)
{
    if (!output_is_protected()) { board_cancel_deadline(); return; }
    uint32_t now=board_get_time_us();
    uint32_t deadline=runtime_status.sample.current_completed_us+BOARD_SAMPLE_GAP_LIMIT_US+1u;
    uint32_t feedback_deadline=runtime_status.feedback_completed_us+BOARD_FEEDBACK_GAP_LIMIT_US+1u;
    if (!CONTROL2_SENSORLESS && (int32_t)(feedback_deadline-deadline)<0) { deadline=feedback_deadline; }
    uint32_t output_deadline=next_output_deadline();
    if ((int32_t)(output_deadline-deadline)<0) { deadline=output_deadline; }
    if ((int32_t)(deadline-now)<=0 || !board_schedule_deadline(deadline)) {
        expire_output(board_get_time_us());
        if (output_is_protected()) { motor_runtime_latch_fault(MOTOR_FAULT_DEVICE); }
    }
}

/** 已持锁：失效已发布结果及待处理输入，不重置前台独占的算法状态。 */
static void motor_runtime_clear_feedback(void)
{
    runtime_status.feedback_is_ready = false;
    runtime_status.feedback_completed_us = 0u;
    feedback_pending = false;
}

/** 已持锁：每个原始帧都核验，只把固定分频后的真实值交给前台。无浮点/循环。 */
static void motor_runtime_queue_feedback(const motor_sample_t *sample, bool valid)
{
    if (!input_is_monitored()) { return; }
    if (!valid && !feedback_has_raw) { return; } /* 保留M1首帧启动宽限。 */
    if (!valid || (feedback_has_raw &&
        (sample->sequence - feedback_adc_sequence != 1u ||
         sample->encoder.sequence - feedback_raw_sequence != 1u))) {
        runtime_status.state = MOTOR_RUNTIME_FAULT;
        runtime_status.fault_flags |= MOTOR_FAULT_FEEDBACK;
        return;
    }
    feedback_has_raw = true;
    feedback_adc_sequence = sample->sequence;
    feedback_raw_sequence = sample->encoder.sequence;
    if (feedback_divider == 0u) {
        if (feedback_pending) {
            runtime_status.state = MOTOR_RUNTIME_FAULT;
            runtime_status.fault_flags |= MOTOR_FAULT_FEEDBACK;
            return;
        }
        feedback_mailbox = sample->encoder;
        feedback_pending = true;
        feedback_divider = BOARD_FEEDBACK_DIVIDER;
    }
    feedback_divider--;
}

/** 持有runtime临界区时中止未完成候选；不清已有证据，不因后续好帧自动复位。 */
static void stop_offset_collection(void)
{
    if (!runtime_status.offset_is_aborted
        && runtime_status.estimated_offset.accepted_count < SENSOR_OFFSET_SAMPLE_COUNT) {
        runtime_status.offset_is_aborted = true;
    }
}

void motor_runtime_init(void)
{
    current_loop_init();
    board_disable_output();
    uint32_t previous_mask = board_enter_critical();
    memset(&runtime_status,0,sizeof(runtime_status));
    runtime_status.state = MOTOR_RUNTIME_BOOT;
    last_action=(motor_action_t){0}; button_spent=false; button_phase=0u; button_seen=false;
    zero_began_us=0u; zero_ended_us=0u;
    zero_explicit=false;
    still_seen=false; fault_seen=false; position_count=0; still_min=0; still_max=0;
    output_generation++; arm_deadline_us=0u; pulse_deadline_us=0u;
    board_cancel_deadline();
    first_sample_time_us = 0u;
    boot_completed_us = 0u;
    has_received_sample = false;
    feedback_pending = false;
    feedback_has_raw = false;
    feedback_divider = 0u;
    valid_feedback_count=0u;
    board_leave_critical(previous_mask);
}

void motor_runtime_finish_boot(bool devices_are_ready)
{
    board_disable_output();
    uint32_t previous_mask = board_enter_critical();
    if (devices_are_ready && runtime_status.state == MOTOR_RUNTIME_BOOT) {
        runtime_status.state = MOTOR_RUNTIME_DISABLED;
        boot_completed_us = board_get_time_us();
    } else {
        runtime_status.state = MOTOR_RUNTIME_FAULT;
        runtime_status.fault_flags |= MOTOR_FAULT_INITIALIZATION;
        stop_offset_collection();
        motor_runtime_clear_feedback();
    }
    board_leave_critical(previous_mask);
}

/** STOP可由main或IRQ触发：撤MOE、撤销输出代次/待提交/硬期限，保留故障与本次记录；不能用旧计算结果重开。 */
static void stop_output(bool report_idle_fault)
{
    uint32_t mask=board_enter_critical();
    if (last_action.reason==MOTOR_ACTION_WAIT_START || last_action.reason==MOTOR_ACTION_ACTIVE) {
        last_action.reason=MOTOR_ACTION_STOP;
    }
    board_disable_output();
    if (output_is_protected() && last_action.id!=0u && !(last_action.timing_flags & 0x40u)) {
        last_action.ended_us=board_get_time_us(); last_action.timing_flags |= 0x40u;
    }
    button_phase=0u; button_seen=false;
    output_generation++;
    current_loop_abort(report_idle_fault);
    board_cancel_deadline();
    if (output_is_protected()) { runtime_status.state=MOTOR_RUNTIME_DISABLED; }
    board_leave_critical(mask);
}

void motor_runtime_cancel(void)
{
    uint32_t mask=board_enter_critical();
    button_spent=true;
    stop_output(false);
    board_leave_critical(mask);
}

void motor_runtime_latch_fault(motor_fault_t fault)
{
    uint32_t mask=board_enter_critical();
    bool report_idle_fault = !fault_seen && (last_action.id==0u ||
        last_action.reason==MOTOR_ACTION_REJECTED || runtime_status.state==MOTOR_RUNTIME_STARTING);
    if (last_action.reason==MOTOR_ACTION_WAIT_START || last_action.reason==MOTOR_ACTION_ACTIVE) {
        last_action.reason=MOTOR_ACTION_FAULT;
    }
    bool repeated=fault_seen; fault_seen=true;
    unsigned old_button_phase=button_phase; bool old_button_seen=button_seen;
    stop_output(report_idle_fault); /* 每条故障都撤销输出代次/期限；重复已锁存故障不阻止只读拒绝试验手势。 */
    if(fault & MOTOR_FAULT_DEVICE){current_loop_device_failure(63u,runtime_status.sample.sequence,
        runtime_status.sample.current_completed_us,(uint32_t)fault);}
    if (repeated) { button_phase=old_button_phase; button_seen=old_button_seen; }
    runtime_status.fault_flags |= (uint32_t)fault;
    runtime_status.state=MOTOR_RUNTIME_FAULT;
    stop_offset_collection();
    motor_runtime_clear_feedback();
    board_leave_critical(mask);
}

void motor_runtime_communication_error(void)
{
    uint32_t mask=board_enter_critical();
    if (output_is_protected()) { motor_runtime_latch_fault(MOTOR_FAULT_COMMUNICATION); }
    board_leave_critical(mask);
}

/** 已持锁，使用现在的时间；曾经有效不能替代当前新鲜输入。 */
static bool encoder_feedback_is_ready(uint32_t now_us)
{
    return CONTROL2_SENSORLESS ||
        (runtime_status.feedback_is_ready &&
         now_us-runtime_status.feedback_completed_us<=BOARD_FEEDBACK_GAP_LIMIT_US);
}

static bool input_data_are_valid(void)
{
    uint32_t now=board_get_time_us();
    return runtime_status.fault_flags==0u && runtime_status.sample.is_valid
        && encoder_feedback_is_ready(now)
        && now-runtime_status.sample.current_completed_us<=BOARD_SAMPLE_GAP_LIMIT_US;
}

static bool output_inputs_are_valid(void)
{
    return input_data_are_valid() && board_output_is_ready();
}

/** 本地手势已取得采零及新鲜度资格，启动请求与期限在同一锁内提交。 */
static bool start_action(void)
{
    uint32_t requested_us=last_action.requested_us;
    arm_deadline_us=requested_us+3000u;
    pulse_deadline_us=requested_us+(CONTROL2_ROTATION ? CONTROL2_ACTION_US+20000u : 270000u);
    runtime_status.state=MOTOR_RUNTIME_STARTING;
    output_generation++;
    stop_offset_collection();
    schedule_output_deadline();
    if (runtime_status.state!=MOTOR_RUNTIME_STARTING) { return false; }

    current_loop_begin(output_generation,runtime_status.estimated_offset);
    if (board_prepare_pulse(output_generation)) { return true; }
    stop_output(false);
    return false;
}

bool motor_runtime_start_is_valid_at(uint32_t generation, uint32_t now_us)
{
    if (runtime_status.state!=MOTOR_RUNTIME_STARTING || generation!=output_generation
        || (int32_t)(now_us-arm_deadline_us)>=0 || (int32_t)(now_us-pulse_deadline_us)>=0
        || runtime_status.fault_flags || !runtime_status.sample.is_valid
        || !encoder_feedback_is_ready(now_us)
        || now_us-runtime_status.sample.current_completed_us>BOARD_SAMPLE_GAP_LIMIT_US) { return false; }
    return true;
}

bool motor_runtime_commit_output_at(uint32_t generation, uint32_t now_us)
{
    if (!motor_runtime_start_is_valid_at(generation,now_us)) { return false; }
    runtime_status.state=MOTOR_RUNTIME_ACTIVE; return true;
}

bool motor_runtime_current_is_active(uint32_t generation)
{
    return runtime_status.state==MOTOR_RUNTIME_ACTIVE && generation==output_generation
        && (int32_t)(board_get_time_us_locked()-pulse_deadline_us)<0 && output_inputs_are_valid();
}
bool motor_runtime_current_sample_matches(uint32_t generation,uint32_t sequence,uint32_t sample_us)
{
    return motor_runtime_current_is_active(generation) && runtime_status.sample.sequence==sequence
        && runtime_status.sample.current_completed_us==sample_us;
}

void motor_runtime_handle_sample(const motor_sample_t *sample)
{
    uint32_t previous_mask = board_enter_critical();
    if (!output_is_protected()) { board_disable_output(); }
    if (sample == NULL || runtime_status.state == MOTOR_RUNTIME_BOOT) {
        runtime_status.state = MOTOR_RUNTIME_FAULT;
        runtime_status.fault_flags |= MOTOR_FAULT_SAMPLE;

        stop_offset_collection();
        motor_runtime_clear_feedback();
        motor_runtime_latch_fault(MOTOR_FAULT_SAMPLE);
        board_leave_critical(previous_mask);
        return;
    }
    /* 板层已验证双 ADC 和编码器帧。这里校验跨帧连续性和运行期限。 */
    bool is_valid=sample->is_valid;
    /* 候选批比M1“序号更新”更严格：两种完成序号必须逐一连续，模回绕允许。
     * 跳号包仍按原M1契约判断raw有效，但不得用于补齐零偏候选。 */
    bool offset_is_continuous = !has_received_sample
        || ((uint32_t)(sample->sequence - runtime_status.sample.sequence) == 1u
            && (CONTROL2_SENSORLESS || (uint32_t)(sample->encoder.sequence - runtime_status.sample.encoder.sequence) == 1u));
    if (!runtime_status.has_valid_sample
        && sample->current_completed_us - boot_completed_us > BOARD_BOOT_SAMPLE_LIMIT_US) {
        runtime_status.state = MOTOR_RUNTIME_FAULT;
        runtime_status.fault_flags |= MOTOR_FAULT_SAMPLE;
        is_valid = false;
    }
    if (!has_received_sample) {
        first_sample_time_us = sample->current_completed_us;
        has_received_sample = true;
    } else {
        uint32_t gap_us = sample->current_completed_us - runtime_status.sample.current_completed_us;
        is_valid = is_valid && board_sequence_is_newer(sample->sequence, runtime_status.sample.sequence)
            && gap_us > 0u && gap_us <= BOARD_SAMPLE_GAP_LIMIT_US;
        if (!CONTROL2_SENSORLESS && runtime_status.has_valid_sample) {
            is_valid = is_valid && board_sequence_is_newer(sample->encoder.sequence,
                runtime_status.sample.encoder.sequence);
        }
    }
    if (CONTROL2_SENSORLESS) {
        /* 独立无感靠 512 点零偏一致性和人工确认轴已停稳。 */
        if (is_valid && !still_seen) { still_seen=true; still_since_us=sample->current_completed_us; }
        if (!is_valid) { still_seen=false; }
    } else if (is_valid) {
        uint16_t raw=sample->encoder.raw_angle_count;
        if (!still_seen) {
            still_seen=true; position_previous=raw; position_count=0;
            still_min=0; still_max=0; still_since_us=sample->current_completed_us;
        } else {
            int32_t step=(int32_t)((raw-position_previous)&16383u);
            if (step>=8192) { step-=16384; }
            position_previous=raw;
            /* 停机时维护有界静止窗口。动作期间由累计位移阈值保护。 */
            position_count+=step;
            if (position_count<still_min) { still_min=position_count; }
            if (position_count>still_max) { still_max=position_count; }
            if (still_max-still_min>=16) {
                if (zero_explicit) { stop_offset_collection(); }
                still_since_us=sample->current_completed_us;
                if (runtime_status.state!=MOTOR_RUNTIME_STARTING && runtime_status.state!=MOTOR_RUNTIME_ACTIVE) {
                    position_count=0;
                }
                still_min=position_count; still_max=position_count;
            }
            if ((runtime_status.state==MOTOR_RUNTIME_STARTING || runtime_status.state==MOTOR_RUNTIME_ACTIVE)
                && (position_count-action_origin>=(CONTROL2_ROTATION ? CONTROL2_POSITION_LIMIT : 256)
                    || position_count-action_origin<=-(CONTROL2_ROTATION ? CONTROL2_POSITION_LIMIT : 256))) {
                current_loop_capture_trip(6u,sample,position_count-action_origin);
                motor_runtime_latch_fault(MOTOR_FAULT_EXPERIMENT);
            }
        }
    } else { still_seen=false; }
    runtime_status.sample = *sample;
    runtime_status.sample.is_valid = is_valid;

    if (is_valid && runtime_status.state==MOTOR_RUNTIME_ACTIVE) {
        int32_t du=(int32_t)sample->raw_current_u_count*(int32_t)SENSOR_OFFSET_SAMPLE_COUNT-(int32_t)runtime_status.estimated_offset.sum_u_count;
        int32_t dv=(int32_t)sample->raw_current_v_count*(int32_t)SENSOR_OFFSET_SAMPLE_COUNT-(int32_t)runtime_status.estimated_offset.sum_v_count;
        /* 采零后的原始 ADC 路限额，包含 REF 共模偏移；连续旋转布局使用独立实验阈值。 */
        const int32_t current_limit=(CONTROL2_ROTATION ? 320 : 1500)*(int32_t)SENSOR_OFFSET_SAMPLE_COUNT;
        const int32_t dw=-du-dv;
        const bool u_exceeded=du>current_limit || du< -current_limit;
        const bool v_exceeded=dv>current_limit || dv< -current_limit;
        const bool w_exceeded=dw>current_limit || dw< -current_limit;
        const bool endpoint=sample->raw_current_u_count==0u || sample->raw_current_u_count==BOARD_ADC_MAX_COUNT ||
                            sample->raw_current_v_count==0u || sample->raw_current_v_count==BOARD_ADC_MAX_COUNT;
        if (!offset_is_continuous || endpoint || u_exceeded || v_exceeded || w_exceeded) {
            unsigned why=!offset_is_continuous ? 5u : (endpoint ? 4u : (u_exceeded ? 1u : (v_exceeded ? 2u : 3u)));
            int32_t detail=why==1u ? du : (why==2u ? dv : (why==3u ? dw : 0));
            current_loop_capture_trip(why,sample,detail);
            motor_runtime_latch_fault(MOTOR_FAULT_EXPERIMENT);
        } else if (sample->current_completed_us-last_action.started_us >=
                   (CONTROL2_ROTATION ? CONTROL2_ACTION_US : 250000u)) {
            last_action.reason=MOTOR_ACTION_DURATION;stop_output(false);
        } else {
            current_loop_queue(sample);
        }
    }
    if (is_valid) {
        runtime_status.has_valid_sample = true;
        if (!offset_is_continuous) { stop_offset_collection(); }
        if (runtime_status.state == MOTOR_RUNTIME_DISABLED && !runtime_status.offset_is_aborted
            && runtime_status.estimated_offset.accepted_count < SENSOR_OFFSET_SAMPLE_COUNT) {
            if (!sensor_offset_add(&runtime_status.estimated_offset, sample->raw_current_u_count,
                    sample->raw_current_v_count)) {
                stop_offset_collection();
                runtime_status.state = MOTOR_RUNTIME_FAULT;
                runtime_status.fault_flags |= MOTOR_FAULT_SAMPLE;
            } else {
                if (runtime_status.estimated_offset.accepted_count==1u) { zero_began_us=sample->current_completed_us; }
                zero_ended_us=sample->current_completed_us;
            }
        }
    } else {
        stop_offset_collection();

        if (runtime_status.has_valid_sample
            || sample->current_completed_us - first_sample_time_us >= BOARD_BOOT_SAMPLE_LIMIT_US) {
            runtime_status.state = MOTOR_RUNTIME_FAULT;
            runtime_status.fault_flags |= MOTOR_FAULT_SAMPLE;
        }
    }
    if (!CONTROL2_SENSORLESS) { motor_runtime_queue_feedback(sample, is_valid); }
    if (runtime_status.state == MOTOR_RUNTIME_FAULT) {
        motor_runtime_latch_fault((motor_fault_t)runtime_status.fault_flags);
    } else { schedule_output_deadline(); }
    board_leave_critical(previous_mask);
}

/* 前台独占比较历史。只保留判定连续性需要的上一个读数和预热计数。 */
static bool accept_feedback(board_encoder_frame_t sample)
{
    uint32_t duration=sample.read_completed_us-sample.read_started_us;
    if (!sample.is_valid || duration>BOARD_ENCODER_TRANSFER_LIMIT_US ||
        sample.raw_angle_count>BOARD_ENCODER_MAX_COUNT) {
        return false;
    }
    uint32_t midpoint=sample.read_started_us+duration/2u;
    if (valid_feedback_count!=0u) {
        uint32_t gap=midpoint-previous_feedback_midpoint_us;
        uint32_t separation=sample.read_started_us-previous_feedback.read_completed_us;
        int32_t delta=(int32_t)sample.raw_angle_count-previous_feedback.raw_angle_count;
        if (sample.sequence-previous_feedback.sequence!=BOARD_FEEDBACK_DIVIDER ||
            gap==0u || gap>BOARD_FEEDBACK_GAP_LIMIT_US || separation>=0x80000000u ||
            delta==8192 || delta==-8192) {
            return false;
        }
        if (delta>8192) { delta-=16384; }
        if (delta<-8192) { delta+=16384; }
        const double radians_per_count=6.283185307179586476925286766559/16384.0;
        double max_counts=BOARD_FEEDBACK_MAX_SPEED_RAD_S*((double)gap/BOARD_DEVICE_TIME_HZ)/radians_per_count+1.0;
        if (max_counts>=8192.0 || delta>max_counts || delta<-max_counts) {
            return false;
        }
    }
    previous_feedback=sample;
    previous_feedback_midpoint_us=midpoint;
    if (valid_feedback_count<BOARD_FEEDBACK_WINDOW) { ++valid_feedback_count; }
    return true;
}

void motor_runtime_poll_feedback(void)
{
    board_encoder_frame_t input;
    uint32_t previous_mask = board_enter_critical();
    if (!input_is_monitored() || !feedback_pending) {
        board_leave_critical(previous_mask);
        return;
    }
    input = feedback_mailbox;
    feedback_pending = false;
    board_leave_critical(previous_mask);
    bool valid=accept_feedback(input); /* 浮点速度包络检查在锁外。 */
    previous_mask = board_enter_critical();
    if (input_is_monitored()) {
        /* RV-001：必须以发布时的设备当前时间检查。ADC停更时最后一帧时间也停住，
         * 不能用它代替now，否则前台延迟后会先发布过期有效值，再到下轮才报超时。
         * 持锁取时与最近ADC一致，避免取时后新ADC发布造成无符号倒序误报。 */
        uint32_t now_us = board_get_time_us();
        uint32_t age = now_us - input.read_completed_us;
        bool sample_is_late = now_us - runtime_status.sample.current_completed_us > BOARD_SAMPLE_GAP_LIMIT_US;
        if (!valid || age > BOARD_FEEDBACK_GAP_LIMIT_US || sample_is_late) {
            board_disable_output();
            runtime_status.state = MOTOR_RUNTIME_FAULT;
            if (!valid || age > BOARD_FEEDBACK_GAP_LIMIT_US) {
                runtime_status.fault_flags |= MOTOR_FAULT_FEEDBACK;
            }
            if (sample_is_late) { runtime_status.fault_flags |= MOTOR_FAULT_SAMPLE; }
            stop_offset_collection();
            motor_runtime_clear_feedback();
            motor_runtime_latch_fault((motor_fault_t)runtime_status.fault_flags);
        } else {
            runtime_status.feedback_is_ready = valid_feedback_count>=BOARD_FEEDBACK_WINDOW;
            runtime_status.feedback_completed_us = input.read_completed_us;
        }
    }
    schedule_output_deadline();
    board_leave_critical(previous_mask);
}

/* 调用者持锁。命令回执和日志从同一份状态生成。 */
static motor_log_snapshot_t status_snapshot(void)
{
    return (motor_log_snapshot_t){
        runtime_status.state, runtime_status.fault_flags,
        runtime_status.sample.sequence, runtime_status.sample.current_completed_us,
        runtime_status.feedback_is_ready
    };
}

void motor_runtime_check_deadline(uint32_t now_us)
{
    uint32_t previous_mask = board_enter_critical();
    uint32_t reference_us = runtime_status.has_valid_sample
        ? runtime_status.sample.current_completed_us : boot_completed_us;
    uint32_t limit_us = runtime_status.has_valid_sample
        ? BOARD_SAMPLE_GAP_LIMIT_US : BOARD_BOOT_SAMPLE_LIMIT_US;
    uint32_t elapsed_us = now_us - reference_us;
    /* now_us 在前台调用前取得，ADC 可能随后发布更晚时间；这种交错不是超时。
     * 以半周期规则拒绝倒序观察，下次前台调用会使用新时间再检查。 */
    if (input_is_monitored()
        && elapsed_us < 0x80000000u && elapsed_us > limit_us) {
        motor_runtime_latch_fault(MOTOR_FAULT_SAMPLE);
    }
    expire_output(board_get_time_us());
    if (output_is_protected()) {
        /* 所有期限已处理；前台的旧now不用于重新安排过去的比较点。 */
        schedule_output_deadline();
    }
    board_leave_critical(previous_mask);
}

/** board中断已持锁，只记录MOE写入近邻的MCU时间；0可以是合法回绕时刻。 */
void motor_runtime_record_gate(bool opened, uint32_t now_us)
{
    if (last_action.id==0u) { return; }
    if (opened) {
        last_action.started_us=now_us; last_action.timing_flags |= 0x80u;
        last_action.reason=MOTOR_ACTION_ACTIVE;
    } else {
        last_action.ended_us=now_us; last_action.timing_flags |= 0x40u;
    }
}

bool motor_runtime_read_reply(motor_log_snapshot_t *status, motor_action_t *action)
{
    if (status==NULL || action==NULL) { return false; }
    uint32_t mask=board_enter_critical();
    *status=status_snapshot();
    *action=last_action;
    board_leave_critical(mask);
    return true;
}

/** 与PA12共用同一资格判断；自动准备不能另设较宽的零偏门槛。调用者持锁。 */
static bool zero_is_ready(void)
{
    return runtime_status.state==MOTOR_RUNTIME_DISABLED && runtime_status.fault_flags==0u
        && current_loop_is_ready()
        && zero_explicit && !runtime_status.offset_is_aborted
        && runtime_status.estimated_offset.accepted_count==SENSOR_OFFSET_SAMPLE_COUNT
        && runtime_status.estimated_offset.minimum_u_count>64u
        && runtime_status.estimated_offset.maximum_u_count<4031u
        && runtime_status.estimated_offset.minimum_v_count>64u
        && runtime_status.estimated_offset.maximum_v_count<4031u
        && runtime_status.estimated_offset.maximum_u_count-runtime_status.estimated_offset.minimum_u_count<=32
        && runtime_status.estimated_offset.maximum_v_count-runtime_status.estimated_offset.minimum_v_count<=32
        && still_seen && board_get_time_us()-still_since_us>=250000u && output_inputs_are_valid();
}

bool motor_runtime_zero_is_ready(void)
{
    uint32_t mask=board_enter_critical(); bool ready=!button_spent && zero_is_ready();
    board_leave_critical(mask); return ready;
}

/** 前台读取PA12电平并去抖，按下与释放构成新手势；只有输入/采零/配置资格齐备才请求一次动作，不把持续按住或Reset当重复启动。 */
void motor_runtime_poll_button(bool pressed, uint32_t now_us)
{
    uint32_t mask=board_enter_critical();
    if (button_spent) { board_leave_critical(mask); return; }
    if (!button_seen || now_us-button_last_us>5000u) {
        button_seen=true; button_phase=0u; button_raw=pressed;
        button_changed_us=now_us; button_last_us=now_us;
        board_leave_critical(mask); return;
    }
    if (now_us-button_last_us<1000u) { board_leave_critical(mask); return; }
    button_last_us=now_us;
    if (pressed!=button_raw) { button_raw=pressed; button_changed_us=now_us; }
    if (now_us-button_changed_us>=20000u) {
        if (button_phase==0u && !pressed) { button_phase=1u; }
        else if (button_phase==1u && pressed) { button_phase=2u; }
        else if (button_phase==2u && !pressed) {
            button_spent=true;
            last_action=(motor_action_t){1u,board_get_time_us(),0u,0u,MOTOR_ACTION_REJECTED,0u};
            action_origin=position_count;
            if (zero_is_ready()) {
                last_action.reason=MOTOR_ACTION_WAIT_START;
                if (start_action()) { board_leave_critical(mask); return; }
            }
            if (last_action.reason==MOTOR_ACTION_WAIT_START) { last_action.reason=MOTOR_ACTION_REJECTED; }
            if (!(last_action.timing_flags & 0x40u)) {
                last_action.ended_us=board_get_time_us();
                last_action.timing_flags |= 0x40u;
            }
        }
    }
    board_leave_critical(mask);
}

bool motor_runtime_output_is_busy(void)
{
    uint32_t mask=board_enter_critical();
    bool busy=output_is_protected();
    board_leave_critical(mask); return busy;
}

/** 仅在允许的静止无输出状态重开512点候选统计；已有带流数据不能混进静态零偏，采零失败不等于正式传感器校准失败。 */
bool motor_runtime_restart_zero(void)
{
    uint32_t mask=board_enter_critical();
    bool allowed=!button_spent && runtime_status.state==MOTOR_RUNTIME_DISABLED && last_action.id==0u
        && still_seen && board_get_time_us()-still_since_us>=250000u && input_data_are_valid();
    if (allowed) {
        runtime_status.estimated_offset=(sensor_offset_t){0};
        runtime_status.offset_is_aborted=false;
        zero_began_us=0u; zero_ended_us=0u;
        zero_explicit=true;
    }
    board_leave_critical(mask); return allowed;
}

bool motor_runtime_read_zero(motor_log_snapshot_t *status, motor_zero_snapshot_t *zero)
{
    if (status==NULL || zero==NULL) { return false; }
    uint32_t mask=board_enter_critical();
    *status=status_snapshot();
    zero->offset=runtime_status.estimated_offset;
    zero->began_us=zero_began_us; zero->ended_us=zero_ended_us;
    zero->profile_id=BOARD_SAMPLING_PROFILE_ID;
    zero->scale_nA=(uint32_t)(BOARD_NOMINAL_A_PER_COUNT*1000000000.0f+0.5f);
    zero->flags=(uint8_t)(8u | (zero_explicit ? 16u : 0u)
        | (zero->offset.accepted_count==SENSOR_OFFSET_SAMPLE_COUNT ? 1u : 0u)
        | (runtime_status.offset_is_aborted ? 2u : 0u)
        | (runtime_status.state==MOTOR_RUNTIME_DISABLED && runtime_status.fault_flags==0u && still_seen
           && board_get_time_us()-still_since_us>=250000u && input_data_are_valid() ? 4u : 0u));
    board_leave_critical(mask); return true;
}
