/* ADC 单槽交接，PendSV 计算，TIM1 自然更新后提交控制状态。
 * 有感/无感共用静态采零、REF 补偿、PI、SVPWM 与 PWM 门控。 */
#include "current_loop.h"
#include "current_control.h"
#include "board_io.h"
#include "board_config.h"
#include "motor_runtime.h"
#include "ref_shadow.h"
#include "sensorless.h"
#include "wire_format.h"
#include <math.h>
#include <stddef.h>
#include <string.h>
#if CONTROL2_ROTATION
#define TRACE_COUNT 128u
#else
#define TRACE_COUNT 256u
#endif
#if CONTROL2_ROTATION
static sl_model_t sl_model;
static const sl_command_t sl_command={CONTROL2_DIRECTION,!CONTROL2_SENSORLESS,
    CONTROL2_TARGET_RPM * 0.104719755f,CONTROL2_ACQUIRE_RPM * 0.104719755f * MOTOR_POLE_PAIRS,
    CONTROL2_SPEED_MODE};
static uint16_t sl_peak_blend_ma, candidate_blend_ma;
static uint32_t sl_first_run_us;
#endif
/* FOC、REF 和观测器共用一次自然 UEV 提交。 */
typedef struct {
    current_control_state_t current;
    float ref;
#if CONTROL2_ROTATION
    sl_state_t rotor;
#endif
} loop_state_t;
static loop_state_t live, pending;

/* 只记录当前动作，连续旋转模式每 20 次 PWM 确认保留一点。 */
typedef struct {
    uint32_t t, sequence;
    int16_t id, iq, reference, vd, vq;
    uint16_t compute, latency, flags, encoder_raw, raw_u, raw_v;
    board_pwm_ticks_t applied;
#if CONTROL2_ROTATION
    uint16_t control_phase, estimator_phase, emf_mv, stage;
    bool phase_aligned;
    int16_t encoder_mrad_s, estimator_mrad_s, target_mrad_s, residual_milli;
#else
    int16_t ref_bias, corrected_u, corrected_v;
#endif
} loop_point_t;
static loop_point_t points[TRACE_COUNT],candidate_point;
static volatile unsigned used;
static unsigned exported;
static volatile uint32_t generation;
static uint32_t maximum_compute,maximum_latency;
static sensor_offset_t offset;
/* 基线复现参考电零位；旋转模式可设置已校准值。 */
#define ENCODER_ZERO_COUNT (CONTROL2_ROTATION ? CONTROL2_ENCODER_ZERO : 7453u)
static motor_sample_t mailbox;
static volatile bool queued,inflight;
static volatile bool header_pending,trip_pending;
static struct {uint32_t reason,sequence,t,detail;} device_failure;
static volatile bool device_pending;
void current_loop_device_failure(unsigned reason,uint32_t sequence,uint32_t device_us,uint32_t detail)
{
    uint32_t mask=board_enter_critical();
    if(!device_failure.reason){device_failure.reason=reason;device_failure.sequence=sequence;
        device_failure.t=device_us;device_failure.detail=detail;device_pending=true;}
    board_leave_critical(mask);
}
static struct { uint32_t reason,sequence,t,u,v,angle;int32_t detail; } first_trip;
#if BOARD_DQ_REFERENCE_MA == 20
#define CURRENT_KP (BOARD_REF_KP_MILLI * 0.001f)
#else
#define CURRENT_KP 0.5f
#endif
static const current_control_config_t config={CURRENT_KP,150.0f,200.0f,
    SL_CURRENT_REF_LIMIT_A,0.0577350269f,0.00099f,0.00101f};
static float ref_ap[BOARD_DQ_CCR_COUNT],ref_end[BOARD_DQ_CCR_COUNT],ref_gain,ref_ap_gain;
static bool models_ready,source_valid;
static board_pwm_ticks_t ref_source;
static char line[BOARD_SERIAL_BUFFER_BYTES];
static unsigned line_length;
/* 半整数远离零取整，先截断再比较余数，避免加 0.5 造成二次舍入。 */
static int16_t round_i16(float value)
{
    if (!(value>=-32768.0f && value<=32767.0f)) { return value<0 ? INT16_MIN : INT16_MAX; }
    int32_t rounded=(int32_t)value;
    float remainder=value-(float)rounded;
    if (remainder>=0.5f) { ++rounded; }
    else if (remainder<=-0.5f) { --rounded; }
    return (int16_t)rounded;
}
static int16_t milli(float value)
{
    return round_i16(value*1000.0f);
}

/** 准备阶段预计算848..952每相贡献核，实时不跑exp；Reset清记录/状态，不使能。 */
void current_loop_init(void)
{
    ref_shadow_parameters_t p={1e4,1e4,1.02e6,1e-8,SL_BUS_V};
    models_ready=true;
    for(unsigned j=0;j<BOARD_DQ_CCR_COUNT;j++){
        ref_shadow_kernel_t k;
        if (!ref_shadow_prepare(&k,p,(uint16_t)(BOARD_DQ_CCR_MIN+j))) { models_ready=false;break; }
        ref_ap[j]=k.aperture_bias;ref_end[j]=k.end_bias;
        ref_gain=k.end_gain;ref_ap_gain=k.aperture_gain;
    }
#if CONTROL2_ROTATION
    sl_peak_blend_ma=0u; sl_first_run_us=0u;
    models_ready=sl_model_prepare(&sl_model,5.5f,0.00081f) && models_ready;
#endif
    device_failure.reason=0u;device_pending=false;
    used=exported=0u;generation=0u;
    maximum_compute=maximum_latency=0u;offset=(sensor_offset_t){0};
    queued=inflight=false;header_pending=!CONTROL2_ROTATION;trip_pending=false;first_trip.reason=0u;
}
bool current_loop_is_ready(void)
{
    return models_ready;
}
/** 新动作复制静态零偏、清PI/REF动态初态；必须以本代次的首次900加载UEV为起点。 */
void current_loop_begin(uint32_t next_generation,sensor_offset_t next_offset)
{
    live=(loop_state_t){0};
#if CONTROL2_ROTATION
    sl_peak_blend_ma=0u; sl_first_run_us=0u;
#endif
    generation=next_generation;offset=next_offset;used=exported=0u;
    queued=inflight=false;trip_pending=false;first_trip.reason=0u;
}
void current_loop_abort(bool report_idle_fault)
{
    if (generation!=0u || (CONTROL2_ROTATION && report_idle_fault)) { header_pending=true; }
    generation=0u;queued=inflight=false;
}
void current_loop_capture_trip(unsigned reason,const motor_sample_t *sample,int32_t detail)
{
    uint32_t mask=board_enter_critical();
    board_disable_output(); /* 不让记录工作延迟MOE撤销；不改变runtime故障/资格所有权。 */
    if (generation && !first_trip.reason && sample!=NULL) {
        first_trip.reason=reason;first_trip.sequence=sample->sequence;first_trip.t=sample->current_completed_us;
        first_trip.u=sample->raw_current_u_count;first_trip.v=sample->raw_current_v_count;
        first_trip.angle=sample->encoder.raw_angle_count;first_trip.detail=detail;trip_pending=true;

    }
    board_leave_critical(mask);
}

/** ADC持锁调用：保存完整样本与实际生效CCR；有未消费包或未确认提交则拒绝覆盖。 */
void current_loop_queue(const motor_sample_t *sample)
{
    if (!generation) { return; }
    if (queued || inflight || sample==NULL) { motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return; }
    source_valid=board_read_applied_pwm(generation,&ref_source);
    mailbox=*sample;queued=true;
    board_request_current_irq();
}

static bool trace_due(uint32_t sequence)
{
#if CONTROL2_ROTATION
    return used<TRACE_COUNT && (used==0u || (sequence-points[0].sequence)%CONTROL2_TRACE_STRIDE==0u);
#else
    (void)sequence;
    return used<TRACE_COUNT;
#endif
}

/** 默认只由PendSV调用：锁内取包，锁外REF补偿/PI，再短锁检查代次并提交预装。记录cost只观测，不作为REF人工预算门禁。 */
void current_loop_poll(void)
{
    uint32_t mask=board_enter_critical();
    if (!generation || !queued || inflight) { board_leave_critical(mask);return; }
    motor_sample_t sample=mailbox;uint32_t mine=generation;queued=false;
    bool valid_ref=source_valid;board_pwm_ticks_t applied=ref_source;
    loop_state_t next=live;
    /* 无待装载事务时，候选帧的时间和序号就是最后一个已确认的样本。 */
    bool have_previous_sample=used!=0u;
    bool record=trace_due(sample.sequence);
    uint32_t previous_sequence=candidate_point.sequence,previous_us=candidate_point.t;
    board_leave_critical(mask);
    uint32_t began=board_get_time_us();
    uint32_t dt=have_previous_sample ? sample.current_completed_us-previous_us : 1000u;
    if ((have_previous_sample && sample.sequence-previous_sequence!=1u) || dt<990u || dt>1010u
        ) { motor_runtime_latch_fault(MOTOR_FAULT_SAMPLE);return; }
    motor_log_snapshot_t status;motor_action_t action;
    if (!motor_runtime_read_reply(&status,&action) || status.state!=MOTOR_RUNTIME_ACTIVE || status.fault_flags) { return; }
    uint32_t elapsed=sample.current_completed_us-action.started_us;
    if (!valid_ref || (!have_previous_sample && elapsed>=1000u)) {
        motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;
    }
    /* U/V符号+1由先前独立固定矢量响应支持；名义增益不等于绝对安培校准。 */
    float u=((float)sample.raw_current_u_count-(float)offset.sum_u_count/(float)SENSOR_OFFSET_SAMPLE_COUNT)*BOARD_NOMINAL_A_PER_COUNT;
    float v=((float)sample.raw_current_v_count-(float)offset.sum_v_count/(float)SENSOR_OFFSET_SAMPLE_COUNT)*BOARD_NOMINAL_A_PER_COUNT;
    unsigned ref_u=applied.u-BOARD_DQ_CCR_MIN,ref_v=applied.v-BOARD_DQ_CCR_MIN;
    float predicted=ref_ap_gain*next.ref+ref_ap[ref_u]+ref_ap[ref_v];
    next.ref=ref_gain*next.ref+ref_end[ref_u]+ref_end[ref_v];
    u-=predicted;
    v-=predicted;
    uint16_t encoder_phase=CONTROL2_SENSORLESS ? 0u :
        (uint16_t)((((uint32_t)sample.encoder.raw_angle_count-ENCODER_ZERO_COUNT)*MOTOR_POLE_PAIRS)&16383u);
    current_control_input_t input={.current_u_A=u,.current_v_A=v,.phase=encoder_phase,
                                   .bus_voltage_V=SL_BUS_V,.dt_s=(float)dt*0.000001f};
#if CONTROL2_ROTATION
    bool was_blending=next.rotor.stage==SL_BLEND;
    sl_input_t observer_input={u,v,applied.u,applied.v,applied.w,encoder_phase,elapsed};
    sl_output_t sl_output;
    sl_fault_t observer_status=sl_step(&next.rotor,&sl_model,observer_input,sl_command,&sl_output);
    if (observer_status!=SL_OK) {
        board_disable_output();
        current_loop_device_failure(70u+(unsigned)observer_status,sample.sequence,
                                    sample.current_completed_us,(uint32_t)milli(sl_output.emf));
        motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);
        return;
    }
    input.phase=(uint16_t)sl_angle_phase(sl_output.angle);
    input.reference_d_A=sl_output.current_d_ref;
    input.reference_q_A=sl_output.current_q_ref;
#else
    float ramp=elapsed<25000u ? (float)elapsed/25000.0f : (elapsed<225000u ? 1.0f : (250000.0f-(float)elapsed)/25000.0f);
    if (ramp<0.0f) { ramp=0.0f; }
    input.reference_q_A=(float)BOARD_DQ_REFERENCE_MA*0.001f*ramp;
#endif
    current_control_output_t result;
    if (!current_control_step(&next.current,config,input,&result)) {
        motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);return;
    }
    /* dq 保护作用于补偿后的测量值。ADC 原始计数另由 runtime 检查。 */
    const float phase_limit = CONTROL2_ROTATION ? 0.15f : 1.2f;
    const float d_current = result.current_d_A;
    const float q_current = result.current_q_A;
    const float q_error = q_current-input.reference_q_A;
    const bool d_exceeded = fabsf(d_current)>phase_limit;
    const bool q_exceeded = fabsf(q_current)>phase_limit;
    const bool tracking_exceeded = !CONTROL2_ROTATION && elapsed>100000u && fabsf(q_error)>0.04f;
    if (d_exceeded || q_exceeded || tracking_exceeded) {
        unsigned why = d_exceeded ? 7u : (q_exceeded ? 8u : 9u);
        float detail = d_exceeded ? d_current : (q_exceeded ? q_current : q_error);
        current_loop_capture_trip(why,&sample,milli(detail));
        motor_runtime_latch_fault(MOTOR_FAULT_EXPERIMENT);return;
    }
    board_pwm_ticks_t ticks={(uint16_t)round_i16(result.duty_u*SL_PWM_TOP),
        (uint16_t)round_i16(result.duty_v*SL_PWM_TOP),
        (uint16_t)round_i16(result.duty_w*SL_PWM_TOP)};
    loop_point_t prepared;
    if (record) {
        prepared=(loop_point_t){
            .t=sample.current_completed_us, .sequence=sample.sequence,
            .id=milli(result.current_d_A), .iq=milli(result.current_q_A),
            .reference=milli(input.reference_q_A),
            .vd=milli(result.limited_voltage_d_V), .vq=milli(result.limited_voltage_q_V),
            .flags=result.is_voltage_limited,
            .encoder_raw=CONTROL2_SENSORLESS && !sample.encoder.is_valid ? UINT16_MAX : sample.encoder.raw_angle_count,
            .raw_u=sample.raw_current_u_count, .raw_v=sample.raw_current_v_count,
            .applied=applied,
#if CONTROL2_ROTATION
            .control_phase=input.phase,.estimator_phase=(uint16_t)sl_angle_phase(sl_output.estimated_angle),
            .emf_mv=(uint16_t)milli(sl_output.emf),.stage=(uint16_t)sl_output.stage,
            .phase_aligned=sl_output.phase_is_aligned,
            .encoder_mrad_s=CONTROL2_SENSORLESS ? INT16_MIN : milli(sl_output.encoder_speed),
            .estimator_mrad_s=milli(sl_output.estimated_speed),.target_mrad_s=milli(sl_output.speed_ref),
            .residual_milli=milli(sl_output.phase_residual),
#else
            .ref_bias=round_i16(predicted*10000.0f),
            .corrected_u=round_i16(u*10000.0f),.corrected_v=round_i16(v*10000.0f),
#endif
        };
    }
#if CONTROL2_ROTATION
#if CONTROL2_SPEED_MODE != 0
    next.rotor.measured_q_previous=q_current;
#endif
    uint16_t blend_ma=0u;
    if (was_blending || next.rotor.stage==SL_BLEND) {
        blend_ma=(uint16_t)milli(sqrtf(d_current*d_current+q_current*q_current));
    }
#endif
    uint32_t cost=board_get_time_us()-began;
    mask=board_enter_critical();
    if (generation!=mine || !motor_runtime_current_is_active(mine)) { board_leave_critical(mask);return; }
    if (!CONTROL2_ROTATION && used>=TRACE_COUNT) {
        motor_runtime_latch_fault(MOTOR_FAULT_FEEDBACK);
        board_leave_critical(mask);return;
    }
    if (cost>maximum_compute) { maximum_compute=cost; }
#if CONTROL2_ROTATION
    candidate_blend_ma=blend_ma;
#endif
    pending=next;
    if (record) {
        prepared.compute=(uint16_t)cost;
        candidate_point=prepared;
    } else {
        candidate_point.sequence=sample.sequence;
        candidate_point.t=sample.current_completed_us;
    }
    inflight=true;
    if (!board_submit_current(ticks,mine,sample.sequence,sample.current_completed_us)) {
        motor_runtime_latch_fault(MOTOR_FAULT_DEVICE);
    }
    board_leave_critical(mask);
}

/** 板层在预期自然UEV确认后持锁调用：此时才采纳临时积分和记录；提前写CCR不等于控制已生效。 */
bool current_loop_applied(uint32_t mine,uint32_t sequence,uint32_t event_us)
{
    if (!generation || generation!=mine || !inflight || sequence!=candidate_point.sequence ||
        (!CONTROL2_ROTATION && used>=TRACE_COUNT)) { return false; }
    candidate_point.latency=(uint16_t)(event_us-candidate_point.t);
    if (candidate_point.latency>maximum_latency) { maximum_latency=candidate_point.latency; }
#if CONTROL2_ROTATION
    if (candidate_blend_ma>sl_peak_blend_ma) {
        sl_peak_blend_ma=candidate_blend_ma;
    }
    if (live.rotor.stage!=SL_RUN && pending.rotor.stage==SL_RUN) { sl_first_run_us=event_us; }
#endif
    if (trace_due(sequence)) { points[used++]=candidate_point; }
    live=pending;
    inflight=false;return true;
}

static void word(uint32_t value)
{
    for (unsigned j=0u;j<8u;++j) { line[line_length++]=wire_hex_digit(value,28u-4u*j); }
    line[line_length++]=',';
}
/** main停机后调用：每轮只发一帧，优先首次P1K原因，再P1D头/点；格式化不进控制IRQ。 */
bool current_loop_report_poll(void)
{
    if (motor_runtime_output_is_busy() || board_serial_is_busy()) { return false; }
    volatile bool *sent_flag=NULL;
    line_length=5u;
    if (device_pending) {
        sent_flag=&device_pending;
        memcpy(line,"P1K1,",5u);word(BOARD_DQ_PROFILE_ID);word(device_failure.reason);
        word(device_failure.sequence);word(device_failure.t);word(device_failure.detail);
    } else if (header_pending) {
        sent_flag=&header_pending;
        motor_log_snapshot_t status;motor_action_t action;
        if (!motor_runtime_read_reply(&status,&action)) { return false; }
        memcpy(line,"P1D0,",5u);word(BOARD_DQ_PROFILE_ID);word((uint32_t)BOARD_DQ_REFERENCE_MA);word(used);
        word(maximum_compute);word(maximum_latency);word(0u);word(0u);word(action.started_us);
        word(offset.sum_u_count);word(offset.sum_v_count);word(ENCODER_ZERO_COUNT);word(MOTOR_POLE_PAIRS);
        word(status.fault_flags);word((uint32_t)action.reason);
#if CONTROL2_ROTATION
        word((uint32_t)CONTROL2_TARGET_RPM);
        word((uint32_t)CONTROL2_DIRECTION);
        word(sl_peak_blend_ma);
        word(sl_first_run_us);
        word(CONTROL2_ACQUIRE_RPM);
#endif
    } else if (trip_pending) {
        sent_flag=&trip_pending;
        memcpy(line,"P1E1,",5u);word(first_trip.reason);word(first_trip.sequence);word(first_trip.t);
        word(first_trip.u);word(first_trip.v);word(first_trip.angle);word((uint32_t)first_trip.detail);
    } else if (exported<used) {
        const loop_point_t *point=&points[exported];
        memcpy(line,"P1D1,",5u);word(exported);word(point->sequence);word(point->t);
        word((uint32_t)(int32_t)point->reference);word((uint32_t)(int32_t)point->id);word((uint32_t)(int32_t)point->iq);
        word((uint32_t)(int32_t)point->vd);word((uint32_t)(int32_t)point->vq);
        word(point->compute);word(point->latency);word(point->flags);word(point->encoder_raw);
#if CONTROL2_ROTATION
        word(point->control_phase);word(point->estimator_phase);
        word((uint32_t)(int32_t)point->encoder_mrad_s);word((uint32_t)(int32_t)point->estimator_mrad_s);
        word((uint32_t)(int32_t)point->target_mrad_s);word(point->emf_mv);word(point->stage);
        word((uint32_t)(int32_t)point->residual_milli);word(point->phase_aligned);
        word(point->applied.u);word(point->applied.v);word(point->applied.w);word(point->raw_u);word(point->raw_v);
#else
        word(0u);word(point->raw_u);word(point->raw_v);
        word(point->applied.u);word(point->applied.v);word(point->applied.w);
        /* 旧基线帧的两个 REF 字段使用同一估计值。 */
        word((uint32_t)(int32_t)point->ref_bias);word((uint32_t)(int32_t)point->ref_bias);
        word((uint32_t)(int32_t)point->corrected_u);word((uint32_t)(int32_t)point->corrected_v);
#endif
    } else { return false; }
    uint16_t crc=0xffffu;for (unsigned i=0u;i<line_length;++i) { crc=wire_crc_byte(crc,(uint8_t)line[i]); }
    for (unsigned j=0u;j<4u;++j) { line[line_length++]=wire_hex_digit(crc,12u-4u*j); }
    line[line_length++]='\r';line[line_length++]='\n';
    if (!board_start_serial_write(line,line_length)) { return false; }
    if (sent_flag) { *sent_flag=false; }
    else { ++exported; }
    return true;
}
