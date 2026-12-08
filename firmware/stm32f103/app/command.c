/** 阅读定位：串口命令与自动准备提示：RX IRQ只累积和校验固定CRC帧，STOP先撤输出；main消费命令并借用静态TX缓冲至UART完成。STATUS/采零/读取不赋予运动资格；默认运动只由READY后的新PA12手势触发。 */
/** 固定P1C1 23B / P1R2 95B / P1Z1 138B / P1V1 221B；无printf、浮点或动态分配。
 * RX状态仅在UART IRQ/短临界区修改；TX缓冲只由前台修改，TC前保持借用。 */
#include "command.h"
#include "board_io.h"
#include "motor_runtime.h"
#include "board_config.h"
#include "wire_format.h"
#include <stddef.h>
#include <string.h>

enum { REPLY_OK=0, REPLY_FORMAT=1, REPLY_CRC=2, REPLY_SEQUENCE=3,
       REPLY_DENIED=4, REPLY_UART=5, REPLY_TIMEOUT=6, REPLY_SNAPSHOT=7 };
enum { REQUEST_STATUS=1, REQUEST_STOP=2, REQUEST_ZERO_STATUS=5, REQUEST_ZERO_RESTART=6,
       REPLY_LOST=128 };
typedef struct { uint32_t sequence; uint8_t code, result; } reply_event_t;
static unsigned rx_index;
static uint32_t rx_sequence, rx_started_us, rx_last_us, last_sequence;
static uint16_t rx_crc, rx_received_crc;
static uint8_t rx_code;
static bool rx_bad, rx_drop, have_sequence;
static bool reply_pending;
static reply_event_t pending_reply;
static char reply_line[138];
static unsigned reply_length;
static unsigned reply_index;
static bool reply_building, reply_borrowed;
static uint16_t reply_crc;
static reply_event_t reply;
static motor_log_snapshot_t reply_status;
static motor_action_t reply_action;
static motor_zero_snapshot_t reply_zero;
/* 前台自动流程只安排零偏和只读报告；唯一输出入口仍在runtime的PA12手势。 */
enum { FLOW_OFF, FLOW_WAIT, FLOW_ZERO, FLOW_READY, FLOW_FAILED, FLOW_FINISHED };
static unsigned flow_state, flow_notice;
static bool version_pending;
static volatile bool flow_cancelled; /* UART IRQ取消与前台准备共用，重开事务另有短锁。 */
static bool flow_zero_pending, flow_result_pending, flow_result_seen;
static uint8_t flow_zero_result;
static uint32_t flow_deadline_us, flow_last_us;
/** 已持锁/IRQ：单槽可丢回执，STOP优先；高位标记前一待回执被丢，不承诺必达。 */
static void queue_reply(uint32_t sequence, uint8_t code, uint8_t result)
{
    if (reply_pending) {
        result |= REPLY_LOST;
        if (pending_reply.code==REQUEST_STOP && code!=REQUEST_STOP) {
            pending_reply.result |= REPLY_LOST;
            return;
        }
    }
    pending_reply = (reply_event_t){sequence,code,result};
    reply_pending=true;
}

static void reset_frame(void)
{
    rx_index=0u; rx_sequence=0u; rx_code=0u; rx_crc=0xffffu; rx_received_crc=0u; rx_bad=false;
}

void command_init(void)
{
    uint32_t mask=board_enter_critical();
    reset_frame(); rx_drop=false; have_sequence=false; last_sequence=0u;
    reply_pending=false; reply_building=false; reply_borrowed=false; reply_index=0u;
    version_pending=false;
    flow_state=FLOW_OFF; flow_notice=0u; flow_cancelled=false;
    flow_zero_pending=false; flow_result_pending=false; flow_result_seen=false;
    board_leave_critical(mask);
}

/** 已持锁/IRQ，超时帧必须丢至LF；不是遇到新前缀就自动重同步。 */
static void expire_frame(uint32_t now_us)
{
    if (rx_index!=0u && !rx_drop &&
        ((now_us-rx_last_us>25000u && now_us-rx_last_us<0x80000000u) ||
         (now_us-rx_started_us>250000u && now_us-rx_started_us<0x80000000u))) {
        queue_reply(rx_sequence,rx_code,REPLY_TIMEOUT);
        motor_runtime_communication_error();
        reset_frame(); rx_drop=true;
    }
}

void command_receive_error(void)
{
    motor_runtime_communication_error();
    queue_reply(0u,0u,REPLY_UART);
    reset_frame(); rx_drop=true;
}

/** 每次只解析一个hex位；小写/非hex拒绝，不能忽略非法字符再拼出命令。 */
static bool hex_value(uint8_t byte, uint8_t *value)
{
    if (byte>='0' && byte<='9') { *value=(uint8_t)(byte-'0'); return true; }
    if (byte>='A' && byte<='F') { *value=(uint8_t)(byte-'A'+10u); return true; }
    return false;
}

/** UART IRQ逐字节收固定ASCII帧并校CRC；完整合法STOP先停，其他请求留main处理，不在IRQ格式化。 */
void command_receive_byte(uint8_t byte, uint32_t now_us)
{
    static const char prefix[]="P1C1,";
    expire_frame(now_us);
    if (rx_drop) {
        if (byte=='\n') { rx_drop=false; reset_frame(); }
        return;
    }
    if (rx_index==0u) { rx_started_us=now_us; }
    rx_last_us=now_us;
    unsigned i=rx_index;
    uint8_t digit=0u;
    if (i<5u) { if (byte!=(uint8_t)prefix[i]) { rx_bad=true; } }
    else if (i>=5u && i<=12u) {
        if (!hex_value(byte,&digit)) { rx_bad=true; }
        rx_sequence=(rx_sequence<<4)|digit;
    } else if (i==13u || i==16u) { if (byte!=',') { rx_bad=true; } }
    else if (i==14u || i==15u) {
        if (!hex_value(byte,&digit)) { rx_bad=true; }
        rx_code=(uint8_t)((rx_code<<4)|digit);
    } else if (i>=17u && i<=20u) {
        if (!hex_value(byte,&digit)) { rx_bad=true; }
        rx_received_crc=(uint16_t)((rx_received_crc<<4)|digit);
    } else if (i==21u) { if (byte!='\r') { rx_bad=true; } }
    else if (i==22u) { if (byte!='\n') { rx_bad=true; } }
    if (i<17u) { rx_crc=wire_crc_byte(rx_crc,byte); }
    if (byte=='\n') {
        uint8_t result=REPLY_OK;
        if (i!=22u || rx_bad) { result=REPLY_FORMAT; }
        else if (rx_crc!=rx_received_crc) { result=REPLY_CRC; }
        else {
            /* STOP在完整CRC正确时先执行；即使序号重复/过期、邮箱满、TX忙也不能等待回执。 */
            if (rx_code==REQUEST_STOP) { motor_runtime_cancel(); flow_cancelled=true; /* 准备选择期间的STOP也不得在随后启用流程时丢失。 */ }
            if (have_sequence && !board_sequence_is_newer(rx_sequence,last_sequence)) { result=REPLY_SEQUENCE; }
            else {
                have_sequence=true; last_sequence=rx_sequence;
                if (rx_code==REQUEST_ZERO_RESTART) {
                    if (!motor_runtime_restart_zero()) { result=REPLY_DENIED; }
                } else if (rx_code!=REQUEST_STATUS && rx_code!=REQUEST_STOP && rx_code!=REQUEST_ZERO_STATUS) {
                    result=REPLY_DENIED;
                }
            }
        }
        if (result!=REPLY_OK) { motor_runtime_communication_error(); }
        queue_reply(rx_sequence,rx_code,result);
        reset_frame();
    } else if (i>=22u) {
        motor_runtime_communication_error();
        queue_reply(rx_sequence,rx_code,REPLY_FORMAT);
        reset_frame(); rx_drop=true; /* 第23字节不是LF，整条物理行都拒绝。 */
    } else { rx_index=i+1u; }
}

/** 固定位置输出一字符；状态已经冻结，不在组帧过程中混读运行状态。 */
static char reply_character(unsigned i)
{
    if (reply.code==REQUEST_ZERO_STATUS) {
        static const char prefix[]="P1Z1,";
        if (i<5u) { return prefix[i]; }
        if (i==13u || i==16u || i==19u || i==22u || i==31u || i==40u || i==49u
            || i==54u || i==63u || i==72u || i==77u || i==82u || i==87u || i==92u
            || i==95u || i==104u || i==113u || i==122u || i==131u) { return ','; }
        if (i<=12u) { return wire_hex_digit(reply.sequence,(12u-i)*4u); }
        if (i<=15u) { return wire_hex_digit(reply.code,(15u-i)*4u); }
        if (i<=18u) { return wire_hex_digit(reply.result,(18u-i)*4u); }
        if (i<=21u) { return wire_hex_digit((uint32_t)reply_status.state,(21u-i)*4u); }
        if (i<=30u) { return wire_hex_digit(reply_status.fault_flags,(30u-i)*4u); }
        if (i<=39u) { return wire_hex_digit(reply_status.sequence,(39u-i)*4u); }
        if (i<=48u) { return wire_hex_digit(reply_status.completed_us,(48u-i)*4u); }
        if (i<=53u) { return wire_hex_digit(reply_zero.offset.accepted_count,(53u-i)*4u); }
        if (i<=62u) { return wire_hex_digit(reply_zero.offset.sum_u_count,(62u-i)*4u); }
        if (i<=71u) { return wire_hex_digit(reply_zero.offset.sum_v_count,(71u-i)*4u); }
        if (i<=76u) { return wire_hex_digit(reply_zero.offset.minimum_u_count,(76u-i)*4u); }
        if (i<=81u) { return wire_hex_digit(reply_zero.offset.maximum_u_count,(81u-i)*4u); }
        if (i<=86u) { return wire_hex_digit(reply_zero.offset.minimum_v_count,(86u-i)*4u); }
        if (i<=91u) { return wire_hex_digit(reply_zero.offset.maximum_v_count,(91u-i)*4u); }
        if (i<=94u) { return wire_hex_digit(reply_zero.flags,(94u-i)*4u); }
        if (i<=103u) { return wire_hex_digit(reply_zero.scale_nA,(103u-i)*4u); }
        if (i<=112u) { return wire_hex_digit(reply_zero.began_us,(112u-i)*4u); }
        if (i<=121u) { return wire_hex_digit(reply_zero.ended_us,(121u-i)*4u); }
        if (i<=130u) { return wire_hex_digit(reply_zero.profile_id,(130u-i)*4u); }
        if (i<=135u) { return wire_hex_digit(reply_crc,(135u-i)*4u); }
        return i==136u ? '\r' : '\n';
    }
    static const char prefix[]="P1R2,";
    if (i<5u) { return prefix[i]; }
    if (i<=12u) { return wire_hex_digit(reply.sequence,(12u-i)*4u); }
    if (i==13u || i==16u || i==19u || i==22u || i==31u || i==40u || i==49u || i==58u || i==67u || i==76u || i==85u || i==88u) { return ','; }
    if (i<=15u) { return wire_hex_digit(reply.code,(15u-i)*4u); }
    if (i<=18u) { return wire_hex_digit(reply.result,(18u-i)*4u); }
    if (i<=21u) { return wire_hex_digit((uint32_t)reply_status.state,(21u-i)*4u); }
    if (i<=30u) { return wire_hex_digit(reply_status.fault_flags,(30u-i)*4u); }
    if (i<=39u) { return wire_hex_digit(reply_status.sequence,(39u-i)*4u); }
    if (i<=48u) { return wire_hex_digit(reply_status.completed_us,(48u-i)*4u); }
    if (i<=57u) { return wire_hex_digit(reply_action.id,(57u-i)*4u); }
    if (i<=66u) { return wire_hex_digit(reply_action.requested_us,(66u-i)*4u); }
    if (i<=75u) { return wire_hex_digit(reply_action.started_us,(75u-i)*4u); }
    if (i<=84u) { return wire_hex_digit(reply_action.ended_us,(84u-i)*4u); }
    if (i<=87u) { return wire_hex_digit((uint32_t)reply_action.reason|reply_action.timing_flags,(87u-i)*4u); }
    if (i<=92u) { return wire_hex_digit(reply_crc,(92u-i)*4u); }
    return i==93u ? '\r' : '\n';
}

static bool report_version(void)
{
#if CONTROL2_SPEED_MODE == 1
#define SPEED_BANNER ",PI_DOB"
#elif CONTROL2_SPEED_MODE == 2
#define SPEED_BANNER ",MPC"
#else
#define SPEED_BANNER ""
#endif
#if CONTROL2_WITNESS
#define PROFILE_BANNER "CONTROL2_SENSORLESS_WITNESS"
#elif CONTROL2_SENSORLESS
#define PROFILE_BANNER "CONTROL2_SENSORLESS"
#elif CONTROL2_ROTATION
#define PROFILE_BANNER "CONTROL2_ENCODER_SMO"
#elif BOARD_DQ_REFERENCE_MA==0
#define PROFILE_BANNER "DQ_REF_ZERO_10NF_ADC250"
#elif BOARD_REF_KP_MILLI==1000
#define PROFILE_BANNER "DQ_REF_Q20_KP1_10NF_ADC250"
#else
#define PROFILE_BANNER "DQ_REF_Q20_10NF_ADC250"
#endif
    static const char line[]="FW1," BOARD_FIRMWARE_VERSION "," PROFILE_BANNER SPEED_BANNER "\r\n";
#undef PROFILE_BANNER
#undef SPEED_BANNER
    if (!version_pending) { return false; }
    if (board_serial_is_busy()) { return true; }
    if (board_start_serial_write(line,sizeof(line)-1u)) {
        version_pending=false;
    }
    return true;
}

void command_start(uint32_t now_us)
{
    if (flow_state!=FLOW_OFF) { return; }
    version_pending=true;
    flow_state=FLOW_WAIT;
    flow_notice=1u;
    flow_last_us=now_us;
    flow_deadline_us=now_us+3000000u;
}

static void local_flow_failed(unsigned notice, uint8_t result)
{
    flow_state=FLOW_FAILED; flow_notice=notice;
    flow_zero_pending=true; flow_zero_result=result;
}

static void local_flow_poll(uint32_t now_us)
{
    if (flow_state==FLOW_OFF || motor_runtime_output_is_busy() || now_us-flow_last_us<1000u) { return; }
    flow_last_us=now_us;
    motor_log_snapshot_t status; motor_action_t action;
    if (!motor_runtime_read_reply(&status,&action)) { return; }
    if (action.id) {
        if (!flow_result_seen) {
            flow_result_seen=true; flow_state=FLOW_FINISHED;
            flow_result_pending=true;
            flow_notice=(!status.fault_flags && action.reason==MOTOR_ACTION_DURATION) ? (8u) : 9u;
        }
        return; /* 有动作后永不自动重开零偏，不返还手势。 */
    }
    if (flow_state==FLOW_FAILED || flow_state==FLOW_FINISHED) { return; }
    if (flow_cancelled) { local_flow_failed(10u,REPLY_DENIED); return; }
    if (status.fault_flags) { local_flow_failed(4u,REPLY_DENIED); return; }
    if (flow_state==FLOW_WAIT) {
        uint32_t mask=board_enter_critical();
        bool restarted=!flow_cancelled && motor_runtime_restart_zero();
        board_leave_critical(mask);
        if (restarted) {
            flow_state=FLOW_ZERO; flow_notice=2u; flow_deadline_us=now_us+1000000u;
        } else if ((int32_t)(now_us-flow_deadline_us)>=0) { local_flow_failed(5u,REPLY_TIMEOUT); }
    } else if (flow_state==FLOW_ZERO) {
        motor_zero_snapshot_t zero;
        if (!motor_runtime_read_zero(&status,&zero)) { local_flow_failed(4u,REPLY_SNAPSHOT); return; }
        if ((zero.flags & 2u) || zero.offset.accepted_count==SENSOR_OFFSET_SAMPLE_COUNT) {
            if (motor_runtime_zero_is_ready()) {
                flow_state=FLOW_READY; flow_notice=3u; flow_zero_pending=true; flow_zero_result=REPLY_OK;
            } else { local_flow_failed(6u,REPLY_DENIED); }
        } else if ((int32_t)(now_us-flow_deadline_us)>=0) { local_flow_failed(7u,REPLY_TIMEOUT); }
    } else if (flow_state==FLOW_READY && !motor_runtime_zero_is_ready()) {
        local_flow_failed(6u,REPLY_DENIED);
    }
}

static bool local_flow_notice(void)
{
    /* 提示仅辅助阅读，CRC保护的P1Z1/P1R2才承载数据；无通用格式化。 */
    static const char *const lines[]={"", "P1F1,WAIT_STILL\r\n", "P1F1,COLLECT_ZERO\r\n",
        "P1F1,READY_PRESS_PA12\r\n", "P1F1,FAILED_INPUT\r\n", "P1F1,FAILED_NOT_STILL\r\n",
        "P1F1,FAILED_ZERO_INVALID\r\n", "P1F1,FAILED_ZERO_TIMEOUT\r\n",
        "P1F1,ACTION_DONE\r\n", "P1F1,ACTION_FAILED\r\n", "P1F1,FAILED_STOP\r\n"};
    if (flow_state==FLOW_OFF || !flow_notice) { return false; }
    if (board_serial_is_busy()) { return true; }
    const char *line=lines[flow_notice]; uint32_t length=0u;
    while (line[length]) { ++length; }
    if (board_start_serial_write(line,length)) { flow_notice=0u; }
    return true;
}

/** main单步状态机：消费已校验命令或自动准备流程、维护提示和TX借用。等待静止→采零→READY→一次PA12动作；ACK/READY只报告状态，不使能。 */
bool command_poll(uint32_t now_us)
{
    local_flow_poll(now_us);
    uint32_t mask=board_enter_critical();
    expire_frame(now_us);
    board_leave_critical(mask);
    if (reply_borrowed) {
        if (board_serial_is_busy()) { return true; }
        reply_borrowed=false;
    }
    if (!reply_building) {
        mask=board_enter_critical();
        bool pending=reply_pending;
        if (pending) { reply=pending_reply; reply_pending=false; }
        else if (flow_zero_pending) {
            reply=(reply_event_t){0u,REQUEST_ZERO_STATUS,flow_zero_result}; flow_zero_pending=false; pending=true;
        } else if (flow_result_pending) {
            reply=(reply_event_t){0u,REQUEST_STATUS,REPLY_OK}; flow_result_pending=false; pending=true;
        }
        board_leave_critical(mask);
        if (!pending) { return report_version() || local_flow_notice(); }
        if (reply.code==REQUEST_ZERO_STATUS) {
            reply_length=138u;
            if (!motor_runtime_read_zero(&reply_status,&reply_zero)) { reply.result=REPLY_SNAPSHOT; }
        } else {
            reply_length=95u;
            if (!motor_runtime_read_reply(&reply_status,&reply_action)) { reply.result=REPLY_SNAPSHOT; }
        }
        reply_index=0u; reply_crc=0xffffu; reply_building=true;
        return true;
    }
    if (board_serial_is_busy()) { return true; }
    char byte=reply_character(reply_index);
    reply_line[reply_index]=byte;
    if (reply_index<reply_length-6u) { reply_crc=wire_crc_byte(reply_crc,(uint8_t)byte); }
    reply_index++;
    if (reply_index==reply_length) {
        reply_building=false;
        reply_borrowed=board_start_serial_write(reply_line,reply_length);
    }
    return true;
}
