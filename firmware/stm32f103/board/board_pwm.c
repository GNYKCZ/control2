/** 阅读定位：PWM唯一所有者：写CCR只是预装，下一自然UEV才统一生效。REF提交绑定采样所在周期，加载确认绑定下一UEV；跨UEV三相写入、未知生效值或代次失配均拒绝。MOE清零只停止调制，不保证固定高EN功率桥高阻。 */
/** 唯一PWM/引脚门控所有者；生成配置负责初始化，运行期无UG、无UDIS、无逐相HAL启动。
 * 所有事务有界，保存/恢复PRIMASK。MOE0只停止调制，不代表固定高EN的功率桥高阻。 */
#include "board_io.h"
#include "motor_runtime.h"
#include "main.h"
#include "board_config.h"
#include "current_loop.h"

static uint32_t pending_generation;
static uint32_t pending_current_sequence,pending_sample_us;
static board_pwm_ticks_t ref_loaded,ref_pending;
static bool ref_loaded_valid;
static uint32_t ref_loaded_event,ref_expected_event;
typedef enum {
    PWM_IDLE = 0,
    PWM_WAIT_ZERO_UPDATE = 1,
    PWM_WAIT_START_UPDATE = 4,
    PWM_WAIT_CONTROL_UPDATE = 5,
} pwm_phase_t;
static pwm_phase_t pending_phase;
static bool deadline_clock_ready;
#define PHASE_CHANNELS (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E)


void board_disable_output(void)
{
    uint32_t mask=board_enter_critical();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    bool had_request=pending_phase!=PWM_IDLE || (TIM1->BDTR & TIM_BDTR_MOE)!=0u;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    ref_loaded_valid=false;
    if (had_request && deadline_clock_ready) { motor_runtime_record_gate(false,board_get_time_us()); }
    pending_phase=PWM_IDLE;
    TIM1->DIER &= ~TIM_DIER_UIE;
    /* CCxE仍保持idle低，先接管GPIO再关通道，避免AF无驱动窗口。 */
    GPIOA->BRR=GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    GPIOA->CRH=(GPIOA->CRH & ~0xfffu) | 0x222u;
    TIM1->CCER=0u;
    board_leave_critical(mask);
}

void board_prepare_output_idle(void)
{
    TIM1->BDTR=(TIM1->BDTR & ~(TIM_BDTR_MOE | TIM_BDTR_AOE)) | TIM_BDTR_OSSI | TIM_BDTR_OSSR;
    TIM1->CCER=PHASE_CHANNELS; /* 三路OIS由CubeMX置低；此处MOE始终为0。 */
}

void board_initialize_output(void)
{
    board_disable_output();
    TIM1->SR=~TIM_SR_BIF;
    TIM1->DIER |= TIM_DIER_BIE;
    TIM3->SR=0u;
    TIM3->CNT=0u;
    TIM3->DIER=0u;
    TIM3->CR1 |= TIM_CR1_CEN;
    deadline_clock_ready=true;

}

bool board_output_is_ready(void)
{
    bool timing_ready;
    timing_ready=TIM1->PSC==0u && TIM1->ARR==1800u && board_sampling_phase_is_ready();
    timing_ready=timing_ready && TIM1->RCR==39u && (TIM1->CR1 & TIM_CR1_CMS)==TIM_CR1_CMS
        && (TIM1->CCMR1 & (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE))==(TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)
        && (TIM1->CCMR2 & TIM_CCMR2_OC3PE)!=0u;
    return timing_ready && deadline_clock_ready && (GPIOB->IDR & GPIO_PIN_12)!=0u
        && (TIM1->SR & TIM_SR_BIF)==0u && (TIM1->CR1 & TIM_CR1_CEN)!=0u
        && (TIM1->BDTR & (TIM_BDTR_BKE | TIM_BDTR_OSSI | TIM_BDTR_OSSR | TIM_BDTR_AOE | TIM_BDTR_BKP))
            == (TIM_BDTR_BKE | TIM_BDTR_OSSI | TIM_BDTR_OSSR);
}

bool board_prepare_pulse(uint32_t generation)
{
    if (!board_output_is_ready()) { return false; }
    board_disable_output();
    board_prepare_output_idle();
    TIM1->CCR1=0u;
    TIM1->CCR2=0u;
    TIM1->CCR3=0u;
    pending_generation=generation;
    /* 禁止输出时预装三相零值，只认可清标志后的新更新事件。 */
    TIM1->SR=~TIM_SR_UIF;
    pending_phase=PWM_WAIT_ZERO_UPDATE;
    GPIOA->CRH=(GPIOA->CRH & ~0xfffu) | 0xaaau;
    TIM1->DIER |= TIM_DIER_UIE;
    return true;
}

/** 自然UEV硬件已完成加载后进入。pending_phase区分启动零值、启动900和控制更新；REF确认预期下一UEV并调用current_loop_applied，失败撤MOE后记录P1K。 */
void TIM1_UP_IRQHandler(void)
{
    uint32_t mask=board_enter_critical();
    if ((TIM1->SR & TIM_SR_UIF)!=0u && (TIM1->DIER & TIM_DIER_UIE)!=0u) {
        TIM1->SR=~TIM_SR_UIF;
        TIM1->DIER &= ~TIM_DIER_UIE;
        if (pending_phase==PWM_WAIT_CONTROL_UPDATE) {
            ref_loaded=ref_pending;ref_loaded_valid=true;
            uint32_t event=0u;
            unsigned why=21u;
            if (!board_get_update_time_us(&event) || (why=22u,!board_output_is_ready()) || (why=23u,!(TIM1->BDTR & TIM_BDTR_MOE))
                || (why=24u,!motor_runtime_current_is_active(pending_generation))
                || (why=26u,(int32_t)(event-ref_expected_event)<-4 || (int32_t)(event-ref_expected_event)>4)
                || (why=27u,!current_loop_applied(pending_generation,pending_current_sequence,event))) {
                uint32_t seq=pending_current_sequence,age=why==21u ? board_update_reject_detail() : event-pending_sample_us;
                board_disable_output();current_loop_device_failure(why,seq,event,age);
                motor_runtime_latch_fault(MOTOR_FAULT_DEVICE);
            } else {
                ref_loaded_event=event;
                pending_phase=PWM_IDLE;
            }
        } else
        if (pending_phase==PWM_WAIT_ZERO_UPDATE || pending_phase==PWM_WAIT_START_UPDATE) {
            uint32_t event_us=0u;
            if (!board_get_update_time_us(&event_us) || !board_output_is_ready()
                || !motor_runtime_start_is_valid_at(pending_generation,board_get_time_us_locked())) {
                board_disable_output();current_loop_device_failure(41u,0u,0u,0u);
                motor_runtime_latch_fault((motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_TIME));
            } else if (pending_phase==PWM_WAIT_ZERO_UPDATE) {
                /* 三路有效CCR已由本次UEV统一装入0。此时使能无励磁，再排下次硬件提交。 */
                TIM1->BDTR |= TIM_BDTR_MOE;
                if (!board_output_is_ready() || !(TIM1->BDTR & TIM_BDTR_MOE)) {
                    board_disable_output();current_loop_device_failure(42u,0u,0u,0u);
                    motor_runtime_latch_fault(MOTOR_FAULT_DEVICE);
                } else {
                    TIM1->CCR1=900u;
                    TIM1->CCR2=900u;TIM1->CCR3=900u; /* 启动为三路50%零电压矢量。 */
                    uint32_t checked_event=0u;
                    if (!board_get_update_time_us(&checked_event) || (TIM1->SR & TIM_SR_UIF)!=0u
                        || (int32_t)(checked_event-event_us)>4 || (int32_t)(checked_event-event_us)<-4) {
                        board_disable_output();current_loop_device_failure(43u,0u,0u,0u);
                        motor_runtime_latch_fault((motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_TIME));
                    } else {
                        pending_phase=PWM_WAIT_START_UPDATE;
                        TIM1->DIER |= TIM_DIER_UIE;
                    }
                }
            } else {
                uint32_t now=board_get_time_us_locked();
                if (!(TIM1->BDTR & TIM_BDTR_MOE) || !motor_runtime_commit_output_at(pending_generation,now)) {
                    board_disable_output();current_loop_device_failure(44u,0u,0u,0u);
                    motor_runtime_latch_fault((motor_fault_t)(MOTOR_FAULT_DEVICE|MOTOR_FAULT_START_INPUT));
                } else {
                    pending_phase=PWM_IDLE;
                    motor_runtime_record_gate(true,event_us); /* 实际励磁UEV时标，而非迟到IRQ时刻。 */
                    ref_loaded.u=ref_loaded.v=ref_loaded.w=900u;ref_loaded_valid=true;ref_loaded_event=event_us;

                }
            }
        }
    }
    board_leave_critical(mask);
}

void TIM1_BRK_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_BIF)!=0u) {
        board_disable_output();current_loop_device_failure(31u,0u,0u,0u);
        motor_runtime_latch_fault(MOTOR_FAULT_DEVICE); /* 先停再清已处理的BIF，不恢复MOE。 */
        TIM1->DIER &= ~TIM_DIER_BIE; /* 故障锁存，无需反复服务持续低电平；BKE仍有效。 */
        TIM1->SR=~TIM_SR_BIF;
    }
}

void board_cancel_deadline(void)
{
    if (deadline_clock_ready) { TIM3->DIER &= ~TIM_DIER_CC1IE; }
}

bool board_schedule_deadline(uint32_t deadline_us)
{
    if (!deadline_clock_ready) { return false; }
    uint32_t now=board_get_time_us();
    uint32_t remaining=deadline_us-now;
    if (remaining==0u || remaining>=0x80000000u) { return false; }
    if (remaining>65535u) { remaining=65535u; }
    TIM3->DIER &= ~TIM_DIER_CC1IE;
    TIM3->SR=~TIM_SR_CC1IF;
    TIM3->CCR1=(TIM3->CNT+remaining)&65535u;
    TIM3->DIER |= TIM_DIER_CC1IE;
    /* 系统调用/IRQ屏蔽期间比较点已越过时不能等下一圈。 */
    if (board_get_time_us()-now>=remaining) { board_cancel_deadline(); return false; }
    return true;
}

void TIM3_IRQHandler(void)
{
    if ((TIM3->SR & TIM_SR_CC1IF)!=0u && (TIM3->DIER & TIM_DIER_CC1IE)!=0u) {
        TIM3->SR=~TIM_SR_CC1IF;
        motor_runtime_check_deadline(board_get_time_us());
    }
}

static bool control_ticks_are_valid(board_pwm_ticks_t ticks)
{
    return ticks.u>=BOARD_DQ_CCR_MIN && ticks.u<=BOARD_DQ_CCR_MAX &&
           ticks.v>=BOARD_DQ_CCR_MIN && ticks.v<=BOARD_DQ_CCR_MAX &&
           ticks.w>=BOARD_DQ_CCR_MIN && ticks.w<=BOARD_DQ_CCR_MAX;
}

bool board_read_applied_pwm(uint32_t id,board_pwm_ticks_t *ticks)
{
    if (!ticks || !ref_loaded_valid || id!=pending_generation || !(TIM1->BDTR & TIM_BDTR_MOE) ||
        (pending_phase==PWM_WAIT_CONTROL_UPDATE && (TIM1->SR & TIM_SR_UIF)) ||
        !control_ticks_are_valid(ref_loaded)) { return false; }
    *ticks=ref_loaded;
    return true;
}
/** PendSV持锁调用。先查代次/完整样本和源UEV身份，再写三相预装；写后只检查真实UIF/配置/MOE。这里成功仅表示等待加载，绝不提前提交PI状态。 */
bool board_submit_current(board_pwm_ticks_t ticks,uint32_t generation,uint32_t sequence,uint32_t sample_us)
{
    uint32_t event=0u;uint32_t began=board_get_time_us_locked();
    /* REF按采样周期配对，只在本次自然UEV周期内写入。
     * 三个APB写无等待/调用，真实跨UEV时UIF立即拒绝，不允许部分新旧CCR继续。 */
    /* 逗号赋值只记录首个失败条件；检查顺序和读取次数与原路径一致。 */
    unsigned why=1u;
    if (pending_phase != PWM_IDLE || (why=2u,generation!=pending_generation) || (why=3u,!board_output_is_ready())
        || (why=4u,!(TIM1->BDTR & TIM_BDTR_MOE)) || (why=5u,!motor_runtime_current_sample_matches(generation,sequence,sample_us))
        || (why=6u,!board_get_update_time_us(&event))
        /* 时间用于周期身份：不能拿跨下一UEV的旧样本提交到更后一拍。 */
        || (why=8u,(int32_t)(event-ref_loaded_event)<-4 || (int32_t)(event-ref_loaded_event)>4
            || sample_us-event>=1000u)
        || (why=10u,!control_ticks_are_valid(ticks))) {
        uint32_t detail=why==6u ? board_update_reject_detail() : (why==1u ? (uint32_t)pending_phase : (why==10u ? ((uint32_t)ticks.u<<16)|ticks.v : began-event));
        board_disable_output();current_loop_device_failure(why,sequence,began,detail);return false;
    }
    /* REF不得清掉快照之后可能新出现的UIF；写后标志必须覆盖整个提交事务。 */
    TIM1->CCR1=ticks.u;TIM1->CCR2=ticks.v;TIM1->CCR3=ticks.w;
    why=11u;
    if ((TIM1->SR & TIM_SR_UIF)
        || (why=13u,!board_output_is_ready()) || (why=14u,!(TIM1->BDTR & TIM_BDTR_MOE))) {
        board_disable_output();current_loop_device_failure(why,sequence,began,0u);return false;
    }
    ref_pending=ticks;ref_expected_event=event+1000u;
    pending_current_sequence=sequence;pending_sample_us=sample_us;pending_phase=PWM_WAIT_CONTROL_UPDATE;TIM1->DIER |= TIM_DIER_UIE;
    return true;
}
