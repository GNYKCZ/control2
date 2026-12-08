/** 同一生产board_pwm、runtime、command；枚举访问点的自然UEV/异步Break/排队STOP。
 * 合成profile和寄存器模型仅用于主机；不证明桥电气行为、延迟或电流安全。 */
#include "linkage.h"
#include "main.h"
#include "board_config.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define CHECK(x) do { if (!(x)) { std::fprintf(stderr,"FAIL gate %d: %s\n",__LINE__,#x); std::exit(1); } } while (0)
PwmTimer pwm_tim1(true),pwm_tim3(false);
PwmGpio pwm_gpioa,pwm_gpiob;
static uint32_t now_us,mask,sequence;
static uint32_t active_ticks[3],update_us;
bool board_sampling_phase_is_ready(void) { return true; }
static uint16_t fixed_count;
static unsigned enables,early_enables,ug_writes;

static void natural_update()
{
    update_us=now_us;
    active_ticks[0]=pwm_tim1.CCR1.value; active_ticks[1]=pwm_tim1.CCR2.value; active_ticks[2]=pwm_tim1.CCR3.value;
    pwm_tim1.SR.value|=TIM_SR_UIF;
}

void pwm_model_access(unsigned, bool) {}

static bool ccr_cross_update;
void pwm_model_written(unsigned id, uint32_t value)
{
    if(id==R_CCR2 && ccr_cross_update){ccr_cross_update=false;natural_update();}
    if (id==R_EGR) { ++ug_writes; }
    if (id==R_BDTR && (value & TIM_BDTR_MOE)) {
        ++enables;
        if (active_ticks[0]!=0u || active_ticks[1]!=0u || active_ticks[2]!=0u) { ++early_enables; }
    }
    if (id==R_CRH && (value & 0xfffu)==0xaaau) {
        CHECK(!(pwm_tim1.BDTR.value & TIM_BDTR_MOE));
        CHECK(pwm_tim1.CCER.value==0x111u);
    }
}

uint32_t board_enter_critical(void) { uint32_t old=mask;mask=1u;return old; }
void board_leave_critical(uint32_t old) { mask=old; }
uint32_t board_get_time_us(void) { return now_us; }
uint32_t board_get_time_us_locked(void) { CHECK(mask==1u);return board_get_time_us(); }
uint32_t board_update_reject_detail(void){return (3u<<24)|(now_us-update_us);}
bool board_get_update_time_us(uint32_t *event) {
    CHECK(mask==1u);uint32_t before=board_get_time_us_locked();
    uint32_t after=board_get_time_us_locked();
    if (after-before>2u || after-update_us>999u) { return false; }
    *event=update_us;return true;
}
static char scan_wire[257];
static bool capture_flow;
static unsigned flow_count;
static char flow_lines[256][257];
static unsigned count_flow(const char *prefix)
{
    unsigned count=0u;
    for (unsigned i=0u;i<flow_count;++i) { if (std::strncmp(flow_lines[i],prefix,std::strlen(prefix))==0) { ++count; } }
    return count;
}
bool board_serial_is_busy(void) { return false; }
bool board_start_serial_write(const char *bytes,uint32_t length)
{ CHECK(length<=256u);std::memcpy(scan_wire,bytes,length);scan_wire[length]='\0';
  if (capture_flow) { CHECK(flow_count<256u);std::memcpy(flow_lines[flow_count++],scan_wire,length+1u); }
  return true; }

static motor_log_snapshot_t status()
{
    motor_action_t ignored;
    motor_log_snapshot_t snapshot;
    CHECK(motor_runtime_read_reply(&snapshot,&ignored));
    return snapshot;
}
static void sample()
{
    ++sequence;
    board_encoder_frame_t e={};
    e.sequence=sequence;e.raw_angle_count=fixed_count;
    e.read_started_us=now_us-50u;e.read_completed_us=now_us-28u;e.is_valid=true;
    motor_sample_t s=board_make_sample(sequence,now_us,2027u,2028u,&e);
    motor_runtime_handle_sample(&s);
    motor_runtime_poll_feedback();
}
static void reset(uint32_t base=0u,uint32_t initial_sequence=0u)
{
    capture_flow=false;flow_count=0u;
    ccr_cross_update=false;
    mask=0u; fixed_count=0u; update_us=base;
    enables=0u; early_enables=0u; ug_writes=0u; sequence=initial_sequence; now_us=base;
    pwm_tim1.BDTR.value=TIM_BDTR_BKE | TIM_BDTR_OSSI | TIM_BDTR_OSSR;
    pwm_tim1.CCER.value=0u;pwm_tim1.DIER.value=0u;pwm_tim1.SR.value=0u;
    pwm_tim1.PSC.value=0u;pwm_tim1.ARR.value=1800u;pwm_tim1.CR1.value=TIM_CR1_CEN;pwm_tim1.CNT.value=0u;
    /* 按生产顺序：MX_TIM1_Init只置CMS，CEN由board_start_sampling置；IDLE快照因此看到CEN=0。 */
    pwm_tim1.CR1.value=TIM_CR1_CMS;pwm_tim1.RCR.value=39u;
    pwm_tim1.CCMR1.value=TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;pwm_tim1.CCMR2.value=TIM_CCMR2_OC3PE;
    pwm_tim1.CCR1.value=0u;pwm_tim1.CCR2.value=0u;pwm_tim1.CCR3.value=0u;
    pwm_gpiob.IDR.value=GPIO_PIN_12;pwm_gpioa.CRH.value=0xa5bcd222u;
    motor_runtime_init();command_init();board_initialize_output();
    pwm_tim1.CR1.value|=TIM_CR1_CEN; /* 对应board_start_sampling；IDLE配置快照已在其之前记录。 */
    motor_runtime_finish_boot(true);
    for (unsigned i=0u;i<100u;++i) { now_us+=100u;sample(); }
    CHECK(status().state==MOTOR_RUNTIME_DISABLED &&
          (CONTROL2_SENSORLESS || status().feedback_is_ready));
    CHECK((pwm_gpioa.CRH.value & ~0xfffu)==0xa5bcd000u);
}
static void open_window()
{
    natural_update();TIM1_UP_IRQHandler();
    if (status().state==MOTOR_RUNTIME_STARTING) {
        now_us+=1000u;natural_update();TIM1_UP_IRQHandler();
    }
}
static void check_closed()
{
    CHECK(!(pwm_tim1.BDTR.value & TIM_BDTR_MOE));
    CHECK(pwm_tim1.CCER.value==0u && (pwm_gpioa.CRH.value & 0xfffu)==0x222u);
    CHECK(early_enables==0u && ug_writes==0u && mask==0u);
}
static void timer_tick(uint32_t delta)
{
    for (uint32_t i=0u;i<delta;++i) {
        ++now_us;pwm_tim3.CNT.value=(pwm_tim3.CNT.value+1u)&65535u;
        if ((pwm_tim3.DIER.value & TIM_DIER_CC1IE) && pwm_tim3.CNT.value==pwm_tim3.CCR1.value) {
            pwm_tim3.SR.value|=TIM_SR_CC1IF;TIM3_IRQHandler();
        }
    }
}
/** 1ms前台轮询，期间真实runtime继续收100us样本，不借大时间跳跃补认手势。 */
static void button_steps(bool pressed,unsigned milliseconds)
{
    for (unsigned ms=0u;ms<milliseconds;++ms) {
        now_us+=1000u;sample(); /* 测试配置约1kHz真实输入节奏。 */
        motor_runtime_poll_button(pressed,now_us);
    }
}
