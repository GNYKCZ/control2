/* 使用生产 ADC 函数、PendSV、runtime 和 PWM 门控。定时寄存器与电机是主机模型。 */
#include <algorithm>
#include <cmath>
extern "C" {
#include "current_loop.h"
}
#include "pwm_fixture.h"
#include "../pmsm_model.h"

static bool current_pending, witness_gap, witness_old;
extern "C" void board_request_current_irq(void) { current_pending=true; }
#include "production_control_irq.h"

struct TestAdc { uint32_t SR, JDR1; };
static TestAdc test_adc1, test_adc2;
#define ADC1 (&test_adc1)
#define ADC2 (&test_adc2)
#define ADC_SR_JEOC 4u
#define ADC_SR_JSTRT 8u
#define GPIO_PIN_4 16u
#define sample_sequence sequence
static board_encoder_frame_t completed_encoder;
static unsigned sampling_phase_frames;
static bool sampling_phase_failed;
static bool sampling_phase_is_valid() { return true; }
#include "production_adc_irq.h"
#undef sample_sequence

static void send_adc(uint16_t u, uint16_t v, bool complete=true)
{
    completed_encoder={};
    if (!CONTROL2_SENSORLESS || CONTROL2_WITNESS) {
        completed_encoder.sequence=sequence+1u;
        completed_encoder.raw_angle_count=fixed_count;
        completed_encoder.read_started_us=now_us-(witness_old ? 500u : 75u);
        completed_encoder.read_completed_us=completed_encoder.read_started_us+22u;
        completed_encoder.is_valid=!witness_gap;
    }
    ADC1->SR=ADC_SR_JEOC;
    ADC2->SR=complete ? ADC_SR_JEOC : 0u;
    ADC1->JDR1=u;
    ADC2->JDR1=v;
    ADC1_2_IRQHandler();
}

static void prepare(uint32_t base=0u,uint32_t initial_sequence=0u)
{
    current_pending=witness_gap=witness_old=false;
    reset(base,initial_sequence);
    if (CONTROL2_SENSORLESS) {
        CHECK(!status().feedback_is_ready);
    } else {
        while (fixed_count!=CONTROL2_ENCODER_ZERO) {
            unsigned delta=CONTROL2_ENCODER_ZERO-fixed_count;
            fixed_count=(uint16_t)(fixed_count+std::min(delta,16u));
            button_steps(false,1);
        }
    }
    button_steps(false,300);
    CHECK(motor_runtime_restart_zero());
    button_steps(false,512);
    CHECK(motor_runtime_zero_is_ready());
}

static uint32_t arm(bool rollover=false)
{
    prepare(rollover ? UINT32_MAX-1200000u : 0u,rollover ? UINT32_MAX-1200u : 0u);
    button_steps(true,21);
    button_steps(false,21);
    CHECK(status().state==MOTOR_RUNTIME_STARTING);
    open_window();
    CHECK(status().state==MOTOR_RUNTIME_ACTIVE);
    CHECK(enables==1u && early_enables==0u);
    motor_log_snapshot_t log;
    motor_action_t action;
    CHECK(motor_runtime_read_reply(&log,&action));
    return action.started_us;
}

/* 从开关两路时序独立积分 REF RC，100ns 固定子步并在 ADC 孔径求平均。 */
static double ref_update(double& state,unsigned u,unsigned v)
{
    const double conductance=2.0/10000.0+2.0/1020000.0;
    const double tau=0.01/conductance;
    double area=0.0;
    for (unsigned step=0;step<10000u;++step) {
        unsigned pos=step%500u;
        double carrier=(std::min(pos,499u-pos)+0.5)*7.2;
        double source=12.0*((carrier<u)+(carrier<v))/(1020000.0*conductance);
        double mid=state+0.05/tau*(source-state);
        state+=0.1/tau*(source-mid);
        if (step>=2500u && step<=2506u) {
            area+=mid*(step==2506u ? 0.025 : 0.1);
        }
    }
    return area/0.625;
}

enum DriveCase { NOMINAL, STALL, CURRENT_SPIKE, LOAD_STEP, HEAVY_LOAD_STEP, NOISY_LOAD_STEP, ROLLOVER };
static const unsigned load_at=1920u, unload_at=2240u;

struct LoadComparison {
    double unloaded_rpm[unload_at-load_at];
    bool apply_load;
};

static int adc_noise(uint32_t& state)
{
    state=1664525u*state+1013904223u;
    return (int)((state>>24u)%5u)-2;
}

static void drive(DriveCase scenario, LoadComparison *comparison=nullptr)
{
    uint32_t start=arm(scenario==ROLLOVER);
    const unsigned disturbance_ms=1800u;
    const bool apply_load=comparison && comparison->apply_load;
    const double load=scenario==HEAVY_LOAD_STEP ? 0.00090 : 0.00030;
    plant_t plant={};
    plant.theta=CONTROL2_SENSORLESS ? (CONTROL2_DIRECTION<0 ? -0.7 : 1.1) : 0.0;
    plant.resistance=5.5;
    plant.inductance=.00081;
    plant.inertia=scenario==HEAVY_LOAD_STEP ? .00003125 : .000025;
    plant.mechanically_locked=!CONTROL2_ROTATION;
    const unsigned action_ms=CONTROL2_ROTATION ? CONTROL2_ACTION_US/1000u : 250u;
    double plateau_q=0.0;
    double ref_state=0.0;
    double below_target=0.0, paired_drop=0.0, unload_peak=0.0;
    double sum_error=0.0, sum_tail=0.0, square_tail=0.0;
    unsigned in_band=0;
    uint32_t noise_state=137u;
    uint64_t pwm_digest=UINT64_C(14695981039346656037);
    for (unsigned ms=0;ms<=action_ms;++ms) {
        if (ms) {
            timer_tick(start+ms*1000u-now_us);
            natural_update();
            TIM1_UP_IRQHandler();
        }
        unsigned applied[]={active_ticks[0],active_ticks[1],active_ticks[2]};
        pwm_digest=(pwm_digest ^ ms)*UINT64_C(1099511628211);
        for (unsigned ticks : applied) {
            pwm_digest=(pwm_digest ^ ticks)*UINT64_C(1099511628211);
        }
        double bias=ref_update(ref_state,applied[0],applied[1]);
        plant_step(&plant,applied,0.00025);
        if (ms==125u) { plateau_q=plant.ib; }
        timer_tick(252u);
        fixed_count=(uint16_t)((CONTROL2_ENCODER_ZERO +
                     (int32_t)llround(plant.theta/(14.0*3.14159265358979323846)*16384.0)) & 16383u);
        witness_gap=CONTROL2_WITNESS && ms>=1600 && ms<1700;
        witness_old=CONTROL2_WITNESS && ms==1800;
        double sample_a=plant.ia, sample_b=plant.ib;
        if (scenario==CURRENT_SPIKE && ms==disturbance_ms) {
            // Disturb both ADC channels for one sample, without changing the plant current.
            sample_a-=0.050*cos(plant.theta);
            sample_b-=0.050*sin(plant.theta);
        }
        long adc_u=lround(2027+(bias+sample_a)/.0008056640625);
        long adc_v=lround(2028+(bias-.5*sample_a+.5*sqrt(3.0)*sample_b)/.0008056640625);
        if (scenario==NOISY_LOAD_STEP && ms>=load_at-80u) {
            adc_u+=adc_noise(noise_state);
            adc_v+=adc_noise(noise_state);
        }
        send_adc((uint16_t)adc_u,(uint16_t)adc_v);
        if (current_pending) {
            current_pending=false;
            PendSV_Handler();
        }
        motor_runtime_poll_feedback();
        if (status().state!=MOTOR_RUNTIME_ACTIVE) { break; }
        CHECK(status().feedback_is_ready!=CONTROL2_SENSORLESS);
        if (comparison && ms>=load_at) {
            double rpm=CONTROL2_DIRECTION*plant.omega/0.104719755;
            double error=CONTROL2_TARGET_RPM-rpm;
            if (ms<unload_at) {
                if (apply_load) {
                    below_target=fmax(below_target,error);
                    paired_drop=fmax(paired_drop,comparison->unloaded_rpm[ms-load_at]-rpm);
                    sum_error+=fabs(error);
                    in_band=fabs(error)<=1.0 ? in_band+1u : 0u;
                    if (ms>=unload_at-80u) { sum_tail+=rpm; square_tail+=rpm*rpm; }
                } else {
                    comparison->unloaded_rpm[ms-load_at]=rpm;
                }
            } else if (apply_load) {
                unload_peak=fmax(unload_peak,-error);
            }
        }
        plant_step(&plant,applied,0.00075);
        if (apply_load && ms==load_at-1u) { plant.torque_load=CONTROL2_DIRECTION*load; }
        if (apply_load && ms==unload_at-1u) { plant.torque_load=0.0; }
        if (scenario==STALL && ms==disturbance_ms) {
            CHECK(CONTROL2_DIRECTION*plant.omega>6.0);
            plant.mechanically_locked=true;
            plant.omega=0.0;
        }
    }
    check_closed();
    capture_flow=true;
    flow_count=0;
    while (current_loop_report_poll()) {}
    capture_flow=false;
    if (scenario==STALL) {
        CHECK(status().state==MOTOR_RUNTIME_FAULT);
        CHECK(count_flow(CONTROL2_WITNESS ? "P1K1,00050003,00000049," : "P1K1,00050002,00000049,")==1u);
        const uint32_t stop_delay_us=now_us-start-disturbance_ms*1000u;
        CHECK(stop_delay_us>=35000u && stop_delay_us<50000u);
        std::printf("Stall to PWM off: %.3f ms\n",stop_delay_us/1000.0);
    } else {
        CHECK(status().state==MOTOR_RUNTIME_DISABLED);
        CHECK(count_flow("P1K1,")==0u);
        if (!CONTROL2_ROTATION) {
            CHECK(count_flow("P1D1,")==250u);
            CHECK(plateau_q>0.014 && plateau_q<0.026);
            return;
        }
        CHECK(count_flow("P1D1,")==125u);
        const double target_rad_s=CONTROL2_DIRECTION*CONTROL2_TARGET_RPM*0.104719755;
        if (comparison) {
            if (!apply_load) { return; }
            unsigned saturated_points=0;
            for (unsigned i=0;i<flow_count;++i) {
                unsigned index, adc_sequence, stamp, iq_ref;
                if (std::sscanf(flow_lines[i],"P1D1,%x,%x,%x,%x,",&index,&adc_sequence,&stamp,&iq_ref)!=4) { continue; }
                CHECK(std::abs((int32_t)iq_ref)<=40);
                unsigned ms=(stamp-start)/1000u;
                if (ms>=load_at && ms<unload_at && std::abs((int32_t)iq_ref)==40) { ++saturated_points; }
            }
            const double mean_tail=sum_tail/80.0;
            const double jitter=sqrt(fmax(0.0,square_tail/80.0-mean_tail*mean_tail));
            const int recovered_ms=in_band>=30u ? (int)(unload_at-load_at-in_band) : -1;
            std::printf("LOAD_STEP,%u,%+.0f,%u,%.0f,%.2f,%u,%.3f,%.3f,%d,%.3f,%.3f,%u,%.3f\n",
                        (unsigned)CONTROL2_SPEED_MODE,(double)(CONTROL2_DIRECTION*CONTROL2_TARGET_RPM),
                        (unsigned)CONTROL2_ACQUIRE_RPM,load*1000000.0,plant.inertia/.000025,
                        scenario==NOISY_LOAD_STEP ? 2u : 0u,
                        below_target,paired_drop,recovered_ms,sum_error/(unload_at-load_at),jitter,
                        saturated_points*20u,unload_peak);
            return;
        }
        CHECK(fabs(plant.omega-target_rad_s)<0.85);
        if (scenario==ROLLOVER) {
            unsigned previous_sequence=0u,previous_stamp=0u;
            bool wrapped_sequence=false,wrapped_stamp=false;
            for (unsigned i=0;i<flow_count;++i) {
                unsigned index,sequence,stamp;
                if (std::sscanf(flow_lines[i],"P1D1,%x,%x,%x,",&index,&sequence,&stamp)!=3) { continue; }
                if (index) {
                    CHECK(sequence-previous_sequence==20u && stamp-previous_stamp==20000u);
                    wrapped_sequence|=sequence<previous_sequence;
                    wrapped_stamp|=stamp<previous_stamp;
                }
                previous_sequence=sequence;previous_stamp=stamp;
            }
            CHECK(wrapped_sequence && wrapped_stamp);
            return;
        }
        if (scenario==CURRENT_SPIKE) {
            bool paused=false, resumed=false;
            for (unsigned i=0;i<flow_count;++i) {
                unsigned index, sample_sequence_value, stamp, iq_ref;
                if (std::sscanf(flow_lines[i],"P1D1,%x,%x,%x,%x,",&index,&sample_sequence_value,
                                &stamp,&iq_ref)!=4) { continue; }
                if (stamp-start==disturbance_ms*1000u+252u) {
                    std::printf("Injected ADC sample q reference: %d mA\n",(int32_t)iq_ref);
                    CHECK(iq_ref==0u);
                    paused=true;
                } else if (stamp-start==(disturbance_ms+20u)*1000u+252u) {
                    resumed=iq_ref!=0u;
                }
            }
            CHECK(paused && resumed);
            return;
        }
        for (unsigned i=0;i<flow_count;++i) { std::fputs(flow_lines[i],stdout); }
        std::printf("PWM_DIGEST %016llx\n", (unsigned long long)pwm_digest);
    }
}

static void receive_command(const char *command)
{
    for (; *command; ++command) {
        command_receive_byte((uint8_t)*command,now_us);
    }
}

static void send_stop()
{
    receive_command("P1C1,00000001,02,F4B5\r\n");
}

static void check_command_frames()
{
    reset();
    capture_flow=true;
    command_start(now_us);
    while (command_poll(now_us)) {}
    CHECK(count_flow("FW1,")==1u);

    receive_command("P1C1,00000001,01,A1E6\r\n");
    while (command_poll(now_us)) {}
    receive_command("P1C1,00000002,05,83F0\r\n");
    while (command_poll(now_us)) {}
    receive_command("P1C1,00000003,08,5FFD\r\n");
    while (command_poll(now_us)) {}
    CHECK(count_flow("P1R2,00000001,01,00,")==1u);
    CHECK(count_flow("P1Z1,00000002,05,00,")==1u);
    CHECK(count_flow("P1R2,00000003,08,04,")==1u);
    CHECK(enables==0u);
    capture_flow=false;
    for (unsigned i=0u;i<flow_count;++i) { std::fputs(flow_lines[i],stdout); }
}

static void check_stop_before_start()
{
    prepare();
    send_stop();
    CHECK(!motor_runtime_zero_is_ready());
    CHECK(!motor_runtime_restart_zero());
    button_steps(false,21);
    button_steps(true,21);
    button_steps(false,21);
    natural_update();
    TIM1_UP_IRQHandler();
    CHECK(status().state==MOTOR_RUNTIME_DISABLED);
    CHECK(enables==0u);
    check_closed();
}

static void check_start_deadline()
{
    prepare();
    button_steps(true,21);
    button_steps(false,21);
    CHECK(status().state==MOTOR_RUNTIME_STARTING);
    timer_tick(3000u);
    CHECK(status().state==MOTOR_RUNTIME_FAULT);
    CHECK(status().fault_flags & MOTOR_FAULT_START_TIME);
    open_window();
    CHECK(enables==0u);
    check_closed();
}

static void check_trip_axis()
{
    arm();
    timer_tick(252u);
    double reference=0.0;
    const double bias=ref_update(reference,900u,900u);
    const double theta=-CONTROL2_DIRECTION*3.14159265358979323846/3.0;
    const double alpha=0.10*cos(theta)-0.16*sin(theta);
    const double beta=0.10*sin(theta)+0.16*cos(theta);
    send_adc((uint16_t)lround(2027+(bias+alpha)/.0008056640625),
             (uint16_t)lround(2028+(bias-.5*alpha+.5*sqrt(3.0)*beta)/.0008056640625));
    CHECK(current_pending);
    PendSV_Handler();
    CHECK(status().state==MOTOR_RUNTIME_FAULT);
    check_closed();
    capture_flow=true;
    flow_count=0;
    while (current_loop_report_poll()) {}
    capture_flow=false;
    CHECK(count_flow("P1E1,00000008,")==1u);
    CHECK(count_flow("P1E1,00000007,")==0u);
}

int main(int argc, char **argv)
{
    if (argc == 2) {
        const bool adc_fault = std::strcmp(argv[1], "--idle-adc-fault") == 0;
        CHECK(adc_fault || std::strcmp(argv[1], "--idle-sample-fault") == 0);
        reset();
        capture_flow=true;
        command_start(now_us);
        while (command_poll(now_us)) {}
        if (adc_fault) {
            send_adc(2027u,2028u,false);
        } else {
            motor_runtime_check_deadline(now_us + BOARD_SAMPLE_GAP_LIMIT_US + 1u);
        }
        CHECK(status().state == MOTOR_RUNTIME_FAULT);
        while (current_loop_report_poll()) {}
        // A later IRQ must preserve the first evidence without exporting another header.
        if (adc_fault) { send_adc(2027u,2028u,false); }
        else { motor_runtime_latch_fault(MOTOR_FAULT_SAMPLE); }
        while (current_loop_report_poll()) {}
        CHECK(count_flow("P1D0,") == 1u && count_flow("P1D1,") == 0u);
        CHECK(count_flow("P1K1,") == (adc_fault ? 1u : 0u));
        CHECK(enables == 0u);
        check_closed();
        for (unsigned i=0u; i<flow_count; ++i) { std::fputs(flow_lines[i],stdout); }
        return 0;
    }
    check_command_frames();
    check_stop_before_start();
    check_start_deadline();
    drive(NOMINAL);
    if (!CONTROL2_ROTATION) {
        puts("PASS 20 mA current baseline and STOP before PA12");
        return 0;
    }
    if (!CONTROL2_SENSORLESS) {
        puts("PASS encoder closed loop and parallel SMO through production firmware path");
        return 0;
    }
    drive(STALL);
    drive(CURRENT_SPIKE);
    if (!CONTROL2_WITNESS && CONTROL2_SPEED_MODE==0 && CONTROL2_DIRECTION>0) { drive(ROLLOVER); }
    if (!CONTROL2_WITNESS) {
        const DriveCase load_cases[]={LOAD_STEP, HEAVY_LOAD_STEP, NOISY_LOAD_STEP};
        for (DriveCase scenario : load_cases) {
            LoadComparison comparison={};
            drive(scenario,&comparison);
            comparison.apply_load=true;
            drive(scenario,&comparison);
        }
    }
    check_trip_axis();

    arm();
    timer_tick(252u);
    send_adc(2027u,2028u,false);
    CHECK(status().state==MOTOR_RUNTIME_FAULT);
    check_closed();

    arm();
    timer_tick(252u);
    send_adc(2027u,2028u);
    ccr_cross_update=true;
    PendSV_Handler();
    CHECK(status().state==MOTOR_RUNTIME_FAULT);
    check_closed();

    arm();
    timer_tick(3300u);
    CHECK(status().state==MOTOR_RUNTIME_FAULT);
    check_closed();

    arm();
    pwm_tim1.BDTR.value&=~TIM_BDTR_MOE;
    pwm_tim1.SR.value|=TIM_SR_BIF;
    TIM1_BRK_IRQHandler();
    CHECK(status().state==MOTOR_RUNTIME_FAULT);
    check_closed();

    arm();
    timer_tick(252u);
    send_adc(2027u,2028u);
    CHECK(current_pending);
    send_stop();
    PendSV_Handler();
    natural_update();
    TIM1_UP_IRQHandler();
    check_closed();
    puts("PASS sensorless take-over, transient ADC spike recovery, current trip axis, stall, missing ADC, Break and STOP");
}
