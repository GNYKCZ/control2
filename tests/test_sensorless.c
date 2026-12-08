#include "sensorless.h"
#include "current_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define PI 3.14159265358979323846
#define PWM_PERIOD 0.001
#define RAD_S_PER_RPM 0.104719755f
#define NOMINAL_INERTIA 0.000025

#include "pmsm_model.h"

static double round_angle_error(double actual, double estimated)
{
    return remainder(actual-estimated, 2*PI);
}

static void check_observer_model(void)
{
    sl_model_t m;
    assert(!sl_model_prepare(&m, 0.0f, .00081f));
    assert(!sl_model_prepare(&m, 5.5f, NAN));
    assert(sl_model_prepare(&m, 5.5f, .00081f));
    const sl_command_t command={1,false,90.0f*RAD_S_PER_RPM,52.0f,SL_SPEED_PI};
    sl_state_t zero={0}, edge={0};
    sl_output_t ignored;
    sl_input_t input={.ccr_u=901,.ccr_v=901,.ccr_w=901};
    assert(sl_step(&zero,&m,input,command,&ignored)==SL_OK);
    assert(zero.previous_voltage.alpha==0 && zero.previous_voltage.beta==0);
    input.ccr_u=952; input.ccr_v=input.ccr_w=848;
    assert(sl_step(&edge,&m,input,command,&ignored)==SL_OK);
    assert(fabs(edge.previous_voltage.alpha - 12.0*104.0/2700.0) < 1e-6);
    assert(edge.previous_voltage.beta==0);
}

static void check_speed_constraints(void)
{
    sl_model_t model;
    assert(sl_model_prepare(&model,5.5f,.00081f));
    const sl_input_t input={.ccr_u=900,.ccr_v=900,.ccr_w=900,.elapsed_us=1800252u};
    for (int direction=-1; direction<=1; direction+=2) {
        for (sl_speed_mode_t mode=SL_SPEED_PI; mode<=SL_SPEED_MPC; ++mode) {
            const sl_command_t command={direction,false,11.0f,50.0f,mode};
            const sl_state_t running={.filtered_emf={0.0f,direction*0.18f},
                .pll_integral=direction*49.0f,.speed_ref=direction*11.0f,
                .seeded=true,.have_voltage=true,.stage=SL_RUN};
            sl_output_t out;
            sl_state_t state=running;
            assert(sl_step(&state,&model,input,command,&out)==SL_OK);
            assert(fabsf(out.current_q_ref-direction*0.012f)<1e-6f);
            state=running;
            state.previous_q_ref=direction*0.036f;
            assert(sl_step(&state,&model,input,command,&out)==SL_OK);
            assert(fabsf(out.current_q_ref-direction*0.040f)<1e-6f);
        }
    }
}

/* 向速度环提供已锁定的合成 PLL 读数。实际 SMO/ADC/PWM 连通性另由固件路径测试覆盖。 */
static float step_locked_speed(sl_state_t *state, const sl_model_t *model,
                               sl_command_t command, float measured_speed)
{
    state->filtered_emf=(sl_vector_t){0.0f,command.direction*0.18f};
    state->pll_angle=0.0f;
    state->pll_integral=MOTOR_POLE_PAIRS*measured_speed;
    const sl_input_t input={.ccr_u=900,.ccr_v=900,.ccr_w=900,.elapsed_us=1800252u};
    sl_output_t out;
    assert(sl_step(state,model,input,command,&out)==SL_OK && out.stage==SL_RUN);
    assert(fabsf(out.estimated_speed-measured_speed)<1e-5f);
    return out.current_q_ref;
}

static void check_load_observer(void)
{
    const double torque_per_amp=0.026985, damping=0.000008;
    const double decay=exp(-damping*0.001/NOMINAL_INERTIA);
    sl_model_t model;
    assert(sl_model_prepare(&model,5.5f,.00081f));
    for (int direction=-1; direction<=1; direction+=2) {
        double speed=direction*8.0;
        const double measured_iq=direction*0.008;
        const sl_command_t command={direction,false,9.4f,50.0f,SL_SPEED_PI_DOB};
        sl_state_t state={.speed_ref=direction*9.4f,.seeded=true,.have_voltage=true,.stage=SL_RUN};
        for (unsigned k=0; k<900u; ++k) {
            const double torque_load=k>=200u && k<600u ? direction*0.00030 : 0.0;
            const double equilibrium=(torque_per_amp*measured_iq-torque_load)/damping;
            speed=equilibrium + decay*(speed-equilibrium);
            state.measured_q_previous=(float)measured_iq;
            step_locked_speed(&state,&model,command,(float)speed);
            if (k==180u || k==580u || k==880u) {
                assert(fabs(state.load_current-torque_load/torque_per_amp)<0.00002);
            }
        }
    }
    puts("PASS DOB load sign and convergence after load and unload in both directions");
}

static double rollout_cost(double speed, double target, double load, double previous, double iq)
{
    double equilibrium=load+0.000008*target/0.026985;
    double current_error=iq-equilibrium, move=iq-previous;
    double cost=23000.0*current_error*current_error+13000.0*move*move;
    for (unsigned n=0; n<32u; ++n) {
        speed+=0.001*(0.026985*(iq-load)-0.000008*speed)/NOMINAL_INERTIA;
        double error=speed-target;
        cost+=error*error;
    }
    return cost;
}

static void check_mpc_prediction(void)
{
    const float speeds[]={7.0f,9.2f,10.8f,13.2f};
    const float prior_currents[]={-0.039f,-0.015f,0.0f,0.018f,0.039f};
    sl_model_t model;
    assert(sl_model_prepare(&model,5.5f,.00081f));
    for (int direction=-1; direction<=1; direction+=2) {
        const sl_command_t command={direction,false,10.2f,50.0f,SL_SPEED_MPC};
        for (unsigned i=0; i<sizeof speeds/sizeof speeds[0]; ++i) {
            const float speed=direction*speeds[i], target=direction*command.target_omega_m;
            for (unsigned j=0; j<sizeof prior_currents/sizeof prior_currents[0]; ++j) {
                const float prior=prior_currents[j], load=direction*0.009f;
                sl_state_t state={.speed_ref=target,.previous_q_ref=prior,.measured_q_previous=load,
                    .load_speed=speed/0.99968f,.load_current=load,.load_observer_ready=true,
                    .seeded=true,.have_voltage=true,.stage=SL_RUN};
                double chosen=step_locked_speed(&state,&model,command,speed);
                const double lower=fmax(-0.040,prior-0.012), upper=fmin(0.040,prior+0.012);
                const double grid_step=(upper-lower)/2048.0;
                double best=INFINITY, best_iq=lower;
                for (unsigned k=0; k<=2048u; ++k) {
                    double candidate=lower+k*grid_step;
                    double cost=rollout_cost(speed,target,load,prior,candidate);
                    if (cost<best) { best=cost; best_iq=candidate; }
                }
                assert(chosen>=lower-1e-8 && chosen<=upper+1e-8);
                assert(fabs(chosen-best_iq)<grid_step+2e-6);
            }
        }
    }
    puts("PASS MPC constrained solution against independent rollout grid in 40 states");
}

static sl_fault_t drive(sl_command_t command, double initial_angle, bool locked_before_start,
                        bool lock_after_transition, double resistance, double load, double inertia, unsigned id)
{
    int direction=command.direction;
    bool encoder_control=command.encoder_control;
    plant_t plant = {.theta=initial_angle, .resistance=resistance,
                     .inductance=.00081, .inertia=inertia,
                     .torque_load=direction*load, .mechanically_locked=locked_before_start};
    sl_model_t model;
    assert(sl_model_prepare(&model,5.5f,.00081f));
    const current_control_config_t cc={0.5f,150.0f,200.0f,
                                      0.04f,0.0577350269f,0.00099f,0.00101f};
    sl_state_t s={0};
    current_control_state_t current_state={0};
    unsigned ticks[]={900,900,900}, run_since=0, count=0;
    double square_angle=0, square_speed=0;
    float max_omega=0, max_current=0;
    bool aligned=false, ramped=false, blended=false;
    sl_fault_t fault=SL_OK;
    for (unsigned ms=0; ms<2500; ++ms) {
        plant_step(&plant,ticks,0.00025);
        double u=round(plant.ia/.000805664)*.000805664;
        double v=round((-.5*plant.ia+sqrt(3.0)*.5*plant.ib)/.000805664)*.000805664;
        unsigned encoder=(unsigned)llround(plant.theta/(2*PI)*16384.0)&16383u;
        /* 无感时故意传无效编码器计数，不能影响任何状态。 */
        sl_input_t in={(float)u,(float)v,(uint16_t)ticks[0],(uint16_t)ticks[1],(uint16_t)ticks[2],
                       encoder_control ? (uint16_t)encoder : UINT16_MAX, ms*1000+250};
        sl_output_t out;
        fault=sl_step(&s,&model,in,command,&out);
        if (fault!=SL_OK) {
            assert(out.stage==SL_FAILED);
            printf("case %u stops at %u ms reason=%d plant=%.3f peak=%.3f emf=%.3f\n",
                   id,ms,fault,plant.omega,max_omega,out.emf);
            break;
        }
        aligned |= out.stage==SL_ALIGN;
        ramped |= out.stage==SL_RAMP;
        blended |= out.stage==SL_BLEND;
        if (out.stage==SL_RUN && run_since==0 && !encoder_control) { run_since=ms; }
        max_omega=fmaxf(max_omega,(float)fabs(plant.omega));
        max_current=fmaxf(max_current,(float)hypot(plant.ia,plant.ib));
        assert(fabs(out.current_d_ref)<=.0401 && fabs(out.current_q_ref)<=.0401);
        if (ms>=1900 && !locked_before_start && !lock_after_transition && out.phase_is_aligned) {
            double theta_error=round_angle_error(plant.theta,out.estimated_angle);
            double speed_error=out.estimated_speed-plant.omega;
            square_angle += theta_error*theta_error;
            square_speed += speed_error*speed_error;
            ++count;
        }
        unsigned phase=sl_angle_phase(out.angle);
        current_control_input_t input={(float)u,(float)v,(uint16_t)phase,
                                       out.current_d_ref,out.current_q_ref,
                                       12.0f,0.001f};
        current_control_output_t y;
        assert(current_control_step(&current_state,cc,input,&y));
        plant_step(&plant,ticks,PWM_PERIOD-0.00025);
        ticks[0]=(unsigned)lround(y.duty_u*1800);
        ticks[1]=(unsigned)lround(y.duty_v*1800);
        ticks[2]=(unsigned)lround(y.duty_w*1800);
        for (unsigned n=0;n<3;++n) { assert(ticks[n]>=848 && ticks[n]<=952); }
        if (lock_after_transition && ms==1750) {
            assert(run_since>0);
            plant.mechanically_locked=true;
            plant.omega=0;
        }
    }
    if (locked_before_start || lock_after_transition) { return fault; }
    if (fault!=SL_OK) { return fault; }
    assert(encoder_control || (aligned && ramped && blended && run_since>0));
    assert(max_current<.065);
    assert(fabs(plant.omega-direction*command.target_omega_m)<.8);
    /* At 10 rpm the encoder loop must work even while back EMF is below PLL acquisition. */
    if (encoder_control && command.target_omega_m==10.0f*RAD_S_PER_RPM) {
        assert(count==0 && !s.seeded);
        assert(fabs(plant.omega-direction*command.target_omega_m)<.1);
        printf("case %u encoder low speed dir=%+d omega=%.3f rad/s, PLL not seeded\n",
               id,direction,plant.omega);
        return fault;
    }
    assert(count>=500);
    double angle_rms=sqrt(square_angle/count)*180.0/PI;
    double speed_rms=sqrt(square_speed/count);
    printf("case %u %s dir=%+d run=%u ms omega=%.3f rad/s peak_omega=%.3f valid=%u peak_i=%.3f A angle_rms=%.2f deg speed_rms=%.3f rad/s\n",
           id,encoder_control?"encoder":"sensorless",direction,run_since,plant.omega,max_omega,count,max_current,
           angle_rms,speed_rms);
    /* Nominal-speed regression keeps its 13 rad/s peak bound. A higher
       commanded speed still has to stay below the firmware overspeed threshold. */
    float allowed_peak=command.target_omega_m>90.0f*RAD_S_PER_RPM ? 15.7f : 13.0f;
    assert(max_omega<allowed_peak);
    if (!encoder_control && command.target_omega_m==105.0f*RAD_S_PER_RPM &&
        command.startup_omega_e==50.0f*RAD_S_PER_RPM*MOTOR_POLE_PAIRS) {
        assert(max_omega<RAD_S_PER_RPM*112.0f);
    }
    assert(angle_rms<10 && speed_rms<.40);
    return fault;
}

int main(void)
{
    setbuf(stdout,NULL);
    check_observer_model();
    check_speed_constraints();
    check_load_observer();
    check_mpc_prediction();
    unsigned id=0, failures=0;
    for (int direction=-1; direction<=1; direction+=2) {
        sl_command_t command={direction,true,90.0f*RAD_S_PER_RPM,72.0f*RAD_S_PER_RPM*MOTOR_POLE_PAIRS,SL_SPEED_PI};
        assert(drive(command,0,false,false,5.5,0,NOMINAL_INERTIA,++id)==SL_OK);
        command.encoder_control=false;
        for (unsigned k=0;k<8;++k) {
            sl_fault_t result=drive(command,0.17+k*PI/4,false,false,5.5,0,NOMINAL_INERTIA,++id);
            if (result!=SL_OK) { ++failures; }
        }
    }
    sl_command_t forward={1,false,90.0f*RAD_S_PER_RPM,72.0f*RAD_S_PER_RPM*MOTOR_POLE_PAIRS,SL_SPEED_PI};
    sl_command_t reverse=forward;
    reverse.direction=-1;
    assert(drive(forward,1.1,false,false,5.775,0.00004,NOMINAL_INERTIA,++id)==SL_OK);
    assert(drive(reverse,-1.1,false,false,5.225,0.00004,NOMINAL_INERTIA,++id)==SL_OK);
    assert(drive(forward,0,true,false,5.5,0,NOMINAL_INERTIA,++id)==SL_NO_LOCK);
    assert(drive(forward,0,false,true,5.5,0,NOMINAL_INERTIA,++id)==SL_LOST_LOCK);
    printf("nominal startup failures: %u\n",failures);
    assert(failures==0);
    const unsigned targets[]={65,105};
    const unsigned acquisitions[]={50,82};
    for (int direction=-1; direction<=1; direction+=2) {
        sl_command_t encoder={direction,true,10.0f*RAD_S_PER_RPM,72.0f*RAD_S_PER_RPM*MOTOR_POLE_PAIRS,SL_SPEED_PI};
        assert(drive(encoder,0,false,false,5.5,0,NOMINAL_INERTIA,++id)==SL_OK);
        encoder.target_omega_m=105.0f*RAD_S_PER_RPM;
        assert(drive(encoder,0,false,false,5.5,0,NOMINAL_INERTIA,++id)==SL_OK);
        for (unsigned target=0; target<2; ++target) {
            for (unsigned acquire=0; acquire<2; ++acquire) {
                sl_command_t command={direction,false,targets[target]*RAD_S_PER_RPM,
                                      acquisitions[acquire]*RAD_S_PER_RPM*MOTOR_POLE_PAIRS,SL_SPEED_PI};
                printf("corner target=%u rpm acquire=%u rpm dir=%+d: ",
                       targets[target],acquisitions[acquire],direction);
                assert(drive(command,0.7*direction,false,false,5.5,0,NOMINAL_INERTIA,++id)==SL_OK);
            }
        }
    }
    const double inertias[]={0.75*NOMINAL_INERTIA,1.25*NOMINAL_INERTIA};
    for (int direction=-1; direction<=1; direction+=2) {
        sl_command_t command={direction,false,105.0f*RAD_S_PER_RPM,50.0f*RAD_S_PER_RPM*MOTOR_POLE_PAIRS,SL_SPEED_PI};
        for (unsigned i=0; i<2; ++i) {
            assert(drive(command,0.7*direction,false,false,5.5,0,inertias[i],++id)==SL_OK);
        }
    }
    puts("PASS independent PMSM, handoff, speed damping with inertia variation, and fault cases");
}
