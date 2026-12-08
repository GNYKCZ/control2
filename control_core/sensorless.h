#ifndef SENSORLESS_H
#define SENSORLESS_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SL_WAIT, SL_ALIGN, SL_RAMP, SL_BLEND, SL_RUN, SL_FAILED
} sl_stage_t;

typedef enum {
    SL_OK, SL_BAD_SAMPLE, SL_NO_LOCK, SL_LOST_LOCK, SL_OVERSPEED
} sl_fault_t;

typedef enum {
    SL_SPEED_PI, SL_SPEED_PI_DOB, SL_SPEED_MPC
} sl_speed_mode_t;

typedef struct {
    float alpha, beta;
} sl_vector_t;

typedef struct {
    float previous_a, present_a, inverse_resistance;
    float mpc_error_gain, mpc_move_share;
} sl_model_t;

typedef struct {
    sl_vector_t predicted_current, filtered_emf, previous_voltage;
    float pll_angle, pll_speed, pll_integral;
    float open_angle, speed_integral, speed_ref;
    float encoder_speed;
    float previous_q_ref, measured_q_previous;
    float load_speed, load_current;
    uint16_t previous_encoder, lock_ticks, loss_ticks, stage_tick;
    bool seeded, have_encoder, have_voltage, load_observer_ready;
    sl_stage_t stage;
} sl_state_t;

typedef struct {
    float current_u, current_v;
    uint16_t ccr_u, ccr_v, ccr_w, encoder_phase;
    uint32_t elapsed_us;
} sl_input_t;

typedef struct {
    float angle, estimated_angle, estimated_speed, encoder_speed, speed_ref;
    float current_d_ref, current_q_ref, emf, phase_residual;
    sl_stage_t stage;
    bool phase_is_aligned;
} sl_output_t;

typedef struct {
    int direction;
    bool encoder_control;
    float target_omega_m, startup_omega_e;
    sl_speed_mode_t speed_mode;
} sl_command_t;

#define SL_PERIOD_S 0.001f
#define SL_PWM_TOP 1800u
#define SL_BUS_V 12.0f
#define SL_CURRENT_REF_LIMIT_A 0.040f
#define MOTOR_POLE_PAIRS 7u

bool sl_model_prepare(sl_model_t *model, float resistance, float inductance);
sl_fault_t sl_step(sl_state_t *state, const sl_model_t *model, sl_input_t in,
                  sl_command_t command, sl_output_t *out);
unsigned sl_angle_phase(float angle);

#endif
