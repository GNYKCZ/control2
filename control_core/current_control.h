#ifndef CURRENT_CONTROL_H
#define CURRENT_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float kp_V_per_A, ki_V_per_A_s, tracking_gain_per_s; /* 两轴共用增益，各自维护积分。 */
    float reference_limit_A, modulation_limit;
    float minimum_dt_s, maximum_dt_s;
} current_control_config_t;

typedef struct {
    float integral_d_V, integral_q_V;
} current_control_state_t;

typedef struct {
    float current_u_A, current_v_A;
    uint16_t phase; /* 14 位电角度，一圈 16384 个计数。 */
    float reference_d_A, reference_q_A;
    float bus_voltage_V, dt_s;
} current_control_input_t;

typedef struct {
    float current_d_A, current_q_A;
    float limited_voltage_d_V, limited_voltage_q_V;
    float duty_u, duty_v, duty_w;
    bool is_voltage_limited;
} current_control_output_t;

/* 计算一拍电流 PI 与 SVPWM。失败时保留积分并清空非空输出。
 * 使用临时积分调用后，板级须等三相 PWM 装载确认才提交新积分。 */
bool current_control_step(current_control_state_t *state, current_control_config_t config,
                          current_control_input_t input, current_control_output_t *output);

#endif
