#include "sensorless.h"

#include <math.h>

#define PI 3.14159265358979323846f
#define TAU (2.0f * PI)
#define ELECTRICAL_PER_COUNT (TAU / 16384.0f)
#define EMF_ACQUIRE_V 0.075f
#define EMF_RELEASE_V 0.055f
#define EMF_FILTER_ALPHA 0.40f
#define ALIGN_MS 650u
#define RAMP_MS 700u
#define ACQUIRE_TIMEOUT_MS 1900u
#define LOCK_MS 70u
#define BLEND_MS 160u
#define LOSS_MS 35u
#define MAX_OMEGA_M 15.7f          /* 实验候选超速门限，约 150 rpm。 */
#define IQ_STEP_A 0.012f
/* PMSM 主机模型的标称参数，待实机辨识。 */
#define INERTIA_KG_M2 0.000025f
#define VISCOUS_FRICTION 0.000008f
#define TORQUE_PER_AMP (1.5f * MOTOR_POLE_PAIRS * 0.00257f)
#define SPEED_A (1.0f - SL_PERIOD_S * VISCOUS_FRICTION / INERTIA_KG_M2)
#define SPEED_B (SL_PERIOD_S * TORQUE_PER_AMP / INERTIA_KG_M2)
#define MPC_HORIZON 32u
#define MPC_CURRENT_WEIGHT 23000.0f
#define MPC_MOVE_WEIGHT 13000.0f

static float clip(float value, float limit)
{
    return fminf(fmaxf(value, -limit), limit);
}

/* 每步角度变化受速度上限约束，输入只来自两个已归一化的角度或一次短程外推。 */
static float wrap(float angle)
{
    if (angle >= PI) { angle -= TAU; }
    if (angle < -PI) { angle += TAU; }
    return angle;
}

unsigned sl_angle_phase(float angle)
{
    int32_t count = (int32_t)lroundf(angle / ELECTRICAL_PER_COUNT);
    return (unsigned)count & 16383u;
}

bool sl_model_prepare(sl_model_t *model, float resistance, float inductance)
{
    if (!model || !isfinite(resistance) || !isfinite(inductance) ||
        resistance <= 0.0f || inductance <= 0.0f) {
        return false;
    }
    /* 采样在 UEV 后 250us。相邻两采样间先用旧 CCR 750us，再用新 CCR 250us。
     * 在分段常电压模型上精确积分，避免 1ms 步长使前向欧拉 RL 模型失稳。 */
    model->previous_a = expf(-resistance * 0.00075f / inductance);
    model->present_a = expf(-resistance * 0.00025f / inductance);
    model->inverse_resistance = 1.0f / resistance;
    /* 每个预测周期使用同一个候选 Iq。准备阶段展开标量二次代价。 */
    float a_power = 1.0f, current_gain = 0.0f, cross_gain = 0.0f;
    float curvature = MPC_CURRENT_WEIGHT + MPC_MOVE_WEIGHT;
    for (unsigned k = 0; k < MPC_HORIZON; ++k) {
        a_power *= SPEED_A;
        current_gain = SPEED_A * current_gain + SPEED_B;
        cross_gain += a_power * current_gain;
        curvature += current_gain * current_gain;
    }
    model->mpc_error_gain = cross_gain / curvature;
    model->mpc_move_share = MPC_MOVE_WEIGHT / curvature;
    return isfinite(model->inverse_resistance) && model->present_a < 1.0f;
}

static sl_vector_t applied_voltage(uint16_t u, uint16_t v, uint16_t w)
{
    float scale = SL_BUS_V / (float)SL_PWM_TOP;
    return (sl_vector_t){
        scale * ((2.0f * u - v - w) / 3.0f),
        scale * ((float)v - w) * 0.57735026919f
    };
}

static float sliding_axis(const sl_model_t *model, float measured, float *estimate,
                          float previous_v, float present_v)
{
    float a_old = model->previous_a;
    float a_new = model->present_a;
    float a = a_old * a_new;
    float b = (1.0f - a) * model->inverse_resistance;
    float predicted = a * *estimate + model->inverse_resistance *
        (a_new * (1.0f - a_old) * previous_v + (1.0f - a_new) * present_v);
    /* 电流误差乘 1/b 转为等效电压。边界层内线性修正，边界层外限幅。 */
    float injection = clip((predicted - measured) / b, 0.50f);
    *estimate = predicted - b * injection;
    return injection;
}

static void observer(sl_state_t *s, const sl_model_t *m, sl_input_t in, int direction,
                     sl_output_t *out)
{
    sl_vector_t i = {in.current_u, (in.current_u + 2.0f * in.current_v) * 0.57735026919f};
    sl_vector_t v = applied_voltage(in.ccr_u, in.ccr_v, in.ccr_w);
    if (!s->have_voltage) {
        s->previous_voltage = v;
        s->predicted_current = i;
        s->have_voltage = true;
        return;
    }
    float a = sliding_axis(m, i.alpha, &s->predicted_current.alpha, s->previous_voltage.alpha, v.alpha);
    float b = sliding_axis(m, i.beta, &s->predicted_current.beta, s->previous_voltage.beta, v.beta);
    s->previous_voltage = v;
    s->filtered_emf.alpha += EMF_FILTER_ALPHA * (a - s->filtered_emf.alpha);
    s->filtered_emf.beta += EMF_FILTER_ALPHA * (b - s->filtered_emf.beta);
    a = s->filtered_emf.alpha;
    b = s->filtered_emf.beta;
    out->emf = sqrtf(a * a + b * b);
    if (!s->seeded && out->emf >= EMF_ACQUIRE_V) {
        s->pll_angle = atan2f(-(float)direction * a, (float)direction * b);
        s->seeded = true;
    }
    if (!s->seeded) { return; }
    if (out->emf >= EMF_RELEASE_V) {
        float cs = cosf(s->pll_angle);
        float sn = sinf(s->pll_angle);
        out->phase_is_aligned = (float)direction * (b * cs - a * sn) > 0.0f;
        out->phase_residual = -(float)direction * (a * cs + b * sn) / out->emf;
        s->pll_integral = clip(s->pll_integral + 2.5f * out->phase_residual, 160.0f);
        s->pll_speed = clip(s->pll_integral + 75.0f * out->phase_residual, 180.0f);
    }
    out->estimated_speed = s->pll_speed / MOTOR_POLE_PAIRS;
    /* RL 采样约 0.15ms 加上一阶滤波约 1.5ms 的名义群延迟。 */
    out->estimated_angle = wrap(s->pll_angle + 0.00165f * s->pll_speed);
    s->pll_angle = wrap(s->pll_angle + SL_PERIOD_S * s->pll_speed);
}

static float estimate_load_current(sl_state_t *s, float speed)
{
    if (!s->load_observer_ready) {
        s->load_speed = speed;
        s->load_current = 0.0f;
        s->load_observer_ready = true;
    } else {
        /* 负载以等效 Iq 表示。预测用上一采样的真实 dq 电流，随后用 PLL 校正。 */
        float prediction = SPEED_A * s->load_speed +
                           SPEED_B * (s->measured_q_previous - s->load_current);
        float innovation = speed - prediction;
        s->load_speed = prediction + 0.13f * innovation;
        s->load_current = clip(s->load_current - 0.0039f * innovation, SL_CURRENT_REF_LIMIT_A);
    }
    return s->load_current;
}

static float regulate_speed(sl_state_t *s, const sl_model_t *m, float speed,
                            sl_speed_mode_t mode, bool sensorless)
{
    float error = s->speed_ref - speed;
    float lower = -SL_CURRENT_REF_LIMIT_A, upper = SL_CURRENT_REF_LIMIT_A;
    if (sensorless) {
        lower = fmaxf(lower, s->previous_q_ref - IQ_STEP_A);
        upper = fminf(upper, s->previous_q_ref + IQ_STEP_A);
    }
    float feedforward = mode == SL_SPEED_PI ? 0.0f : estimate_load_current(s, speed);
    if (mode == SL_SPEED_MPC) {
        /* 以目标速度的平衡电流为中心求无约束极小值，再投影到幅值/变化率交集。 */
        float equilibrium = feedforward + (VISCOUS_FRICTION / TORQUE_PER_AMP) * s->speed_ref;
        float optimum = equilibrium + m->mpc_error_gain * error +
                        m->mpc_move_share * (s->previous_q_ref - equilibrium);
        return fminf(fmaxf(optimum, lower), upper);
    }
    float p = 0.012f * error + feedforward;
    float candidate = s->speed_integral + 0.000035f * error;
    float requested = p + candidate;
    if ((requested <= upper || error < 0.0f) && (requested >= lower || error > 0.0f)) {
        s->speed_integral = clip(candidate, SL_CURRENT_REF_LIMIT_A);
    }
    return fminf(fmaxf(p + s->speed_integral, lower), upper);
}

static sl_fault_t fail(sl_state_t *s, sl_output_t *out, sl_fault_t fault)
{
    s->stage = SL_FAILED;
    out->stage = s->stage;
    return fault;
}

sl_fault_t sl_step(sl_state_t *s, const sl_model_t *m, sl_input_t in,
                  sl_command_t command, sl_output_t *out)
{
    int direction = command.direction;
    bool encoder_control = command.encoder_control;
    float target_omega_m = command.target_omega_m;
    float startup_omega_e = command.startup_omega_e;
    *out = (sl_output_t){0};
    if ((direction != 1 && direction != -1) || !isfinite(in.current_u) ||
        !isfinite(in.current_v) || in.ccr_u > SL_PWM_TOP || in.ccr_v > SL_PWM_TOP ||
        in.ccr_w > SL_PWM_TOP || !isfinite(target_omega_m) || target_omega_m <= 0.0f ||
        target_omega_m >= MAX_OMEGA_M ||
        !(startup_omega_e > 0.0f && startup_omega_e < MAX_OMEGA_M*MOTOR_POLE_PAIRS) ||
        (unsigned)command.speed_mode > SL_SPEED_MPC ||
        (encoder_control && (in.encoder_phase >= 16384u || command.speed_mode != SL_SPEED_PI))) {
        return fail(s, out, SL_BAD_SAMPLE);
    }
    if (s->stage == SL_FAILED) { return fail(s, out, SL_LOST_LOCK); }
    observer(s, m, in, direction, out);
    unsigned ms = in.elapsed_us / 1000u;
    if (encoder_control) {
        if (s->have_encoder) {
            int32_t step = ((uint32_t)in.encoder_phase - s->previous_encoder + 8192u) & 16383u;
            float instantaneous = (float)(step - 8192) * ELECTRICAL_PER_COUNT / (SL_PERIOD_S * MOTOR_POLE_PAIRS);
            s->encoder_speed += 0.12f * (instantaneous - s->encoder_speed);
        }
        s->have_encoder = true;
        s->previous_encoder = in.encoder_phase;
        out->encoder_speed = s->encoder_speed;
        if (fabsf(s->encoder_speed) > MAX_OMEGA_M) { return fail(s, out, SL_OVERSPEED); }
        s->speed_ref = direction * target_omega_m * fminf((float)ms / RAMP_MS, 1.0f);
        out->angle = wrap((float)in.encoder_phase * ELECTRICAL_PER_COUNT);
        out->current_q_ref = regulate_speed(s, m, s->encoder_speed, SL_SPEED_PI, false);
        out->speed_ref = s->speed_ref;
        s->stage = SL_RUN;
        out->stage = SL_RUN;
        return SL_OK;
    }

    if (ms < ALIGN_MS) {
        s->stage = SL_ALIGN;
        /* 缓慢移动对齐磁场再停到零，打破静态初始角落在反向平衡点的情况。 */
        float sweep = ms < 120u ? 0.0f : fminf((float)(ms - 120u) / 240.0f, 1.0f);
        out->angle = direction * 1.0471975512f * (sweep - 1.0f);
        out->current_d_ref = 0.035f * fminf((float)ms / 75.0f, 1.0f);
        /* 同步轴上的反电势用于抑制对齐后摆动，不要求 PLL 在零速锁定。 */
        float emf_q = s->filtered_emf.beta * cosf(out->angle) -
                      s->filtered_emf.alpha * sinf(out->angle);
        out->current_q_ref = clip(-0.60f * emf_q, 0.020f);
    } else if (s->stage != SL_RUN) {
        if (s->stage != SL_BLEND) { s->stage = SL_RAMP; }
        float ramp = fminf((float)(ms - ALIGN_MS) / RAMP_MS, 1.0f);
        float commanded = direction * startup_omega_e * ramp;
        float gap = wrap(out->estimated_angle - s->open_angle);
        if (out->phase_is_aligned && fabsf(out->estimated_speed) > MAX_OMEGA_M) {
            return fail(s, out, SL_OVERSPEED);
        }
        bool locked = s->seeded && ramp >= 0.90f &&
                      out->emf >= EMF_ACQUIRE_V && out->phase_is_aligned &&
                      fabsf(out->phase_residual) < 0.22f &&
                      direction * s->pll_speed > 0.65f * startup_omega_e &&
                      fabsf(s->pll_speed - commanded) < 18.0f &&
                      fabsf(gap) < 1.15f;
        if (s->stage == SL_RAMP) {
            s->lock_ticks = locked ? (uint16_t)(s->lock_ticks + 1u) : 0u;
            if (s->lock_ticks >= LOCK_MS) {
                s->stage = SL_BLEND;
                s->stage_tick = 0u;
            } else if (ms >= ACQUIRE_TIMEOUT_MS) {
                return fail(s, out, SL_NO_LOCK);
            }
        }
        out->angle = s->open_angle;
        s->open_angle = wrap(s->open_angle + SL_PERIOD_S * commanded);
        /* 以开环磁场角为临时 d 轴。转子随旋转磁场滞后，实际 q 电流产生启动转矩。 */
        out->current_d_ref = 0.035f;
        out->speed_ref = commanded / MOTOR_POLE_PAIRS;
        if (s->stage == SL_BLEND) {
            if (out->emf < EMF_RELEASE_V || !out->phase_is_aligned ||
                fabsf(out->phase_residual) > 0.40f ||
                direction * s->pll_speed < 0.55f * startup_omega_e ||
                fabsf(gap) > 1.45f) {
                return fail(s, out, SL_LOST_LOCK);
            }
            float mix = (float)++s->stage_tick / BLEND_MS;
            float offset = mix * gap;
            float sine = sinf(offset);
            float cosine = cosf(offset);
            float d = out->current_d_ref;
            float q = out->current_q_ref;
            out->angle = wrap(out->angle + offset);
            /* 同步旋转参考坐标，再将磁链轴电流渐退到零。 */
            out->current_d_ref = (d * cosine + q * sine) * (1.0f - mix);
            out->current_q_ref = q * cosine - d * sine;
            if (s->stage_tick == BLEND_MS) {
                s->stage = SL_RUN;
                s->speed_ref = out->estimated_speed;
                s->speed_integral = out->current_q_ref;
                s->previous_q_ref = out->current_q_ref;
            }
        }
    } else {
        if (fabsf(out->estimated_speed) > MAX_OMEGA_M) { return fail(s, out, SL_OVERSPEED); }
        bool healthy = out->emf >= EMF_RELEASE_V && out->phase_is_aligned &&
                       direction * s->pll_speed > 0.45f * startup_omega_e &&
                       fabsf(out->phase_residual) < 0.45f;
        s->loss_ticks = healthy ? 0u : (uint16_t)(s->loss_ticks + 1u);
        if (s->loss_ticks >= LOSS_MS) { return fail(s, out, SL_LOST_LOCK); }
        out->angle = out->estimated_angle;
        /* 宽限期继续观测。恢复可信之前保持速度给定和积分，转矩电流给定为零。 */
        if (healthy) {
            s->speed_ref += clip(direction * target_omega_m - s->speed_ref, 0.012f);
            out->current_q_ref = regulate_speed(s, m, out->estimated_speed, command.speed_mode, true);
        } else {
            s->load_observer_ready = false;
        }
        s->previous_q_ref = out->current_q_ref;
        out->speed_ref = s->speed_ref;
    }
    out->stage = s->stage;
    return SL_OK;
}
