#include "current_control.h"
#include <math.h>

static bool cc_in_range(float value,float low,float high) { return value>=low && value<=high; }
static float cc_clip(float value,float limit) { return value>limit ? limit : (value< -limit ? -limit : value); }
/* sin(i*pi/512), i=0..256；常量在Flash。14bit相位每16count线性插值。
 * 单段线性插值理论绝对误差<=h²/8≈4.71e-6，另有float舍入；不改PI/SVPWM方程。 */
static const float cc_quarter[257]={
    0.0f,0.006135884649f,0.01227153829f,0.01840672991f,0.02454122852f,0.03067480318f,0.03680722294f,0.04293825693f,
    0.04906767433f,0.05519524435f,0.0613207363f,0.06744391956f,0.0735645636f,0.07968243797f,0.08579731234f,0.0919089565f,
    0.09801714033f,0.1041216339f,0.1102222073f,0.1163186309f,0.1224106752f,0.1284981108f,0.1345807085f,0.1406582393f,
    0.1467304745f,0.1527971853f,0.1588581433f,0.1649131205f,0.1709618888f,0.1770042204f,0.183039888f,0.1890686641f,
    0.195090322f,0.2011046348f,0.2071113762f,0.2131103199f,0.2191012402f,0.2250839114f,0.2310581083f,0.237023606f,
    0.2429801799f,0.2489276057f,0.2548656596f,0.2607941179f,0.2667127575f,0.2726213554f,0.2785196894f,0.2844075372f,
    0.2902846773f,0.2961508882f,0.3020059493f,0.30784964f,0.3136817404f,0.3195020308f,0.3253102922f,0.3311063058f,
    0.3368898534f,0.3426607173f,0.3484186802f,0.3541635254f,0.3598950365f,0.3656129978f,0.371317194f,0.3770074102f,
    0.3826834324f,0.3883450467f,0.3939920401f,0.3996241998f,0.405241314f,0.4108431711f,0.4164295601f,0.4220002708f,
    0.4275550934f,0.4330938189f,0.4386162385f,0.4441221446f,0.4496113297f,0.4550835871f,0.460538711f,0.4659764958f,
    0.4713967368f,0.4767992301f,0.4821837721f,0.4875501601f,0.4928981922f,0.498227667f,0.5035383837f,0.5088301425f,
    0.5141027442f,0.5193559902f,0.5245896827f,0.5298036247f,0.5349976199f,0.5401714727f,0.5453249884f,0.5504579729f,
    0.555570233f,0.5606615762f,0.5657318108f,0.5707807459f,0.5758081914f,0.5808139581f,0.5857978575f,0.5907597019f,
    0.5956993045f,0.6006164794f,0.6055110414f,0.6103828063f,0.6152315906f,0.6200572118f,0.6248594881f,0.6296382389f,
    0.6343932842f,0.6391244449f,0.6438315429f,0.648514401f,0.653172843f,0.6578066933f,0.6624157776f,0.6669999223f,
    0.6715589548f,0.6760927036f,0.6806009978f,0.6850836678f,0.6895405447f,0.6939714609f,0.6983762494f,0.7027547445f,
    0.7071067812f,0.7114321957f,0.7157308253f,0.720002508f,0.724247083f,0.7284643904f,0.7326542717f,0.7368165689f,
    0.7409511254f,0.7450577854f,0.7491363945f,0.753186799f,0.7572088465f,0.7612023855f,0.7651672656f,0.7691033376f,
    0.7730104534f,0.7768884657f,0.7807372286f,0.7845565972f,0.7883464276f,0.7921065773f,0.7958369046f,0.7995372691f,
    0.8032075315f,0.8068475535f,0.8104571983f,0.8140363297f,0.8175848132f,0.821102515f,0.8245893028f,0.8280450453f,
    0.8314696123f,0.834862875f,0.8382247056f,0.8415549774f,0.8448535652f,0.8481203448f,0.8513551931f,0.8545579884f,
    0.85772861f,0.8608669386f,0.8639728561f,0.8670462455f,0.8700869911f,0.8730949784f,0.8760700942f,0.8790122264f,
    0.8819212643f,0.8847970984f,0.8876396204f,0.8904487232f,0.8932243012f,0.8959662498f,0.8986744657f,0.901348847f,
    0.9039892931f,0.9065957045f,0.9091679831f,0.911706032f,0.9142097557f,0.9166790599f,0.9191138517f,0.9215140393f,
    0.9238795325f,0.9262102421f,0.9285060805f,0.9307669611f,0.9329927988f,0.9351835099f,0.9373390119f,0.9394592236f,
    0.9415440652f,0.9435934582f,0.9456073254f,0.947585591f,0.9495281806f,0.951435021f,0.9533060404f,0.9551411683f,
    0.9569403357f,0.9587034749f,0.9604305194f,0.9621214043f,0.9637760658f,0.9653944417f,0.966976471f,0.9685220943f,
    0.9700312532f,0.971503891f,0.9729399522f,0.9743393828f,0.97570213f,0.9770281427f,0.9783173707f,0.9795697657f,
    0.9807852804f,0.9819638691f,0.9831054874f,0.9842100924f,0.9852776424f,0.9863080972f,0.9873014182f,0.9882575677f,
    0.98917651f,0.9900582103f,0.9909026354f,0.9917097537f,0.9924795346f,0.9932119492f,0.99390697f,0.9945645707f,
    0.9951847267f,0.9957674145f,0.9963126122f,0.9968202993f,0.9972904567f,0.9977230666f,0.9981181129f,0.9984755806f,
    0.9987954562f,0.9990777278f,0.9993223846f,0.9995294175f,0.9996988187f,0.9998305818f,0.9999247018f,0.9999811753f,
    1.0f,
};
static float cc_sine(unsigned phase)
{
    unsigned quadrant=phase>>12,pos=phase&4095u;
    if(quadrant&1u)pos=4096u-pos;
    unsigned index=pos>>4,remain=pos&15u;
    float v=cc_quarter[index];
    if(remain)v+=(cc_quarter[index+1u]-v)*((float)remain*0.0625f);
    return quadrant>=2u ? -v : v;
}
bool current_control_step(current_control_state_t *state, current_control_config_t config,
                          current_control_input_t input, current_control_output_t *output)
{
    if (!output) { return false; }
    *output=(current_control_output_t){0};
    if (!state || input.phase>=16384u
        || !cc_in_range(config.kp_V_per_A,0.0f,2.0f)
        || !cc_in_range(config.ki_V_per_A_s,0.0f,500.0f)
        || !cc_in_range(config.tracking_gain_per_s,0.0f,1000.0f)
        || !cc_in_range(config.reference_limit_A,0.001f,0.05f)
        || !cc_in_range(config.modulation_limit,0.001f,0.1f)
        || !cc_in_range(config.minimum_dt_s,0.0001f,0.002f)
        || !cc_in_range(config.maximum_dt_s,config.minimum_dt_s,0.002f)
        || !cc_in_range(input.dt_s,config.minimum_dt_s,config.maximum_dt_s)
        || !cc_in_range(input.bus_voltage_V,9.0f,15.0f)
        || !cc_in_range(input.current_u_A,-0.2f,0.2f)
        || !cc_in_range(input.current_v_A,-0.2f,0.2f)
        || !cc_in_range(input.reference_d_A,-1.0f,1.0f)
        || !cc_in_range(input.reference_q_A,-1.0f,1.0f)
        || !cc_in_range(state->integral_d_V,-2.0f,2.0f)
        || !cc_in_range(state->integral_q_V,-2.0f,2.0f)) {
        return false;
    }

    float sine=cc_sine(input.phase);
    float cosine=cc_sine((input.phase+4096u)&16383u);
    current_control_output_t y={0};
    float beta=(input.current_u_A+2.0f*input.current_v_A)*0.5773502692f;
    y.current_d_A=input.current_u_A*cosine+beta*sine;
    y.current_q_A=-input.current_u_A*sine+beta*cosine;
    float reference_d=cc_clip(input.reference_d_A,config.reference_limit_A);
    float reference_q=cc_clip(input.reference_q_A,config.reference_limit_A);
    float ed=reference_d-y.current_d_A,eq=reference_q-y.current_q_A;
    float vd=config.kp_V_per_A*ed+state->integral_d_V,vq=config.kp_V_per_A*eq+state->integral_q_V;
    float requested_d=vd,requested_q=vq;
    float limit=config.modulation_limit*input.bus_voltage_V*0.5773502692f;
    float squared=vd*vd+vq*vq;
    y.is_voltage_limited=squared>limit*limit;
    if (y.is_voltage_limited) { float scale=limit/sqrtf(squared);vd*=scale;vq*=scale; }
    y.limited_voltage_d_V=vd;y.limited_voltage_q_V=vq;
    float alpha_v=vd*cosine-vq*sine,beta_v=vd*sine+vq*cosine;
    float u=alpha_v,v=-0.5f*alpha_v+0.8660254038f*beta_v,w=-0.5f*alpha_v-0.8660254038f*beta_v;
    float high=u>v ? u : v;high=high>w ? high : w;
    float low=u<v ? u : v;low=low<w ? low : w;
    float common=0.5f*(high+low),inverse_bus=1.0f/input.bus_voltage_V;
    y.duty_u=0.5f+(u-common)*inverse_bus;
    y.duty_v=0.5f+(v-common)*inverse_bus;
    y.duty_w=0.5f+(w-common)*inverse_bus;
    current_control_state_t next={state->integral_d_V+config.ki_V_per_A_s*input.dt_s*ed
        +config.tracking_gain_per_s*input.dt_s*(vd-requested_d),
        state->integral_q_V+config.ki_V_per_A_s*input.dt_s*eq
        +config.tracking_gain_per_s*input.dt_s*(vq-requested_q)};
    if (!cc_in_range(next.integral_d_V,-2.0f,2.0f) || !cc_in_range(next.integral_q_V,-2.0f,2.0f)
        || !cc_in_range(y.duty_u,0.0f,1.0f) || !cc_in_range(y.duty_v,0.0f,1.0f)
        || !cc_in_range(y.duty_w,0.0f,1.0f)) { return false; }
    *state=next;
    *output=y;
    return true;
}
