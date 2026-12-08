#ifndef REF_SHADOW_H
#define REF_SHADOW_H
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    double rtop, rbottom, phase_path, cref, bus_v;
} ref_shadow_parameters_t;
typedef struct {
    float end_gain, end_bias, aperture_gain, aperture_bias;
} ref_shadow_kernel_t;

/* 恒定极电压区段的精确一阶解，同时对电压在该段积分。 */
static inline double ref_segment(double value,double drive,double dt,double tau,double *integral)
{
    double decay=exp(-dt/tau);
    *integral+=drive*dt+(value-drive)*tau*(1.0-decay);
    return drive+(value-drive)*decay;
}

/* 一个极的上管仅在一个周期的两端导通。 */
static inline double ref_partial(double x,double duty,double drive,double begin,double end,double tau,double *area)
{
    double edges[3]={25.0*duty,50.0-25.0*duty,50.0};
    for(unsigned i=0;i<3;i++){
        double limit=fmin(end,edges[i]);
        if(limit>begin){ x=ref_segment(x,i==1 ? 0.0 : drive,limit-begin,tau,area);begin=limit; }
    }
    return x;
}

static inline double ref_from_zero(double duty,double drive,double time,double tau)
{
    double area=0,cycle=ref_partial(0,duty,drive,0,50,tau,&area);
    unsigned periods=(unsigned)(time/50.0);
    double gain=exp(-50.0/tau);
    double x=cycle*(1.0-exp(-50.0*periods/tau))/(1.0-gain);
    return ref_partial(x,duty,drive,0,time-50.0*periods,tau,&area);
}


/* U、V 的耦合通路相同，各用同一张表；W 无对应通路。ADC 在 250 us 采样。 */
static inline bool ref_shadow_prepare(ref_shadow_kernel_t *k,ref_shadow_parameters_t p,
    uint16_t duty_ticks)
{
    if (!k || duty_ticks>1800u || !(p.rtop>0 && p.rbottom>0 && p.phase_path>0
        && p.cref>0 && p.bus_v>0)) { return false; }
    double g=1/p.rtop+1/p.rbottom+1/p.phase_path+1/p.phase_path;
    double tau=p.cref*1e6/g;
    if(!(tau>=0.001 && tau<=1e6 && isfinite(g) && isfinite(p.bus_v)))return false;
    double duty=duty_ticks/1800.0;
    double drive=p.bus_v/(g*p.phase_path);
    double area=0.0;
    double aperture=ref_from_zero(duty,drive,250.0,tau);
    (void)ref_partial(aperture,duty,drive,0.0,0.625,tau,&area);
    k->end_bias=(float)ref_from_zero(duty,drive,1000.0,tau);
    k->end_gain=(float)exp(-1000.0/tau);
    k->aperture_gain=(float)(exp(-250.0/tau)*tau*(1-exp(-0.625/tau))/0.625);
    k->aperture_bias=(float)(area/0.625);
    return isfinite(k->end_bias)&&isfinite(k->aperture_bias);
}

#endif
