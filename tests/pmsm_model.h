#ifndef TEST_PMSM_MODEL_H
#define TEST_PMSM_MODEL_H

#include <math.h>
#include <stdbool.h>

typedef struct {
    double theta, omega, ia, ib;
    double resistance, inductance, inertia, torque_load;
    bool mechanically_locked;
} plant_t;

static void plant_step(plant_t *p, const unsigned ticks[3], double seconds)
{
    const double resistance = p->resistance;
    const double flux = .00257;
    const double poles = 7;
    const double v[3] = {12.0 * ticks[0]/1800, 12.0*ticks[1]/1800, 12.0*ticks[2]/1800};
    const double va = v[0] - (v[0] + v[1] + v[2])/3;
    const double vb = (v[1] - v[2])/sqrt(3.0);
    const double dt = seconds/50;
    for (unsigned n = 0; n < 50; ++n) {
        double s = sin(p->theta), c = cos(p->theta);
        double torque = 1.5*poles*flux*(-s*p->ia + c*p->ib);
        if (!p->mechanically_locked) {
            p->omega += (torque - 0.000008*p->omega - p->torque_load)*dt/p->inertia;
            p->theta += poles*p->omega*dt;
        }
        double emf = flux*poles*p->omega;
        p->ia += dt*(va - resistance*p->ia + emf*s)/p->inductance;
        p->ib += dt*(vb - resistance*p->ib - emf*c)/p->inductance;
    }
}

#endif
