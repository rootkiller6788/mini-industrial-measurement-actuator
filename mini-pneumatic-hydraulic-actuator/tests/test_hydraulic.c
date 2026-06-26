#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include "hydraulic_actuator.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(void) {
    puts("=== Hydraulic Actuator Tests ===");
    int pass=0, total=0;

    { /* Force test */
        hydraulic_actuator_t act;
        hydraulic_actuator_init_iso6020(&act, 0.050, 0.300, 1.6, 20e6);
        double F = hydraulic_force_extend(&act, 20e6, 0.0);
        assert(F > 0); pass++; total++;
        printf("  Force extend: %.0f N (PASS)", F); puts("");
    }
    { /* Motor torque */
        double T = hydraulic_motor_torque(50e-6, 20e6, 0.9);
        assert(T > 0); pass++; total++;
        printf("  Motor torque: %.1f Nm (PASS)", T); puts("");
    }
    { /* Motor speed */
        double n = hydraulic_motor_speed(100e-6, 50e-6, 0.95);
        assert(n > 0); pass++; total++;
        printf("  Motor speed: %.1f rev/s (PASS)", n); puts("");
    }
    { /* Orifice flow */
        double Q = hydraulic_orifice_flow(0.7, 1e-4, 5e6, 870.0, 1);
        assert(Q > 0); pass++; total++;
        printf("  Orifice flow: %.6f m3/s (PASS)", Q); puts("");
    }
    { /* Bulk modulus */
        double beta = hydraulic_effective_bulk_modulus(1.5e9, 0.01, 10e6, 101325.0);
        assert(beta > 0 && beta < 1.5e9); pass++; total++;
        printf("  Bulk modulus (1%% air): %.2e Pa (PASS)", beta); puts("");
    }
    { /* State derivatives */
        hydraulic_state_t st = {0.05, 0.0, 20e6, 1e6};
        hydraulic_dynamics_params_t p;
        memset(&p,0,sizeof(p));
        p.mass_load=100.0; p.area_cap=0.00196; p.area_rod=0.00123;
        p.stroke=0.3; p.bulk_modulus=1.2e9;
        p.dead_vol_cap=1e-5; p.dead_vol_rod=1e-5;
        p.friction_coulomb=50.0; p.friction_viscous=200.0;
        double ds[4];
        hydraulic_state_derivatives(&st,&p, 0.001, 0.0, 0.0, ds);
        assert(ds[1] > 0); pass++; total++;
        printf("  State derivatives OK, accel=%.3f m/s2 (PASS)", ds[1]); puts("");
    }
    { /* ISO 6020 validation */
        hydraulic_geometry_t g;
        memset(&g,0,sizeof(g));
        g.bore_diameter=0.050; g.rod_diameter=0.025;
        g.stroke_length=0.3; g.piston_area_cap=0.00196;
        g.piston_area_rod=0.00147; g.area_ratio=1.33;
        int rc = hydraulic_validate_iso6020(&g);
        assert(rc == 0); pass++; total++;
        puts("  ISO 6020 validation (PASS)");
    }
    { /* Natural frequency */
        hydraulic_dynamics_params_t p;
        memset(&p,0,sizeof(p));
        p.mass_load=100.0; p.area_cap=0.00196; p.area_rod=0.00123;
        p.stroke=0.3; p.bulk_modulus=1.2e9;
        p.dead_vol_cap=1e-5; p.dead_vol_rod=1e-5;
        double wn = hydraulic_natural_frequency(&p);
        assert(wn > 0); pass++; total++;
        printf("  Natural frequency: %.1f Hz (PASS)", wn/(2.0*M_PI)); puts("");
    }
    { /* Stiffness */
        hydraulic_dynamics_params_t p;
        memset(&p,0,sizeof(p));
        p.area_cap=0.00196; p.area_rod=0.00123;
        p.stroke=0.3; p.bulk_modulus=1.2e9;
        p.dead_vol_cap=1e-5; p.dead_vol_rod=1e-5;
        double k = hydraulic_stiffness(&p);
        assert(k > 0); pass++; total++;
        printf("  Stiffness: %.2e N/m (PASS)", k); puts("");
    }
    { /* Buckling */
        double F = hydraulic_buckling_iso_ts13725(0.025, 0.5, 300e6, 3.0);
        assert(F > 0); pass++; total++;
        printf("  Buckling ISO/TS 13725: %.0f N (PASS)", F); puts("");
    }
    printf("=== %d/%d tests passed ===", pass, total); puts("");
    return (pass==total)?0:1;
}
