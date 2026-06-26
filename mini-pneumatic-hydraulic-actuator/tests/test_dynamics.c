#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include "actuator_dynamics.h"
#include "pneumatic_actuator.h"
#include "hydraulic_actuator.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(){
    puts("=== Dynamics Tests ===");
    int p=0,tot=0;

    { /* Pneumatic simulation */
        pneumatic_dynamics_params_t dp;
        memset(&dp,0,sizeof(dp));
        dp.mass_piston=2.0;dp.area_cap=0.00196;dp.area_annular=0.0015;
        dp.stroke=0.2;dp.dead_vol_cap=1e-5;dp.dead_vol_rod=1e-5;
        dp.friction_coulomb=5.0;dp.friction_viscous=50.0;
        dp.friction_stribeck=0.01;dp.gas_constant_R=287.0;
        dp.gamma=1.4;dp.temperature=293.0;
        double y0[4]={0.0,0.0,600000.0,100000.0};
        int n=100; double t_out[100],pos[100],vel[100];
        int rc=pneumatic_simulate_step(&dp,y0,0.001,0.0,0.0,1e-3,n,t_out,pos,vel);
        assert(rc==0);p++;tot++;
        printf("  Pneumatic sim: final pos=%.3f m vel=%.3f m/s (PASS)",pos[n-1],vel[n-1]);
        puts("");
    }

    { /* Step response */
        double t[50],y[50];
        for(int i=0;i<50;i++){t[i]=i*0.01;y[i]=1.0-exp(-t[i]/0.1);}
        step_response_metrics_t m;
        int rc=analyze_step_response(t,y,50,1.0,&m);
        assert(rc==0);p++;tot++;
        printf("  Step response: rise=%.3fs settle=%.3fs overshoot=%.0f%% (PASS)",
               m.rise_time,m.settling_time,m.overshoot_percent);
        puts("");
    }

    { /* ODE config */
        ode_config_t cfg;
        ode_config_init_default(&cfg);
        assert(cfg.dt_fixed>0);p++;tot++;
        printf("  ODE config: dt=%.4f (PASS)",cfg.dt_fixed); puts("");
    }

    printf("=== %d/%d tests passed ===",p,tot); puts("");
    return (p==tot)?0:1;
}
