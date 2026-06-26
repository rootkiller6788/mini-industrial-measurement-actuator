#include <stdio.h>
#include <string.h>
#include <math.h>
#include "hydraulic_actuator.h"
#include "actuator_sizing.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(){
    puts("Example: Hydraulic Press Cylinder Sizing");
    puts("========================================");
    double F_required=50000.0, p_system=25e6;
    printf("Requirement: %.0f kN press force at %.0f bar system pressure",
           F_required/1000.0, p_system/1e5); puts("");

    double bore=hydraulic_calc_min_bore(F_required,p_system,0.95,0,0.0);
    printf("Minimum bore: %.1f mm", bore*1000); puts("");

    hydraulic_actuator_t act;
    hydraulic_actuator_init_iso6020(&act,0.063,0.500,1.6,p_system);
    hydraulic_actuator_print_spec(&act);

    double Fb=hydraulic_buckling_euler(act.geometry.rod_diameter,0.5,207e9,2.0);
    printf("Buckling load capacity: %.0f kN", Fb/1000.0); puts("");
    printf("Safety factor: %.1f", Fb/F_required); puts("");

    hydraulic_dynamics_params_t dp;
    memset(&dp,0,sizeof(dp));
    dp.mass_load=500.0;
    dp.area_cap=act.geometry.piston_area_cap;
    dp.area_rod=act.geometry.piston_area_rod;
    dp.stroke=0.5;dp.bulk_modulus=1.2e9;
    dp.dead_vol_cap=act.geometry.piston_area_cap*0.01;
    dp.dead_vol_rod=act.geometry.piston_area_rod*0.01;
    double wn=hydraulic_natural_frequency(&dp);
    double k=hydraulic_stiffness(&dp);
    printf("Hydraulic natural frequency: %.1f Hz", wn/(2.0*M_PI)); puts("");
    printf("Hydraulic stiffness: %.2e N/m", k); puts("");

    actuator_load_spec_t load;
    actuator_load_spec_init_default(&load);
    load.static_force=F_required; load.mass_moving=500.0; load.stroke_required=0.5;
    double ps,hs,es;
    actuator_compare_domains(&load,&ps,&hs,&es);
    printf("Domain suitability: Pneumatic=%.0f Hydraulic=%.0f ElectroMech=%.0f",
           ps,hs,es); puts("");
    return 0;
}
