#include <stdio.h>
#include <string.h>
#include <math.h>
#include "valve_actuator.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(){
    puts("Example: Control Valve Actuator Sizing");
    puts("======================================");
    control_valve_spec_t valve;
    memset(&valve,0,sizeof(valve));
    valve.body_type=VALVE_BODY_GLOBE_SINGLE_PORT;
    valve.inherent_char=VALVE_CHAR_EQUAL_PERCENTAGE;
    valve.positioner=POSITIONER_SMARTPNEUMATIC;
    valve.seat_diameter=0.050; valve.stroke=0.020;
    valve.Cv_rated=44.0; valve.rangeability=50.0;
    valve.pressure_drop_design=100000.0;
    valve.pressure_drop_shutoff=500000.0;
    valve.stem_packing_friction=50.0;
    printf("Valve: Globe, Equal%%, Cv=%.0f, DN50", valve.Cv_rated); puts("");

    double F_stem=valve_stem_force_required(&valve,500000.0,2.0,5.0);
    printf("Required stem force at shutoff: %.0f N", F_stem); puts("");

    double blo,bhi;
    valve_bench_set_calculate(100.0,50.0,200.0,0.05,&blo,&bhi);
    printf("Bench set: %.2f - %.2f bar", blo/1e5, bhi/1e5); puts("");

    double t_stroke=valve_stroking_time_estimate(0.002,2e-9,blo,bhi,287.0,293.0);
    printf("Estimated stroking time: %.2f s", t_stroke); puts("");

    puts("Installed flow characteristic (N=0.7):");
    for(int i=0;i<=10;i++){
        double x=i/10.0;
        double cv_rel=valve_installed_characteristic(x,VALVE_CHAR_EQUAL_PERCENTAGE,50.0,0.7);
        printf("  x=%.1f: Cv/Cv_max=%.3f", x, cv_rel); puts("");
    }

    double Cv_req=valve_cv_required_incompressible(0.005,100000.0,1.0,1.0);
    printf("Cv required for 5 L/s at 1 bar: %.1f", Cv_req); puts("");
    return 0;
}
