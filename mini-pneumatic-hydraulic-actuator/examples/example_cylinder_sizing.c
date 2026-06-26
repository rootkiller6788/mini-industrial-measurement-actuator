#include <stdio.h>
#include <string.h>
#include <math.h>
#include "actuator_sizing.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(){
    puts("Example: Pneumatic Cylinder Sizing for Vertical Load");
    puts("=====================================================");
    actuator_load_spec_t load;
    actuator_load_spec_init_default(&load);
    load.static_force=200.0;
    load.mass_moving=30.0;
    load.incline_angle=1.5708;
    load.stroke_required=0.300;
    load.speed_required=0.5;
    load.acceleration_required=3.0;
    load.cycles_per_day=500;
    puts("Requirement: lift 30 kg vertically 300 mm at 0.5 m/s");
    printf("Cycles/day: %d", load.cycles_per_day); puts("");

    double F_peak=actuator_compute_total_load(&load,0.0,0.5,3.0);
    printf("Peak force: %.0f N", F_peak); puts("");

    actuator_sizing_result_t r;
    if(actuator_size_pneumatic(&load,600000.0,1.5,0.85,&r)==0){
        actuator_sizing_print_result(&r);
    }
    double cost=actuator_estimate_air_cost(
        M_PI*r.bore_diameter*r.bore_diameter/4.0,
        M_PI*r.bore_diameter*r.bore_diameter*0.7/4.0,
        r.stroke,600000.0,500,250,0.12,0.12);
    printf("Estimated annual air cost: $%.0f", cost); puts("");
    return 0;
}
