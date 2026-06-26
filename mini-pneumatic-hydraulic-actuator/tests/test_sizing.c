#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <assert.h>
#include "actuator_sizing.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int main(){
    puts("=== Actuator Sizing Tests ===");
    int p=0,t=0;
    actuator_load_spec_t load;
    actuator_load_spec_init_default(&load);
    load.static_force=500.0;load.mass_moving=20.0;load.stroke_required=0.3;

    { double F=actuator_compute_total_load(&load,0.15,0.5,5.0);
      assert(F>0);p++;t++;printf("  Load force: %.1f N (PASS)",F);puts(""); }

    { double cv=actuator_cv_calculate(0.001,50000.0,1.0,0,100000.0,300.0,1.4);
      assert(cv>0);p++;t++;printf("  Cv (liquid): %.2f (PASS)",cv);puts(""); }

    { double kv=actuator_kv_calculate(0.001,50000.0,1.0);
      assert(kv>0);p++;t++;printf("  Kv: %.2f m3/h (PASS)",kv);puts(""); }

    { double d=actuator_cv_to_orifice_diameter(10.0,0.7);
      assert(d>0);p++;t++;printf("  Orifice dia: %.3f mm (PASS)",d*1000);puts(""); }

    { actuator_sizing_result_t r;
      int rc=actuator_size_pneumatic(&load,600000.0,1.5,0.85,&r);
      assert(rc==0);p++;t++;
      printf("  Pneumatic sizing: bore=%.0f mm (PASS)",r.bore_diameter*1000);puts(""); }

    { actuator_sizing_result_t r;
      int rc=actuator_size_hydraulic(&load,20e6,2.0,0.95,&r);
      assert(rc==0);p++;t++;
      printf("  Hydraulic sizing: bore=%.0f mm (PASS)",r.bore_diameter*1000);puts(""); }

    { double s=actuator_buckling_safety(0.020,0.5,207e9,250e6,2.0,3.0);
      assert(s>0);p++;t++;printf("  Buckling safety: %.0f N (PASS)",s);puts(""); }

    { double ps=0,hs=0,es=0;
      actuator_compare_domains(&load,&ps,&hs,&es);
      assert(ps>0&&hs>0&&es>0);p++;t++;
      printf("  Domain compare: P=%.0f H=%.0f E=%.0f (PASS)",ps,hs,es);puts(""); }

    printf("=== %d/%d tests passed ===",p,t);puts("");
    return (p==t)?0:1;
}
