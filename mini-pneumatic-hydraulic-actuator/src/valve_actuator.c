/** @file valve_actuator.c @brief Valve-actuator interface and positioner implementation */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "valve_actuator.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

double valve_stem_force_required(const control_valve_spec_t *v, double dp, double accel, double mm)
{
    if(!v) return 0.0;
    double A_seat = M_PI * v->seat_diameter * v->seat_diameter / 4.0;
    double F_unbalance = dp * A_seat;
    double F_packing = v->stem_packing_friction;
    double F_accel = mm * fabs(accel);
    double F_seat = 0.0;
    if(v->seat_leakage_class >= 4.0) F_seat = 0.1 * v->pressure_drop_shutoff * A_seat;
    return F_unbalance + F_packing + F_accel + F_seat;
}

void valve_bench_set_calculate(double Fs, double Fp, double Fi, double A, double *bl, double *bh)
{
    if(!bl||!bh||A<=0) return;
    *bl = (Fi + Fp) / A;
    *bh = (Fi + Fs + Fp) / A;
    if(*bl < 0) *bl = 0;
}

double positioner_pid_step(positioner_pid_t *pid, double measured)
{
    if(!pid) return 0.0;
    double e = pid->setpoint - measured;
    double P = pid->Kp * e;
    double I = 0.0, D = 0.0, u;
    pid->error_integral += e * pid->dt;
    if(pid->Ti > 1e-9) I = pid->Kp / pid->Ti * pid->error_integral;
    if(pid->Td > 1e-9 && pid->dt > 1e-9) D = pid->Kp * pid->Td * (e - pid->error_prev) / pid->dt;
    u = P + I + D;
    if(u > pid->output_max) { u = pid->output_max;
        pid->error_integral -= e * pid->dt; }
    else if(u < pid->output_min) { u = pid->output_min;
        pid->error_integral -= e * pid->dt; }
    pid->error_prev = e;
    return u;
}

namur_status_t valve_namur_evaluate(const valve_diagnostics_t *d)
{
    if(!d) return NAMUR_STATUS_FAILURE;
    if(d->position_deviation > 0.05) return NAMUR_STATUS_OUT_OF_SPEC;
    if(d->supply_pressure < 1e5) return NAMUR_STATUS_FAILURE;
    if(d->hours_since_last_maint > 8000) return NAMUR_STATUS_MAINT_REQUIRED;
    if(d->friction_estimate > d->spring_rate_estimate * 0.1) return NAMUR_STATUS_MAINT_REQUIRED;
    return NAMUR_STATUS_OK;
}

double valve_installed_characteristic(double x, valve_characteristic_t ic, double R, double N)
{
    double Cv_inherent;
    if(x<0)x=0;if(x>1)x=1;
    if(N<=0||N>1)N=1.0;if(R<1)R=50.0;
    switch(ic){
    case VALVE_CHAR_LINEAR: Cv_inherent=x;break;
    case VALVE_CHAR_EQUAL_PERCENTAGE: Cv_inherent=pow(R,x-1.0);break;
    case VALVE_CHAR_QUICK_OPENING: Cv_inherent=sqrt(x);break;
    default: Cv_inherent=x;break;
    }
    double denom = sqrt(1.0 + N*(1.0/(Cv_inherent*Cv_inherent)-1.0));
    if(denom<1e-9)denom=1e-9;
    return 1.0/denom;
}

double valve_stroking_time_estimate(double V, double C, double pi, double pf, double R, double T)
{
    if(V<=0||C<=0||R<=0||T<=0||pi>=pf) return 0.0;
    return V/(C*R*T)*log((pf)/(pi+1e-10));
}

double valve_cv_required_incompressible(double Q, double dp, double rho_rel, double Fp)
{
    if(Q<=0||dp<=0||rho_rel<=0||Fp<=0) return 0.0;
    double N1=8.65e-2;
    return Q*sqrt(rho_rel/dp)/(N1*Fp);
}

double valve_cv_required_compressible(double w, double p1, double dp,
    double T1, double M, double gamma, double Z, double Fp)
{
    double x=dp/p1; if(x>1)x=1;
    double Fk=gamma/1.4,xT=0.7;
    double Y=1.0-x/(3.0*Fk*xT); if(Y<0.667)Y=0.667;
    if(x>Fk*xT){x=Fk*xT;Y=0.667;}
    double N6=27.3;
    return w/(N6*Fp*Y*sqrt(x*p1*M/(T1*Z)));
}

int valve_partial_stroke_execute(partial_stroke_test_t *pst,
    const double *t, const double *pos, const double *pr, int n)
{
    if(!pst||!t||!pos||!pr||n<5) return -1;
    double max_dev=0.0, breakaway=0.0;
    int i;
    for(i=0;i<n;i++){
        double dev=fabs(pst->start_position-pos[i]);
        if(dev>max_dev)max_dev=dev;
        if(i>0&&fabs(pr[i]-pr[0])>breakaway)breakaway=fabs(pr[i]-pr[0]);
    }
    pst->actual_breakaway=breakaway;
    pst->actual_duration=(n>1)?(t[n-1]-t[0]):0;
    pst->test_passed=(max_dev<=pst->max_deviation && breakaway<=pst->max_breakaway)?1:0;
    return pst->test_passed;
}

void valve_spec_print(const control_valve_spec_t *v){
    if(!v){ puts("VALVE: (null)"); return; }
    printf("Cv=%.1f Stroke=%.0fmm Seat=%.0fmm DeltaP=%.1fbar Char=%d",
           v->Cv_rated,v->stroke*1000,v->seat_diameter*1000,
           v->pressure_drop_design/1e5,v->inherent_char);
    puts("");
}

void valve_diagnostics_print(const valve_diagnostics_t *d){
    if(!d){ puts("DIAG: (null)"); return; }
    printf("Status=%d Dev=%.3f Pos=%.3f Cycles=%d Travel=%.1fkm",
           d->status,d->position_deviation,d->stem_position,
           d->cycle_count,d->total_travel);
    puts("");
}

