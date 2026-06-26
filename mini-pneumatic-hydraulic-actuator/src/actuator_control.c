/** @file actuator_control.c @brief Actuator control algorithms: PID, sliding mode, adaptive friction, trajectory */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "actuator_control.h"
#include "pneumatic_actuator.h"
#include "hydraulic_actuator.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void pid_velocity_init(pid_velocity_t *p, double Kp, double Ti, double Td, double Ts, double umin, double umax){
    if(!p)return;memset(p,0,sizeof(*p));
    p->Kp=Kp;p->Ts=Ts;p->u_min=umin;p->u_max=umax;
    if(Ti>1e-9)p->Ki=Kp/Ti;
    p->Kd=Kp*Td;
    if(Ti>1e-9)p->K_aw=1.0/Ti; else p->K_aw=0.1*Kp;
    p->is_initialized=0;
}

double pid_velocity_step(pid_velocity_t *p, double measured){
    if(!p)return 0.0;
    double e=p->setpoint-measured;
    double du=0.0;
    if(!p->is_initialized){
        p->error_prev=e;p->error_prev2=e;p->is_initialized=1;
        double u=p->Kp*e;
        if(u>p->u_max)u=p->u_max;if(u<p->u_min)u=p->u_min;
        p->output_prev=u;return u;
    }
    du = p->Kp*(e-p->error_prev) + p->Ki*p->Ts*e + (p->Kd/p->Ts)*(e-2.0*p->error_prev+p->error_prev2);
    double u=p->output_prev+du;
    if(u>p->u_max){u=p->u_max;p->integrator-=p->K_aw*(u-(p->output_prev+du))*p->Ts;}
    else if(u<p->u_min){u=p->u_min;p->integrator-=p->K_aw*(u-(p->output_prev+du))*p->Ts;}
    p->error_prev2=p->error_prev;p->error_prev=e;p->output_prev=u;
    return u;
}

void pid_velocity_reset(pid_velocity_t *p){if(p){p->integrator=0;p->error_prev=0;p->error_prev2=0;p->is_initialized=0;}}

double friction_compensate(const friction_compensator_t *c, double vref){
    if(!c)return 0.0;
    double v=fabs(vref);double vs=c->v_transition;if(vs<1e-9)vs=1e-9;
    double stribeck=c->F_coulomb+(c->F_stiction-c->F_coulomb)*exp(-v*v/(vs*vs));
    double smooth=tanh(vref/vs);
    double sign=(vref>0)?1.0:-1.0;
    return stribeck*smooth+c->B_viscous*vref;
}

double sliding_mode_control(const sliding_mode_params_t *sm,
    double xr, double vr, double ar, double x, double v, double m, double Fe){
    if(!sm)return 0.0;
    double e=xr-x; double edot=vr-v;
    double s=sm->lambda*e+edot;
    double u_eq=m*(ar+sm->lambda*edot)+Fe;
    double sat;
    if(fabs(s)<=sm->phi)sat=s/sm->phi;
    else sat=(s>0)?1.0:-1.0;
    double u_sw=sm->K_gain*sat;
    double u=u_eq+u_sw;
    if(u>sm->output_max)u=sm->output_max;
    if(u<-sm->output_max)u=-sm->output_max;
    return u;
}

void hydraulic_force_control_init(hydraulic_force_controller_t *c,
    double Ac, double Ar, double ps, double pr, double Kpi, double Tii, double Kpo, double Tio, double Ts){
    if(!c)return;memset(c,0,sizeof(*c));
    c->area_cap=Ac;c->area_rod=Ar;c->p_supply=ps;c->p_return=pr;
    pid_velocity_init(&c->pressure_pid,Kpi,Tii,0.0,Ts,-1.0,1.0);
    pid_velocity_init(&c->force_pid,Kpo,Tio,0.0,Ts,-ps*Ac,ps*Ac);
}

void hydraulic_force_control_step(hydraulic_force_controller_t *c,
    double Fr, double pc, double pr, double *vcmd){
    if(!c||!vcmd)return;
    double F_meas=pc*c->area_cap-pr*c->area_rod;
    c->force_pid.setpoint=Fr;
    double dp_ref=pid_velocity_step(&c->force_pid,F_meas);
    c->pressure_pid.setpoint=dp_ref;
    double dp_meas=pc-pr;
    *vcmd=pid_velocity_step(&c->pressure_pid,dp_meas);
}

void pneumatic_servo_init(pneumatic_servo_t *s,
    double Kp, double Ti, double Td, double Ts, double m, double Ac, double Ar, double ps, double pa){
    if(!s)return;memset(s,0,sizeof(*s));
    pid_velocity_init(&s->position_pid,Kp,Ti,Td,Ts,-1.0,1.0);
    s->friction_comp.F_coulomb=5.0;s->friction_comp.F_stiction=8.0;
    s->friction_comp.B_viscous=50.0;s->friction_comp.v_transition=0.01;
    s->sliding_mode.lambda=50.0;s->sliding_mode.K_gain=20.0;
    s->sliding_mode.phi=0.001;s->sliding_mode.output_max=1.0;
    s->use_sliding_mode=0;s->mass_estimate=m;s->area_cap=Ac;s->area_rod=Ar;
    s->p_supply=ps;s->p_ambient=pa;
}

int pneumatic_servo_step(pneumatic_servo_t *s,
    double xr, double xm, double pc, double pr, double *uv){
    if(!s||!uv)return -1;
    double v_est=(xm-s->position_prev)/(s->position_pid.Ts+1e-9);
    s->velocity_estimated=0.7*s->velocity_estimated+0.3*v_est;
    s->position_prev=xm;
    double F_ff=friction_compensate(&s->friction_comp,s->velocity_estimated);
    double u_ctrl;
    (void)pc;(void)pr;
    if(s->use_sliding_mode){
        u_ctrl=sliding_mode_control(&s->sliding_mode,xr,0.0,0.0,xm,s->velocity_estimated,s->mass_estimate,F_ff);
    }else{
        s->position_pid.setpoint=xr;
        u_ctrl=pid_velocity_step(&s->position_pid,xm);
    }
    *uv=u_ctrl+F_ff/(s->p_supply*s->area_cap+1.0);
    if(*uv>1.0)*uv=1.0;if(*uv<-1.0)*uv=-1.0;
    return 0;
}

void adaptive_friction_estimate(double gamma, double vt, double *Fch, double ve, double dt){
    if(!Fch||vt<1e-9)return;
    double adapt=gamma*ve*tanh(ve/vt)*dt;
    *Fch+=adapt;
    if(*Fch<0)*Fch=0;
}

void trajectory_quintic(double x0, double xf, double T, double t, double *x, double *v, double *a){
    if(!x||!v||!a||T<=0)return;
    if(t<=0){*x=x0;*v=0;*a=0;return;}
    if(t>=T){*x=xf;*v=0;*a=0;return;}
    double tau=t/T;
    double t2=tau*tau,t3=t2*tau,t4=t3*tau,t5=t4*tau;
    double dx=xf-x0;
    *x=x0+dx*(10.0*t3-15.0*t4+6.0*t5);
    *v=dx*(30.0*t2-60.0*t3+30.0*t4)/T;
    *a=dx*(60.0*tau-180.0*t2+120.0*t3)/(T*T);
}

void pid_velocity_print_status(const pid_velocity_t *p){
    if(!p){ puts("PID: (null)"); return; }
    printf("PID Kp=%.3f Ki=%.3f Kd=%.3f Ts=%.4f out=%.3f",
           p->Kp,p->Ki,p->Kd,p->Ts,p->output_prev);
    puts("");
}

