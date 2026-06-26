/** @file actuator_dynamics.c @brief ODE integration and dynamic simulation */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "actuator_dynamics.h"
#include "pneumatic_actuator.h"
#include "hydraulic_actuator.h"
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void ode_euler_step(double t, double *y, double h, ode_rhs_func_t f,
                     void *params, int n_dims, double *dydt)
{
    if (!y || !f || !dydt || n_dims <= 0) return;
    f(t, y, params, n_dims, dydt);
    for (int i = 0; i < n_dims; i++) y[i] += h * dydt[i];
}

void ode_rk4_step(double t, double *y, double h, ode_rhs_func_t f,
                   void *params, int n_dims,
                   double *y1, double *y2, double *k1, double *k2, double *k3, double *k4)
{
    int i;
    if (!y || !f || n_dims <= 0) return;
    f(t, y, params, n_dims, k1);
    for (i = 0; i < n_dims; i++) y1[i] = y[i] + 0.5 * h * k1[i];
    f(t + 0.5*h, y1, params, n_dims, k2);
    for (i = 0; i < n_dims; i++) y2[i] = y[i] + 0.5 * h * k2[i];
    f(t + 0.5*h, y2, params, n_dims, k3);
    for (i = 0; i < n_dims; i++) y1[i] = y[i] + h * k3[i];
    f(t + h, y1, params, n_dims, k4);
    for (i = 0; i < n_dims; i++)
        y[i] += h * (k1[i] + 2.0*k2[i] + 2.0*k3[i] + k4[i]) / 6.0;
}

void ode_heun_step(double t, double *y, double h, ode_rhs_func_t f,
                    void *params, int n_dims, double *y_t, double *k1, double *k2)
{
    int i;
    if (!y || !f || n_dims <= 0) return;
    f(t, y, params, n_dims, k1);
    for (i = 0; i < n_dims; i++) y_t[i] = y[i] + h * k1[i];
    f(t + h, y_t, params, n_dims, k2);
    for (i = 0; i < n_dims; i++) y[i] += h * (k1[i] + k2[i]) / 2.0;
}

int ode_bogacki_shampine_step(double *t, double *y, double *h,
                               ode_rhs_func_t f, void *params,
                               int n_dims, ode_config_t *cfg)
{
    /* BS(2,3) coefficients from Bogacki & Shampine (1989) */
    int i;
    if (!t || !y || !h || !f || !cfg || n_dims <= 0) return -1;
    double *k1 = malloc(4 * n_dims * sizeof(double));
    double *k2 = k1 + n_dims;
    double *k3 = k2 + n_dims;
    double *k4 = k3 + n_dims;
    double *yt = malloc(n_dims * sizeof(double));
    double *y3 = malloc(n_dims * sizeof(double));
    double *y2 = malloc(n_dims * sizeof(double));
    double err_max, h_new;
    if (!k1 || !yt || !y3 || !y2) { free(k1); free(yt); free(y3); free(y2); return -1; }
    f(*t, y, params, n_dims, k1);
    for (i = 0; i < n_dims; i++) yt[i] = y[i] + 0.5*(*h)*k1[i];
    f(*t+0.5*(*h), yt, params, n_dims, k2);
    for (i = 0; i < n_dims; i++) yt[i] = y[i] + 0.75*(*h)*k2[i];
    f(*t+0.75*(*h), yt, params, n_dims, k3);
    /* 3rd order step */
    for (i = 0; i < n_dims; i++)
        y3[i] = y[i]+(*h)*(2.0*k1[i]+3.0*k2[i]+4.0*k3[i])/9.0;
    f(*t+(*h), y3, params, n_dims, k4);
    /* 2nd order embedded step */
    for (i = 0; i < n_dims; i++)
        y2[i] = y[i]+(*h)*(7.0*k1[i]+6.0*k2[i]+8.0*k3[i]+3.0*k4[i])/24.0;
    /* Error estimate */
    err_max = 0.0;
    for (i = 0; i < n_dims; i++) {
        double e = fabs(y3[i] - y2[i]);
        double sc = cfg->atol + cfg->rtol * fmax(fabs(y[i]), fabs(y3[i]));
        double er = e / sc;
        if (er > err_max) err_max = er;
    }
    /* Accept step if error within tolerance */
    if (err_max <= 1.0) {
        for (i = 0; i < n_dims; i++) y[i] = y3[i];
        *t += *h;
        cfg->stats_steps_taken++;
    } else {
        cfg->stats_steps_rejected++;
    }
    h_new = (*h)*fmin(2.0,fmax(0.2,0.9*pow(1.0/(err_max+1e-12),1.0/3.0)));
    if (h_new < cfg->dt_min) { free(k1);free(yt);free(y3);free(y2);return -1; }
    if (h_new > cfg->dt_max) h_new = cfg->dt_max;
    *h = h_new;
    free(k1);free(yt);free(y3);free(y2);
    return 0;
}

int ode_integrate_rk4(ode_rhs_func_t f, void *params, int n_dims,
                       double *y, double t_start, double t_end,
                       const ode_config_t *cfg,
                       int n_save, double *t_save, double *y_save)
{
    int step = 0, save_idx = 0;
    double t = t_start, h = cfg->dt_fixed;
    double *w1 = malloc(6 * n_dims * sizeof(double));
    if (!w1 || !y || !t_save || !y_save) { free(w1); return -1; }
    double *w2=w1+n_dims,*k1=w2+n_dims,*k2=k1+n_dims,*k3=k2+n_dims,*k4=k3+n_dims;
    if (n_save > 0) { t_save[0] = t; for(int i=0;i<n_dims;i++) y_save[i] = y[i]; save_idx=1; }
    while (t < t_end && step < cfg->max_steps) {
        if (t + h > t_end) h = t_end - t;
        ode_rk4_step(t, y, h, f, params, n_dims, w1, w2, k1, k2, k3, k4);
        t += h; step++;
        double frac = (double)save_idx / (double)(n_save - 1);
        double t_target = t_start + frac * (t_end - t_start);
        if (save_idx < n_save && t >= t_target - 0.5*h) {
            t_save[save_idx] = t;
            for (int i=0;i<n_dims;i++) y_save[save_idx*n_dims+i]=y[i];
            save_idx++;
        }
    }
    free(w1); ((ode_config_t*)cfg)->stats_steps_taken += step;
    return step;
}

void pneumatic_ode_rhs(double t, const double *y, void *params, int n_dims, double *dydt)
{
    pneumatic_ode_context_t *ctx = (pneumatic_ode_context_t*)params;
    pneumatic_state_t st;
    (void)t; (void)n_dims;
    if (!ctx || !y || !dydt) return;
    st.position = y[0]; st.velocity = y[1];
    st.pressure_cap = y[2]; st.pressure_rod = y[3];
    pneumatic_state_derivatives(&st, &ctx->dyn_params,
                                ctx->qm_cap, ctx->qm_rod, ctx->F_load, dydt);
}

int pneumatic_simulate_step(const pneumatic_dynamics_params_t *dp,
                             const double y0[4], double qm_cap, double qm_rod,
                             double F_load, double dt, int n_steps,
                             double *t_out, double *pos_out, double *vel_out)
{
    int i;
    double state[4], dstate[4];
    pneumatic_state_t st;
    if (!dp || !y0 || !t_out || !pos_out || !vel_out || n_steps <= 0) return -1;
    for (i=0;i<4;i++) state[i]=y0[i];
    for (i=0;i<n_steps;i++) {
        t_out[i] = i * dt;
        pos_out[i] = state[0]; vel_out[i] = state[1];
        st.position=state[0];st.velocity=state[1];
        st.pressure_cap=state[2];st.pressure_rod=state[3];
        pneumatic_state_derivatives(&st,dp,qm_cap,qm_rod,F_load,dstate);
        state[0]+=dt*dstate[0];state[1]+=dt*dstate[1];
        state[2]+=dt*dstate[2];state[3]+=dt*dstate[3];
        if (state[0]<0) state[0]=0;
        if (state[0]>dp->stroke) state[0]=dp->stroke;
    }
    return 0;
}

void hydraulic_ode_rhs(double t, const double *y, void *params, int n_dims, double *dydt)
{
    hydraulic_ode_context_t *ctx = (hydraulic_ode_context_t*)params;
    hydraulic_state_t st;
    (void)t; (void)n_dims;
    if (!ctx || !y || !dydt) return;
    st.position=y[0];st.velocity=y[1];
    st.pressure_cap=y[2];st.pressure_rod=y[3];
    hydraulic_state_derivatives(&st,&ctx->dyn_params,ctx->Q_cap,ctx->Q_rod,ctx->F_load,dydt);
}

int hydraulic_simulate_step(const hydraulic_dynamics_params_t *dp,
                             const double y0[4], double Q_cap, double Q_rod,
                             double F_load, double dt, int n_steps,
                             double *t_out, double *pos_out, double *vel_out)
{
    int i; double state[4], dstate[4]; hydraulic_state_t st;
    if (!dp||!y0||!t_out||!pos_out||!vel_out||n_steps<=0) return -1;
    for(i=0;i<4;i++) state[i]=y0[i];
    for(i=0;i<n_steps;i++){
        t_out[i]=i*dt;pos_out[i]=state[0];vel_out[i]=state[1];
        st.position=state[0];st.velocity=state[1];
        st.pressure_cap=state[2];st.pressure_rod=state[3];
        hydraulic_state_derivatives(&st,dp,Q_cap,Q_rod,F_load,dstate);
        for(int j=0;j<4;j++) state[j]+=dt*dstate[j];
        if(state[0]<0)state[0]=0;
        if(state[0]>dp->stroke)state[0]=dp->stroke;
    }
    return 0;
}

void hydraulic_linearize(const hydraulic_dynamics_params_t *p,
                          const double x0[4], const double u0[2],
                          double A[16], double B[8], double C[4], double D[2])
{
    double x=x0[0]; double Vc,Vr;
    (void)u0;
    if(!p||!A||!B||!C||!D) return;
    memset(A,0,16*sizeof(double));memset(B,0,8*sizeof(double));
    memset(C,0,4*sizeof(double));memset(D,0,2*sizeof(double));
    Vc=p->dead_vol_cap+p->area_cap*x;
    Vr=p->dead_vol_rod+p->area_rod*(p->stroke-x);
    if(Vc<1e-9)Vc=1e-9;
    if(Vr<1e-9)Vr=1e-9;
    double m=p->mass_load, beta=p->bulk_modulus;
    /* A matrix (row-major): 4x4 Jacobian */
    A[1]=1.0; /* dx/dt = v */
    A[4]=p->area_cap/m; A[5]=-p->friction_viscous/m;
    A[6]=-p->area_rod/m;
    A[8]=-beta*p->area_cap/Vc; A[10]=0.0; A[11]=0.0;
    A[13]=beta*p->area_rod/Vr; A[14]=0.0; A[15]=0.0;
    /* B matrix: 4x2 */
    B[0]=beta/Vc; B[5]=beta/Vr;
    /* C matrix: 1x4 (output = position) */
    C[0]=1.0;
}

int analyze_step_response(const double *t, const double *y, int n,
                           double ref, step_response_metrics_t *m)
{
    int i; double y_ss,y10,y90;
    if(!t||!y||!m||n<10) return -1;
    memset(m,0,sizeof(*m));
    y_ss=y[n-1]; m->steady_state_value=y_ss;
    m->steady_state_error=ref-y_ss;
    y10=0.1*y_ss+0.9*y[0];y90=0.9*y_ss+0.1*y[0];
    double y2pct=0.98*y_ss+0.02*y[0]; (void)y2pct;
    double t10=-1,t90=-1,t_settle=-1,ypeak=y[0],tpeak=0;
    for(i=0;i<n;i++){
        if(t10<0&&y[i]>=y10)t10=t[i];
        if(t90<0&&y[i]>=y90)t90=t[i];
        if(y[i]>ypeak){ypeak=y[i];tpeak=t[i];}
    }
    for(i=n-1;i>=0;i--){
        if(fabs(y[i]-y_ss)>0.02*fabs(y_ss-y[0])){t_settle=t[i];break;}
    }
    if(t10>=0&&t90>=0)m->rise_time=t90-t10;
    m->settling_time=t_settle;m->peak_time=tpeak;m->peak_value=ypeak;
    if(y_ss!=y[0])m->overshoot_percent=(ypeak-y_ss)/(y_ss-y[0])*100.0;
    return 0;
}

int pneumatic_simulate_timevarying(const pneumatic_dynamics_params_t *dp,
    const double y0[4], load_func_t lf, void *lctx,
    double qm_cap, double qm_rod, double dt, int n,
    double *t_out, double *pos_out, double *vel_out)
{
    int i; double s[4],ds[4]; pneumatic_state_t st;
    if(!dp||!y0||!lf||!t_out||!pos_out||!vel_out||n<=0) return -1;
    for(i=0;i<4;i++)s[i]=y0[i];
    for(i=0;i<n;i++){
        t_out[i]=i*dt;pos_out[i]=s[0];vel_out[i]=s[1];
        double Fl=lf(i*dt,s[0],s[1],lctx);
        st.position=s[0];st.velocity=s[1];st.pressure_cap=s[2];st.pressure_rod=s[3];
        pneumatic_state_derivatives(&st,dp,qm_cap,qm_rod,Fl,ds);
        for(int j=0;j<4;j++)s[j]+=dt*ds[j];
        if(s[0]<0)s[0]=0;
        if(s[0]>dp->stroke)s[0]=dp->stroke;
    }
    return 0;
}

void ode_config_init_default(ode_config_t *cfg){
    if(!cfg)return;
    memset(cfg,0,sizeof(*cfg));
    cfg->method=ODE_METHOD_RK4_CLASSIC;cfg->dt_fixed=1e-4;
    cfg->dt_min=1e-8;cfg->dt_max=1e-2;cfg->rtol=1e-6;cfg->atol=1e-9;
    cfg->max_steps=1000000;
}

void step_response_metrics_print(const step_response_metrics_t *m){
    if(!m){ puts("METRICS: (null)"); return; }
    printf("Steady-state: %.4f, Rise time: %.4fs, Settling: %.4fs",
           m->steady_state_value,m->rise_time,m->settling_time);
    puts("");
    printf("Overshoot: %.1f%%, Peak: %.4f @ %.4fs, SSE: %.4f",
           m->overshoot_percent,m->peak_value,m->peak_time,m->steady_state_error);
    puts("");
}

