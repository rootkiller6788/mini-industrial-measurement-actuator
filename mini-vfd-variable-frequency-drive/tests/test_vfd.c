/**
 * @file test_vfd.c
 * @brief Comprehensive test suite for VFD submodule
 */
#include "../include/vfd_core.h"
#include "../include/vfd_pwm.h"
#include "../include/vfd_control.h"
#include "../include/vfd_protection.h"
#include "../include/vfd_motor.h"
#include "../include/vfd_filter.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <assert.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int tests_run = 0, tests_passed = 0, tests_failed = 0;
#define TEST(n) do { tests_run++; printf("  TEST %s... ", n); } while(0)
#define PASS() do { tests_passed++; printf("PASSED\n"); } while(0)
#define FAIL(m) do { tests_failed++; printf("FAILED: %s\n", m); } while(0)
#define CHECK(c,m) do { if (c) PASS(); else FAIL(m); } while(0)

static void t_vf_linear(void) {
    TEST("Linear V/F at 0 Hz");
    vfd_config_t v; vfd_init(&v); vfd_set_linear_vf(&v,50,400,5);
    double x = vf_profile_voltage(&v.vf_profile, 0.0);
    CHECK(x < 1.0, "V(0)~0");

    TEST("Linear V/F at 50 Hz");
    x = vf_profile_voltage(&v.vf_profile, 50.0);
    CHECK(fabs(x-400.0) < 5.0, "V(50)=400");

    TEST("Field weakening at 100 Hz");
    x = vf_profile_voltage(&v.vf_profile, 100.0);
    CHECK(fabs(x-400.0) < 5.0, "constant above base");
}

static void t_vf_quadratic(void) {
    TEST("Quadratic V/F at 25 Hz");
    vfd_config_t v; vfd_init(&v); vfd_set_quadratic_vf(&v,50,400);
    double x = vf_profile_voltage(&v.vf_profile, 25.0);
    CHECK(fabs(x-100.0) < 15.0, "V(25)~100");
}

static void t_ramp(void) {
    TEST("Linear ramp accel");
    ramp_generator_t r; memset(&r,0,sizeof(r));
    r.type=RAMP_LINEAR; r.accel_time_s=10; r.decel_time_s=10;
    double out=0;
    for(int i=0;i<100;i++) out=ramp_update(&r,50,0.01);
    CHECK(fabs(out-5.0)<0.2, "1s->5Hz");

    TEST("Ramp reaches target");
    for(int i=0;i<1000;i++) out=ramp_update(&r,50,0.01);
    CHECK(fabs(out-50.0)<0.001, "reaches 50Hz");
}

static void t_clarke(void) {
    TEST("Clarke balanced");
    phase_voltage_t a={230,-115,-115};
    alpha_beta_t ab=clarke_transform(&a);
    CHECK(fabs(ab.alpha-230.0)<5.0, "alpha~230");
    CHECK(fabs(ab.zero)<1.0, "zero~0");
}

static void t_park(void) {
    TEST("Park theta=0");
    alpha_beta_t ab={230,0,0};
    dq_voltage_t dq=park_transform(&ab,0);
    CHECK(fabs(dq.d-230.0)<1.0, "d=alpha");
    CHECK(fabs(dq.q)<1.0, "q=0");

    TEST("Inverse Park round-trip");
    dq_voltage_t dq2={100,50};
    alpha_beta_t ab2=inverse_park_transform(&dq2,M_PI/4.0);
    dq_voltage_t dq3=park_transform(&ab2,M_PI/4.0);
    CHECK(fabs(dq3.d-100.0)<1e-6 && fabs(dq3.q-50.0)<1e-6, "identity");
}

static void t_svpwm(void) {
    TEST("SVPWM sector");
    svpwm_sector_t sv=svpwm_compute(200,115.47,565,0.00025);
    CHECK(sv.sector>=1&&sv.sector<=6, "valid sector");
    CHECK(sv.t1+sv.t2<=0.00025*1.01, "T1+T2<=Ts");

    TEST("SVPWM duty in [0,1]");
    pwm_duty_t d=svpwm_to_duty(&sv);
    CHECK(d.duty_a>=0.0&&d.duty_a<=1.0, "duty_a ok");
    CHECK(d.duty_b>=0.0&&d.duty_b<=1.0, "duty_b ok");
    CHECK(d.duty_c>=0.0&&d.duty_c<=1.0, "duty_c ok");
}

static void t_pi(void) {
    TEST("PI proportional");
    pi_controller_t pi; pi_params_t p={1.0,0.0,0.01,-100,100,0};
    pi_init(&pi,&p);
    double out=pi_step(&pi,10,0);
    CHECK(fabs(out-10.0)<0.2, "P=Kp*e");

    TEST("PI anti-windup");
    p.ki=10; p.output_max=5; p.output_min=-5; p.kc=1.0;
    pi_init(&pi,&p);
    for(int i=0;i<100;i++) out=pi_step(&pi,10,0);
    CHECK(out<=5.0+1e-6&&out>=-5.0-1e-6, "clamped");
}

static void t_speed(void) {
    TEST("Sync speed 4-pole 50Hz");
    CHECK(fabs(motor_sync_speed_rpm(50,4)-1500.0)<1.0, "1500 RPM");
    TEST("Sync speed 2-pole 60Hz");
    CHECK(fabs(motor_sync_speed_rpm(60,2)-3600.0)<1.0, "3600 RPM");
}

static void t_mode(void) {
    TEST("STOP->RUN");
    vfd_config_t v; vfd_init(&v); v.enable=true;
    CHECK(vfd_set_mode(&v,VFD_MODE_RUN), "ok");
    TEST("Fault blocks RUN");
    v.fault_code=0x0001;
    CHECK(!vfd_set_mode(&v,VFD_MODE_RUN), "blocked");
}

static void t_skip(void) {
    TEST("Skip band clamp");
    vfd_config_t v; vfd_init(&v);
    v.skip_freq_low_hz[0]=20; v.skip_freq_high_hz[0]=25; v.num_skip_bands=1;
    double r=vfd_clamp_skip_bands(&v,22);
    CHECK(fabs(r-20.0)<0.01, "22->20");
    r=vfd_clamp_skip_bands(&v,24);
    CHECK(fabs(r-25.0)<0.01, "24->25");
}

static void t_np(void) {
    TEST("Nameplate parse");
    motor_nameplate_t np;
    CHECK(motor_nameplate_parse(&np,"7.5,400,14.5,50,1450,4,0.85,91.0"), "ok");
    CHECK(fabs(np.rated_power_kw-7.5)<0.01, "7.5kW");
    CHECK(np.num_poles==4, "4-pole");
}

static void t_load(void) {
    TEST("Constant torque");
    mechanical_load_t l; mechanical_load_init(&l,LOAD_CONSTANT_TORQUE,10,0,0,0,1,100);
    CHECK(fabs(mechanical_load_torque(&l,100)-10.0)<0.01, "T=10");
    TEST("Quadratic torque");
    mechanical_load_init(&l,LOAD_QUADRATIC_TORQUE,0,0,0.001,0,1,100);
    CHECK(fabs(mechanical_load_torque(&l,100)-10.0)<0.1, "T=kw^2=10");
}

static void t_filt(void) {
    TEST("LPF DC");
    lowpass_filter_t f; lpf_init(&f,100,10000);
    double y; for(int i=0;i<100;i++) y=lpf_step(&f,5);
    CHECK(fabs(y-5.0)<0.01, "DC=5");
    TEST("Moving average");
    moving_average_t m; ma_init(&m,8);
    for(int i=0;i<20;i++) y=ma_step(&m,3);
    CHECK(fabs(y-3.0)<0.01, "MA=3");
}

static void t_prot(void) {
    TEST("Protection init");
    protection_engine_t pe; protection_init(&pe,16,400,565);
    CHECK(pe.active_faults==0, "no faults");
    TEST("Thermal heating");
    motor_thermal_model_t mtm; motor_thermal_init(&mtm,10,100,200,1.15,0.01);
    double s=0;
    for(int i=0;i<1000;i++) s=motor_thermal_update(&mtm,15,true,0.01);
    CHECK(s>0.05, "heating");
    TEST("Thermal cooling");
    double hs=s;
    for(int i=0;i<500;i++) s=motor_thermal_update(&mtm,0,false,0.01);
    CHECK(s<hs, "cooling");
}

int main(void) {
    printf("=== VFD Test Suite ===\n\n");
    t_vf_linear(); t_vf_quadratic(); t_speed(); t_np();
    t_ramp(); t_pi(); t_mode(); t_skip();
    t_clarke(); t_park(); t_svpwm();
    t_load(); t_filt(); t_prot();
    printf("\n=== %d/%d passed, %d failed ===\n", tests_passed, tests_run, tests_failed);
    return tests_failed > 0 ? 1 : 0;
}
