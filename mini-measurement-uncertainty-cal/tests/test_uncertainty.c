#include <stdio.h>
#include <math.h>
#include <assert.h>
#include <string.h>
#include "../include/uncertainty_types.h"
#include "../include/uncertainty_gum.h"
#include "../include/uncertainty_statistics.h"
#include "../include/uncertainty_calibration.h"
#include "../include/uncertainty_propagation.h"
#include "../include/uncertainty_monte_carlo.h"

static int tests_run = 0;
static int tests_passed = 0;

#define TEST(n) do { tests_run++; printf("  TEST %s... ", n); } while(0)
#define PASS() do { tests_passed++; printf("PASS\n"); } while(0)
#define CHECK(c) do { if(!(c)){printf("FAIL at %s:%d\n",__FILE__,__LINE__);return;} } while(0)
#define CLOSE(a,b,t) do { if(fabs((a)-(b))>(t)){printf("FAIL: %.6g!=%.6g\n",(a),(b));return;} } while(0)

static void test_types(void) {
    TEST("distribution_name");
    CHECK(strcmp(distribution_name(DISTRIBUTION_NORMAL),"Normal")==0);
    CHECK(strcmp(distribution_name(DISTRIBUTION_UNIFORM),"Uniform (Rectangular)")==0);
    PASS();
    TEST("distribution_divisor");
    CLOSE(distribution_divisor(DISTRIBUTION_UNIFORM,0.0),1.73205,0.001);
    CLOSE(distribution_divisor(DISTRIBUTION_NORMAL,2.0),2.0,0.001);
    PASS();
    TEST("coverage_factor_for_level");
    CLOSE(coverage_factor_for_level(CONFIDENCE_95_00),1.960,0.001);
    CLOSE(coverage_factor_for_level(CONFIDENCE_95_45),2.000,0.001);
    PASS();
}

static void test_stats(void) {
    double d[]={1,2,3,4,5};
    TEST("mean"); CLOSE(statistics_mean(d,5),3.0,1e-9); PASS();
    TEST("stddev"); CLOSE(statistics_stddev(d,5),1.58113883,0.001); PASS();
    TEST("SEM"); CLOSE(statistics_standard_error(d,5),0.70710678,0.001); PASS();
    TEST("skewness"); CHECK(fabs(statistics_skewness(d,5))<0.01); PASS();
    TEST("kurtosis"); CHECK(statistics_kurtosis(d,5)<0.0); PASS();
    TEST("welford");
    size_t c=0;double m=0.0,m2=0.0;
    for(int i=0;i<5;i++)statistics_welford_update(d[i],&c,&m,&m2);
    CLOSE(m,3.0,1e-9);PASS();
    double db[]={2,2,2,2,2};
    TEST("const_mean");CLOSE(statistics_mean(db,5),2.0,1e-9);PASS();
    TEST("const_std");CLOSE(statistics_stddev(db,5),0.0,1e-9);PASS();
    TEST("minmax");CLOSE(statistics_min(d,5),1.0,1e-9);CLOSE(statistics_max(d,5),5.0,1e-9);PASS();
    double md[]={5,1,3,4,2};
    TEST("median");CLOSE(statistics_median(md,5),3.0,1e-9);PASS();
    double qd[]={1,2,3,4,5,6,7,8};
    TEST("iqr");CLOSE(statistics_iqr(qd,8),4.0,1.0);PASS();
    double x[]={1,2,3,4,5},y[]={2,4,6,8,10},y2[]={10,8,6,4,2};
    TEST("corr+");CLOSE(statistics_correlation(x,y,5),1.0,1e-9);PASS();
    TEST("corr-");CLOSE(statistics_correlation(x,y2,5),-1.0,1e-9);PASS();
    TEST("cov");CHECK(statistics_covariance(x,y,5)>0.0);PASS();
    TEST("t95");CLOSE(statistics_t95_lookup(10),2.2281,0.01);PASS();
    TEST("chi2");double c2=statistics_chi2_critical(0.05,5);CHECK(c2>5&&c2<20);PASS();
    double nd[]={-1.28,-0.84,-0.52,-0.25,0.0,0.13,0.25,0.52,0.84,1.28};
    TEST("sw");CHECK(statistics_shapiro_wilk_w(nd,10)>0.4);PASS();
    double od[]={1.0,1.1,1.2,1.15,5.0};
    TEST("dixon");CHECK(statistics_dixon_q(od,5,-1)>0.5);PASS();
}

static void test_gum(void) {
    uncertainty_budget_t b;
    TEST("init");gum_budget_init(&b);CHECK(b.num_components==0);PASS();
    TEST("typeA");
    double m[]={10.1,10.2,9.9,10.0,10.1};
    CHECK(gum_add_type_a(&b,"Rep","R",m,5,1.0)==0);
    CLOSE(b.components[0].estimate,10.06,0.01);PASS();
    TEST("typeB_u");
    CHECK(gum_add_type_b(&b,"Res","r",0.0,0.05,DISTRIBUTION_UNIFORM,0.0,1.0,1000)==0);
    CLOSE(b.components[1].standard_uncertainty,0.05/1.73205,0.001);PASS();
    TEST("typeB_n");
    CHECK(gum_add_type_b(&b,"Cert","c",0.0,0.10,DISTRIBUTION_NORMAL,2.0,1.0,500)==0);
    CLOSE(b.components[2].standard_uncertainty,0.05,0.001);PASS();
    TEST("combined");double uc=gum_compute_combined(&b);CHECK(uc>0);PASS();
    TEST("dof");double nu=gum_compute_effective_dof(&b);CHECK(nu>0);PASS();
    TEST("expanded");double U=gum_compute_expanded(&b,CONFIDENCE_95_45);CHECK(U>uc);PASS();
    TEST("evaluate");
    uncertainty_budget_t b2;gum_budget_init(&b2);
    double m2[]={100,100.1,99.9,100,100.05};
    gum_add_type_a(&b2,"R","r",m2,5,1.0);
    gum_add_type_b(&b2,"S","s",0.0,0.15,DISTRIBUTION_NORMAL,2.0,1.0,100);
    U=gum_evaluate(&b2,CONFIDENCE_95_45);CHECK(U>0);PASS();
    TEST("resolution");CLOSE(gum_resolution_uncertainty(0.001),0.000288675,1e-6);PASS();
    TEST("certificate");CLOSE(gum_certificate_uncertainty(0.10,2.0),0.05,1e-9);PASS();
    measurement_result_t r;
    TEST("format_result");
    gum_format_result(&r,10.06,&b,"mm","Len");CLOSE(r.value,10.06,0.001);PASS();
}

static double tm(const double x[], int n, void *ctx) {
    (void)ctx; return (n<2)?0.0:x[0]+x[1]*x[1];
}

static void test_cal(void) {
    calibration_point_t p[5];
    calibration_curve_t cv;
    TEST("linfit");
    p[0].reference_value=0;p[0].measured_value=0.1;
    p[1].reference_value=2;p[1].measured_value=4.2;
    p[2].reference_value=4;p[2].measured_value=8.1;
    p[3].reference_value=6;p[3].measured_value=12.2;
    p[4].reference_value=8;p[4].measured_value=16.0;
    CHECK(calibration_linear_fit(p,5,&cv)==0);
    CLOSE(cv.coefficients[0],0.16,0.1);CLOSE(cv.coefficients[1],1.99,0.05);PASS();
    TEST("evaluate");CLOSE(calibration_evaluate(&cv,5.0),10.11,0.2);PASS();
    TEST("polyfit");
    calibration_curve_t pc;
    p[0].measured_value=0.0;p[1].measured_value=2.0;p[2].measured_value=4.0;
    p[3].measured_value=6.0;p[4].measured_value=8.0;
    CHECK(calibration_polynomial_fit(p,5,1,&pc)==0);
    CLOSE(pc.coefficients[1],1.0,0.01);PASS();
    TEST("recal_yes");CHECK(calibration_needs_recalibration(100,101.5,0.5,2.0)==1);PASS();
    TEST("recal_no");CHECK(calibration_needs_recalibration(100,100.3,0.5,2.0)==0);PASS();
    TEST("interval");double iv=calibration_optimal_interval(100,100.5,365,2.0,0.7);
    CHECK(iv>0&&iv<3650);PASS();
}

static void test_prop(void) {
    double x[]={1,2};
    TEST("sensitivity");CLOSE(propagation_sensitivity(tm,NULL,x,2,1),4.0,0.001);PASS();
    TEST("combined");
    double ci[]={1,4},ui[]={0.1,0.05};
    CLOSE(propagation_combined(ci,ui,NULL,2),sqrt(0.01+16*0.0025),0.001);PASS();
    TEST("linear_ok");CHECK(propagation_is_linear_adequate(0.20,0.21,0.10)==1);PASS();
    TEST("linear_bad");CHECK(propagation_is_linear_adequate(0.20,0.30,0.10)==0);PASS();
}

static double mcm(const double x[], int n) { return (n<2)?0.0:x[0]+x[1]; }

static void test_mc(void) {
    TEST("uniform");unsigned int s=12345;double u=mc_rand_uniform(&s);CHECK(u>=0&&u<1);PASS();
    TEST("normal");s=12345;CHECK(fabs(mc_rand_normal(&s))<10);PASS();
    TEST("evaluate");
    uncertainty_budget_t b;gum_budget_init(&b);
    gum_add_type_b(&b,"X1","x1",1.0,0.1,DISTRIBUTION_NORMAL,2.0,1.0,100);
    gum_add_type_b(&b,"X2","x2",2.0,0.2,DISTRIBUTION_NORMAL,2.0,1.0,100);
    monte_carlo_config_t c;c.num_trials=50000;c.random_seed=42;
    c.coverage_prob=0.95;c.adaptive_enabled=0;c.tolerance=0.01;
    monte_carlo_result_t r;
    CHECK(mc_evaluate(&c,mcm,&b,&r)==0);
    CLOSE(r.estimate,3.0,0.1);CHECK(r.standard_uncertainty>0);
    CHECK(r.low_endpoint<r.high_endpoint);PASS();
}

int main(void) {
    printf("\n=== Measurement Uncertainty Test Suite ===\n\n");
    test_types();test_stats();test_gum();test_cal();test_prop();test_mc();
    printf("\n=== Results: %d/%d tests passed ===\n",tests_passed,tests_run);
    return (tests_passed==tests_run)?0:1;
}
