#include <stdio.h>
#include <math.h>
#include <time.h>
#include "../include/uncertainty_types.h"
#include "../include/uncertainty_gum.h"
#include "../include/uncertainty_statistics.h"
#include "../include/uncertainty_calibration.h"
#include "../include/uncertainty_monte_carlo.h"

static double bm(const double x[], int n) {
    double s=0.0;int i;for(i=0;i<n;i++)s+=x[i]*x[i];return sqrt(s);
}

static void run_bench(const char *name, int N, void (*fn)(void)) {
    clock_t s=clock();
    int i; for(i=0;i<N;i++) fn();
    clock_t e=clock();
    double ms=1000.0*(double)(e-s)/(double)CLOCKS_PER_SEC;
    printf("  %-35s %8d iter  %10.3f ms  %8.3f us/iter\n",
           name,N,ms,ms*1000.0/(double)N);
}

/* Global data for benchmarks */
static double data[10000];
static int data_ready = 0;

static void init_data(void) {
    if(data_ready)return;
    int i;for(i=0;i<10000;i++)data[i]=10.0+0.1*sin((double)i*0.1);
    data_ready=1;
}

static void bench_mean(void) { statistics_mean(data,10000); }
static void bench_variance(void) { statistics_variance(data,10000); }
static void bench_sem(void) { statistics_standard_error(data,10000); }
static void bench_skewness(void) { statistics_skewness(data,10000); }
static void bench_kurtosis(void) { statistics_kurtosis(data,10000); }
static void bench_correlation(void) { statistics_correlation(data,data,1000); }

static void bench_welford(void) {
    size_t c=0;double m=0.0,m2=0.0;
    int j;for(j=0;j<10000;j++)statistics_welford_update(data[j],&c,&m,&m2);
}

static void bench_gum(void) {
    uncertainty_budget_t b;double dd[]={10.1,10.2,9.9,10.0,10.1};
    gum_budget_init(&b);gum_add_type_a(&b,"R","r",dd,5,1.0);
    gum_add_type_b(&b,"S","s",0.0,0.05,DISTRIBUTION_UNIFORM,0.0,1.0,1000);
    gum_evaluate(&b,CONFIDENCE_95_45);
}

static void bench_cal(void) {
    calibration_point_t p[5];calibration_curve_t cv;int j;
    for(j=0;j<5;j++){p[j].reference_value=j*2.0;p[j].measured_value=j*4.1;}
    calibration_linear_fit(p,5,&cv);
}

static void bench_mc(void) {
    uncertainty_budget_t b;monte_carlo_config_t c;monte_carlo_result_t r;
    gum_budget_init(&b);
    gum_add_type_b(&b,"X1","x1",1.0,0.1,DISTRIBUTION_NORMAL,2.0,1.0,100);
    gum_add_type_b(&b,"X2","x2",2.0,0.2,DISTRIBUTION_NORMAL,2.0,1.0,100);
    c.num_trials=10000;c.random_seed=42;c.coverage_prob=0.95;
    c.adaptive_enabled=0;c.tolerance=0.01;
    mc_evaluate(&c,bm,&b,&r);
}

int main(void) {
    init_data();
    printf("\n=============================================\n");
    printf("  UNCERTAINTY MODULE PERFORMANCE BENCHMARKS\n");
    printf("=============================================\n\n");
    printf("--- Statistics ---\n");
    run_bench("Mean (n=10000)",10000,bench_mean);
    run_bench("Variance (n=10000)",5000,bench_variance);
    run_bench("SEM (n=10000)",5000,bench_sem);
    run_bench("Skewness (n=10000)",1000,bench_skewness);
    run_bench("Kurtosis (n=10000)",1000,bench_kurtosis);
    run_bench("Correlation (n=1000)",5000,bench_correlation);
    printf("\n--- Welford Online ---\n");
    run_bench("Welford x10000",100,bench_welford);
    printf("\n--- GUM ---\n");
    run_bench("TypeA+combined",1000,bench_gum);
    printf("\n--- Calibration ---\n");
    run_bench("Linear fit (n=5)",10000,bench_cal);
    printf("\n--- Monte Carlo ---\n");
    run_bench("MC 10000 trials",10,bench_mc);
    printf("\n=============================================\n\n");
    return 0;
}
