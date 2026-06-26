/**
 * @file temperature_thermistor.c
 * @brief NTC/PTC thermistor temperature conversion.
 * Beta parameter model, Steinhart-Hart equation, self-heating analysis.
 * Knowledge: L1(thermistor types), L2(Steinhart-Hart), L5(cubic solver, LSQ fitting)
 */

#include "temperature_thermistor.h"
#include <math.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ─── Beta Parameter Model ─── */

double thermistor_resistance_beta(double r_25, double beta, double t_c)
{
    if (r_25 <= 0.0 || beta <= 0.0) return NAN;
    double t_k = t_c + 273.15;
    if (t_k <= 0.0) return NAN;
    double exponent = beta * (1.0/t_k - 1.0/THERMISTOR_T25_K);
    if (exponent > 700.0) exponent = 700.0;
    if (exponent < -700.0) exponent = -700.0;
    return r_25 * exp(exponent);
}

double thermistor_temperature_beta(double r_measured, double r_25, double beta)
{
    if (r_measured <= 0.0 || r_25 <= 0.0 || beta <= 0.0) return NAN;
    double ln_ratio = log(r_measured / r_25);
    double inv_t = 1.0/THERMISTOR_T25_K + ln_ratio / beta;
    if (inv_t <= 0.0) return NAN;
    return (1.0/inv_t) - 273.15;
}

double thermistor_beta_from_calibration(double r_1, double t_1_c,
                                        double r_2, double t_2_c)
{
    if (r_1 <= 0.0 || r_2 <= 0.0 || fabs(t_1_c - t_2_c) < 0.001) return NAN;
    double t1 = t_1_c + 273.15, t2 = t_2_c + 273.15;
    if (t1 <= 0.0 || t2 <= 0.0) return NAN;
    return log(r_1/r_2) / (1.0/t1 - 1.0/t2);
}

/* ─── Cardano cubic solver for Steinhart-Hart inversion ─── */

static double solve_depressed_cubic(double a, double b, double c)
{
    if (fabs(a) < 1e-30) {
        if (fabs(b) < 1e-30) return NAN;
        return -c / b;
    }
    double p = b / a, q = c / a;
    double D = (q*q)/4.0 + (p*p*p)/27.0;
    if (D > 0.0) {
        double sqrtD = sqrt(D);
        return cbrt(-q/2.0 + sqrtD) + cbrt(-q/2.0 - sqrtD);
    } else if (D < 0.0) {
        double phi = acos(-q/2.0 / sqrt(-(p*p*p)/27.0));
        double r = 2.0 * sqrt(-p/3.0);
        double x0 = r * cos(phi/3.0);
        double x1 = r * cos((phi + 2.0*M_PI)/3.0);
        double x2 = r * cos((phi + 4.0*M_PI)/3.0);
        double x = x0; if (x1 > x) x = x1; if (x2 > x) x = x2;
        return x;
    }
    return (q >= 0.0) ? -2.0*cbrt(q/2.0) : 2.0*cbrt(-q/2.0);
}

/* ─── Steinhart-Hart Equation ─── */

double thermistor_resistance_steinhart(const steinhart_hart_coeff_t *shc, double t_c)
{
    if (shc == NULL) return NAN;
    double t_k = t_c + 273.15;
    if (t_k <= 0.0) return NAN;
    double inv_t = 1.0 / t_k;

    if (shc->use_4param) {
        double rhs = inv_t - shc->A;
        double x = log(10000.0);
        for (int iter = 0; iter < 30; iter++) {
            double x2 = x*x, x3 = x2*x;
            double f  = shc->D*x3 + shc->C*x2 + shc->B*x - rhs;
            double fp = 3.0*shc->D*x2 + 2.0*shc->C*x + shc->B;
            if (fabs(fp) < 1e-15) break;
            double dx = f / fp;
            x -= dx;
            if (fabs(dx) < 1e-10) break;
        }
        return exp(x);
    } else {
        double x = solve_depressed_cubic(shc->C, shc->B, shc->A - inv_t);
        if (isnan(x)) return NAN;
        return exp(x);
    }
}

double thermistor_temperature_steinhart(const steinhart_hart_coeff_t *shc,
                                        double resistance)
{
    if (shc == NULL || resistance <= 0.0) return NAN;
    double ln_r = log(resistance);
    double ln_r2 = ln_r*ln_r, ln_r3 = ln_r2*ln_r;
    double inv_t = shc->use_4param
        ? shc->A + shc->B*ln_r + shc->C*ln_r2 + shc->D*ln_r3
        : shc->A + shc->B*ln_r + shc->C*ln_r3;
    if (inv_t <= 0.0) return NAN;
    return (1.0/inv_t) - 273.15;
}

/* ─── 3-Point Calibration (Cramer's Rule) ─── */

int thermistor_fit_steinhart_3point(const double r[3], const double t_c[3],
                                    steinhart_hart_coeff_t *shc_out)
{
    if (r == NULL || t_c == NULL || shc_out == NULL) return 0;
    double x[3], y[3];
    for (int i = 0; i < 3; i++) {
        if (r[i] <= 0.0) return 0;
        double t_k = t_c[i] + 273.15;
        if (t_k <= 0.0) return 0;
        x[i] = log(r[i]); y[i] = 1.0/t_k;
    }
    double x1=x[0], x2=x[1], x3=x[2], y1=y[0], y2=y[1], y3=y[2];
    double x13=x1*x1*x1, x23=x2*x2*x2, x33=x3*x3*x3;

    double det = x2*x33 + x3*x13 + x1*x23 - x3*x23 - x1*x33 - x2*x13;
    if (fabs(det) < 1e-30) return 0;

    double detA = y1*(x2*x33 - x3*x23) + y2*(x3*x13 - x1*x33) + y3*(x1*x23 - x2*x13);
    double detB = y2*x33 - y3*x23 + y3*x13 - y1*x33 + y1*x23 - y2*x13;
    double detC = x2*y3 - x3*y2 + x3*y1 - x1*y3 + x1*y2 - x2*y1;

    shc_out->A = detA/det; shc_out->B = detB/det; shc_out->C = detC/det;
    shc_out->D = 0.0; shc_out->use_4param = 0;
    return 1;
}

/* ─── Least-Squares Multi-point Fitting ─── */

static int gauss_solve(double *M, int n)
{
    for (int col = 0; col < n; col++) {
        int max_r = col; double max_v = fabs(M[col*(n+1)+col]);
        for (int r = col+1; r < n; r++) {
            double v = fabs(M[r*(n+1)+col]);
            if (v > max_v) { max_v = v; max_r = r; }
        }
        if (max_v < 1e-30) return 0;
        if (max_r != col)
            for (int j = 0; j <= n; j++) {
                double t = M[col*(n+1)+j]; M[col*(n+1)+j] = M[max_r*(n+1)+j]; M[max_r*(n+1)+j] = t;
            }
        double piv = M[col*(n+1)+col];
        for (int r = col+1; r < n; r++) {
            double f = M[r*(n+1)+col] / piv;
            for (int j = col; j <= n; j++) M[r*(n+1)+j] -= f * M[col*(n+1)+j];
        }
    }
    for (int i = n-1; i >= 0; i--) {
        double s = M[i*(n+1)+n];
        for (int j = i+1; j < n; j++) s -= M[i*(n+1)+j] * M[j*(n+1)+n];
        M[i*(n+1)+n] = s / M[i*(n+1)+i];
    }
    return 1;
}

int thermistor_fit_steinhart_ls(const double *r, const double *t_c,
                                int n_points, int use_4param,
                                steinhart_hart_coeff_t *shc_out)
{
    if (r == NULL || t_c == NULL || shc_out == NULL || n_points < 3) return 0;
    int dim = use_4param ? 4 : 3;
    if (use_4param && n_points < 4) return 0;

    double *A = (double *)calloc((size_t)dim*(size_t)(dim+1), sizeof(double));
    if (A == NULL) return 0;

    for (int i = 0; i < n_points; i++) {
        double t_k = t_c[i] + 273.15;
        if (t_k <= 0.0 || r[i] <= 0.0) { free(A); return 0; }
        double x = log(r[i]), y = 1.0/t_k;
        double xp[6] = {1.0, x, x*x, x*x*x, x*x*x*x, x*x*x*x*x*x};
        for (int j = 0; j < dim; j++) {
            A[j*(dim+1)+dim] += xp[j] * y;
            for (int k = 0; k < dim; k++) A[j*(dim+1)+k] += xp[j] * xp[k];
        }
    }

    int ok = gauss_solve(A, dim);
    if (ok) {
        shc_out->A = A[0*(dim+1)+dim]; shc_out->B = A[1*(dim+1)+dim];
        shc_out->C = A[2*(dim+1)+dim];
        shc_out->D = use_4param ? A[3*(dim+1)+dim] : 0.0;
        shc_out->use_4param = use_4param;
    }
    free(A);
    return ok;
}

/* ─── Self-Heating Analysis ─── */

double thermistor_self_heating(double current_ma, double resistance,
                               double dissipation_const)
{
    if (dissipation_const <= 0.0) return NAN;
    return (current_ma*current_ma*resistance/1000.0) / dissipation_const;
}

double thermistor_max_current(double max_delta_t_c, double resistance,
                              double dissipation_const)
{
    if (resistance <= 0.0 || dissipation_const <= 0.0 || max_delta_t_c <= 0.0)
        return NAN;
    return sqrt(max_delta_t_c * dissipation_const * 1000.0 / resistance);
}

double thermistor_tcr(double beta, double t_c)
{
    if (beta <= 0.0) return NAN;
    double t_k = t_c + 273.15;
    if (t_k <= 0.0) return NAN;
    return -beta / (t_k * t_k);
}
