/**
 * uncertainty_propagation.c - Law of Propagation of Uncertainty (GUM Sec 5)
 *
 * Implements LPU: sensitivity coefficients, combined uncertainty with
 * correlation, second-order correction, covariance matrix.
 */
#include <math.h>
#include <float.h>
#include <stdlib.h>
#include <stdio.h>
#include "../include/uncertainty_propagation.h"

double propagation_sensitivity(measurement_model_fn f, void *ctx,
                               const double x[], int n, int i) {
    /** Central finite difference: c_i = (f(x+h*ei) - f(x-h*ei)) / (2h)
     *  O(h^2) accurate. Optimal h = |xi| * cbrt(DBL_EPSILON). */
    double h, f_fwd, f_bwd;
    double *xf, *xb;
    int j;
    if (!f || !x || i < 0 || i >= n) return 0.0;
    h = fmax(fabs(x[i]), 1.0) * cbrt(DBL_EPSILON);
    if (h < 1e-15) h = 1e-6;
    xf = (double*)malloc(n * sizeof(double));
    xb = (double*)malloc(n * sizeof(double));
    if (!xf || !xb) { free(xf); free(xb); return 0.0; }
    for (j = 0; j < n; j++) { xf[j] = x[j]; xb[j] = x[j]; }
    xf[i] += h; xb[i] -= h;
    f_fwd = f(xf, n, ctx); f_bwd = f(xb, n, ctx);
    free(xf); free(xb);
    return (f_fwd - f_bwd) / (2.0 * h);
}

void propagation_all_sensitivities(measurement_model_fn f, void *ctx,
                                   const double x[], int n, double c_out[]) {
    int i;
    for (i = 0; i < n; i++)
        c_out[i] = propagation_sensitivity(f, ctx, x, n, i);
}

double propagation_combined(const double c[], const double u[],
                            const double corr[], int n_inputs) {
    /** GUM Eq. (10)/(13): combined standard uncertainty.
     *  Uncorrelated: u_c = sqrt(sum ci^2 * ui^2)
     *  Correlated:   u_c = sqrt(sum ci^2 ui^2 + 2 sum_{i<j} ci cj ui uj rij) */
    double sum_sq = 0.0;
    int i, j;
    for (i = 0; i < n_inputs; i++) {
        double t = c[i] * u[i]; sum_sq += t * t;
    }
    if (corr) {
        double cross = 0.0;
        for (i = 0; i < n_inputs; i++)
            for (j = i + 1; j < n_inputs; j++)
                cross += c[i] * c[j] * u[i] * u[j] * corr[i * n_inputs + j];
        sum_sq += 2.0 * cross;
    }
    return (sum_sq >= 0.0) ? sqrt(sum_sq) : 0.0;
}

double propagation_compute_budget(uncertainty_budget_t *budget) {
    /** Compute combined uncertainty from budget components. Updates each
     *  component's uncertainty_contrib field. */
    double sum_sq = 0.0;
    int i;
    if (!budget || budget->num_components == 0) return 0.0;
    for (i = 0; i < budget->num_components; i++) {
        uncertainty_component_t *c = &budget->components[i];
        double contrib = c->sensitivity_coeff * c->standard_uncertainty;
        c->uncertainty_contrib = fabs(contrib);
        sum_sq += contrib * contrib;
    }
    budget->combined_uncertainty = sqrt(sum_sq);
    return budget->combined_uncertainty;
}

void propagation_contributions(const uncertainty_budget_t *budget,
                               double perc_out[]) {
    /** Percentage contribution: contrib_i% = 100 * (ci*ui)^2 / uc^2.
     *  Pareto analysis for identifying dominant uncertainty sources. */
    int i;
    double uc2;
    if (!budget || !perc_out) return;
    uc2 = budget->combined_uncertainty * budget->combined_uncertainty;
    if (uc2 <= 0.0) {
        for (i = 0; i < budget->num_components; i++) perc_out[i] = 0.0;
        return;
    }
    for (i = 0; i < budget->num_components; i++) {
        double contrib = budget->components[i].uncertainty_contrib;
        perc_out[i] = 100.0 * contrib * contrib / uc2;
    }
}

double propagation_second_order_correction(measurement_model_fn f, void *ctx,
                                           const double x[], const double u[],
                                           int n) {
    /** GUM Sec 5.1.3 Note: second-order correction for non-linearity.
     *  Adds: delta_u^2 = sum_i 0.5 * fii^2 * ui^4 + sum_{i<j} fij^2 * ui^2 * uj^2
     *  Uses central difference approximation for Hessian. */
    double correction = 0.0;
    double f0, h_i, h_j;
    double *xp, *xm, *xpp, *xpm, *xmp, *xmm;
    int i, j, k;
    if (!f || !x || !u || n <= 0) return 0.0;
    f0 = f(x, n, ctx);

    /* Diagonal: 0.5 * f''_{ii}^2 * u_i^4 */
    for (i = 0; i < n; i++) {
        h_i = fmax(fabs(x[i]), 1.0) * 0.001;
        if (h_i < 1e-10) h_i = 1e-6;
        xp = (double*)malloc(n * sizeof(double));
        xm = (double*)malloc(n * sizeof(double));
        if (!xp || !xm) { free(xp); free(xm); continue; }
        for (j = 0; j < n; j++) { xp[j] = x[j]; xm[j] = x[j]; }
        xp[i] += 2.0 * h_i; xm[i] -= 2.0 * h_i;
        double fpp = f(xp, n, ctx); double fmm = f(xm, n, ctx);
        free(xp); free(xm);
        double hess_ii = (fpp - 2.0 * f0 + fmm) / (4.0 * h_i * h_i);
        correction += 0.5 * hess_ii * hess_ii * u[i] * u[i] * u[i] * u[i];
    }

    /* Off-diagonal: f''_{ij}^2 * u_i^2 * u_j^2 */
    for (i = 0; i < n; i++) {
        for (j = i + 1; j < n; j++) {
            h_i = fmax(fabs(x[i]), 1.0) * 0.001;
            h_j = fmax(fabs(x[j]), 1.0) * 0.001;
            if (h_i < 1e-10) h_i = 1e-6;
            if (h_j < 1e-10) h_j = 1e-6;
            xpp = (double*)malloc(n * sizeof(double));
            xpm = (double*)malloc(n * sizeof(double));
            xmp = (double*)malloc(n * sizeof(double));
            xmm = (double*)malloc(n * sizeof(double));
            if (!xpp || !xpm || !xmp || !xmm) {
                free(xpp); free(xpm); free(xmp); free(xmm); continue;
            }
            for (k = 0; k < n; k++) {
                xpp[k] = x[k]; xpm[k] = x[k];
                xmp[k] = x[k]; xmm[k] = x[k];
            }
            xpp[i] += h_i; xpp[j] += h_j;
            xpm[i] += h_i; xpm[j] -= h_j;
            xmp[i] -= h_i; xmp[j] += h_j;
            xmm[i] -= h_i; xmm[j] -= h_j;
            double fpp = f(xpp, n, ctx), fpm = f(xpm, n, ctx);
            double fmp = f(xmp, n, ctx), fmm = f(xmm, n, ctx);
            free(xpp); free(xpm); free(xmp); free(xmm);
            double hess_ij = (fpp - fpm - fmp + fmm) / (4.0 * h_i * h_j);
            correction += hess_ij * hess_ij * u[i] * u[i] * u[j] * u[j];
        }
    }
    return correction;
}

int propagation_is_linear_adequate(double u_linear, double u_monte_carlo,
                                   double tolerance) {
    /** GUM-S1 Sec 5.7.2: |u_lin - u_mc| / u_mc < tolerance => linear is adequate. */
    if (u_monte_carlo <= 0.0 && u_linear <= 0.0) return 1;
    if (u_monte_carlo <= 0.0) return 0;
    return (fabs(u_linear - u_monte_carlo) / u_monte_carlo < tolerance) ? 1 : 0;
}

void propagation_covariance_matrix(const double u[], const double corr[],
                                   int n, double cov_out[]) {
    /** Build covariance matrix: Sigma_ij = corr_ij * u_i * u_j.
     *  For independent inputs (corr=NULL): diagonal matrix diag(u_i^2). */
    int i, j;
    for (i = 0; i < n; i++) {
        cov_out[i * n + i] = u[i] * u[i];
        for (j = i + 1; j < n; j++) {
            double r = corr ? corr[i * n + j] : 0.0;
            double cij = r * u[i] * u[j];
            cov_out[i * n + j] = cij;
            cov_out[j * n + i] = cij;
        }
    }
}

/**
 * Compute the effective number of uncorrelated inputs.
 * If all ci*ui are equal, then contribution per input = 1/N of total.
 * n_eff = uc^2 / mean((ci*ui)^2)
 * Used for assessing whether a few inputs dominate.
 */
double propagation_effective_inputs(const double c[], const double u[], int n) {
    double sum_sq, mean_sq;
    int i;
    if (n <= 0) return 0.0;
    sum_sq = 0.0;
    for (i = 0; i < n; i++) {
        double t = c[i] * u[i]; sum_sq += t * t;
    }
    mean_sq = sum_sq / (double)n;
    return (mean_sq > 1e-30) ? (sum_sq / mean_sq) : 0.0;
}

/**
 * Maximum possible combined uncertainty from given component uncertainties.
 * Worst case (all ci = +/- 1, perfectly correlated, same sign):
 *   uc_max = sum_i |ui|
 */
double propagation_worst_case(const double u[], int n) {
    double sum;
    int i;
    sum = 0.0;
    for (i = 0; i < n; i++) sum += fabs(u[i]);
    return sum;
}

/**
 * Minimum possible combined uncertainty (uncorrelated, RSS formula).
 * uc_min = sqrt(sum_i u_i^2)
 */
double propagation_rss_minimum(const double u[], int n) {
    double sum_sq = 0.0;
    int i;
    for (i = 0; i < n; i++) sum_sq += u[i] * u[i];
    return sqrt(sum_sq);
}
