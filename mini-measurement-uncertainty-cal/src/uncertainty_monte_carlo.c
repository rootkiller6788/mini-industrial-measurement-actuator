/**
 * uncertainty_monte_carlo.c - Monte Carlo Uncertainty Evaluation (JCGM 101:2008)
 */
#define _USE_MATH_DEFINES
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "../include/uncertainty_monte_carlo.h"
#include "../include/uncertainty_statistics.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int cmp_dbl_asc(const void *a, const void *b) {
    double da = *(const double*)a, db = *(const double*)b;
    return (da < db) ? -1 : (da > db) ? 1 : 0;
}

double mc_rand_uniform(unsigned int *seed) {
    *seed = (1664525u * (*seed) + 1013904223u);
    return (double)(*seed) / 4294967296.0;
}

double mc_rand_normal(unsigned int *seed) {
    double u1 = mc_rand_uniform(seed);
    double u2 = mc_rand_uniform(seed);
    if (u1 < 1e-30) u1 = 1e-30;
    double r = sqrt(-2.0 * log(u1));
    return r * cos(2.0 * M_PI * u2);
}

double mc_rand_from_uniform(unsigned int *seed, double center, double half_width) {
    double u = mc_rand_uniform(seed);
    return center + (2.0 * u - 1.0) * half_width;
}

double mc_rand_from_triangular(unsigned int *seed, double center, double half_width) {
    double u1 = mc_rand_uniform(seed);
    double u2 = mc_rand_uniform(seed);
    return center + (u1 - u2) * half_width;
}

double mc_rand_from_ushaped(unsigned int *seed, double center, double half_width) {
    double u = mc_rand_uniform(seed);
    return center + half_width * sin(M_PI * (u - 0.5));
}

double mc_rand_from_student_t(unsigned int *seed, double nu) {
    double z, chisq;
    int i;
    if (nu <= 0.0 || nu > 100.0) return mc_rand_normal(seed);
    z = mc_rand_normal(seed);
    chisq = 0.0;
    for (i = 0; i < (int)nu; i++) {
        double v = mc_rand_normal(seed);
        chisq += v * v;
    }
    return z / sqrt(chisq / nu);
}

int mc_evaluate(const monte_carlo_config_t *config, mc_model_fn model,
                const uncertainty_budget_t *budget,
                monte_carlo_result_t *result) {
    unsigned int seed;
    double *samples, sum, sum_sq, mean_val, var_val;
    double x_input[64];
    int M, i, j, idx_low, idx_high;
    int n_comp;

    if (!config || !model || !budget || !result) return -1;
    M = config->num_trials;
    if (M < 1000) return -1;
    n_comp = budget->num_components;
    if (n_comp == 0) return -1;

    seed = (unsigned int)config->random_seed;
    samples = (double*)malloc(M * sizeof(double));
    if (!samples) return -1;

    sum = 0.0; sum_sq = 0.0;
    for (i = 0; i < M; i++) {
        for (j = 0; j < n_comp; j++) {
            const uncertainty_component_t *c = &budget->components[j];
            double val;
            switch (c->distribution) {
            case DISTRIBUTION_NORMAL:
                val = c->estimate + c->standard_uncertainty * mc_rand_normal(&seed);
                break;
            case DISTRIBUTION_UNIFORM:
                val = mc_rand_from_uniform(&seed, c->estimate, c->half_width);
                break;
            case DISTRIBUTION_TRIANGULAR:
                val = mc_rand_from_triangular(&seed, c->estimate, c->half_width);
                break;
            case DISTRIBUTION_U_SHAPED:
                val = mc_rand_from_ushaped(&seed, c->estimate, c->half_width);
                break;
            case DISTRIBUTION_STUDENT_T:
                val = c->estimate + c->standard_uncertainty
                      * mc_rand_from_student_t(&seed, (double)c->degrees_of_freedom);
                break;
            default:
                val = c->estimate + c->standard_uncertainty * mc_rand_normal(&seed);
            }
            x_input[j] = val;
        }
        double y = model(x_input, n_comp);
        samples[i] = y;
        sum += y;
        sum_sq += y * y;
    }

    mean_val = sum / (double)M;
    var_val = (sum_sq - sum * sum / (double)M) / ((double)M - 1.0);
    if (var_val < 0.0) var_val = 0.0;

    result->estimate = mean_val;
    result->standard_uncertainty = sqrt(var_val);
    result->num_trials = M;

    qsort(samples, M, sizeof(double), cmp_dbl_asc);
    double alpha = 1.0 - config->coverage_prob;
    idx_low = (int)(alpha / 2.0 * (double)M);
    idx_high = (int)((1.0 - alpha / 2.0) * (double)M);
    if (idx_low < 0) idx_low = 0;
    if (idx_high >= M) idx_high = M - 1;
    result->low_endpoint = samples[idx_low];
    result->high_endpoint = samples[idx_high];
    result->coverage_prob = config->coverage_prob;

    double m2 = 0.0, m3 = 0.0, m4 = 0.0;
    for (i = 0; i < M; i++) {
        double d = samples[i] - mean_val;
        double d2 = d * d;
        m2 += d2; m3 += d2 * d; m4 += d2 * d2;
    }
    m2 /= (double)M; m3 /= (double)M; m4 /= (double)M;
    double s = sqrt(m2);
    result->skewness = (s > 1e-30) ? (m3 / (s * s * s)) : 0.0;
    result->kurtosis = (m2 > 1e-30) ? (m4 / (m2 * m2) - 3.0) : 0.0;

    free(samples);
    return 0;
}


int mc_adaptive_evaluate(const monte_carlo_config_t *config, mc_model_fn model,
                         const uncertainty_budget_t *budget,
                         monte_carlo_result_t *result, int max_iterations) {
    monte_carlo_config_t ad_cfg;
    monte_carlo_result_t prev;
    int iter;
    double base_M;

    if (!config || !result) return -1;

    base_M = (double)fmax(10000, (int)(100.0 / (1.0 - config->coverage_prob)));
    ad_cfg = *config;
    ad_cfg.num_trials = (int)base_M;
    ad_cfg.adaptive_enabled = 0;

    for (iter = 0; iter < max_iterations; iter++) {
        if (mc_evaluate(&ad_cfg, model, budget, result) != 0)
            return -1;
        if (iter == 0) {
            prev = *result;
            if ((double)ad_cfg.num_trials >= 1e7) break;
            ad_cfg.num_trials *= 2;
            continue;
        }

        double d_low = fabs(result->low_endpoint - prev.low_endpoint);
        double d_high = fabs(result->high_endpoint - prev.high_endpoint);
        double d_u = fabs(result->standard_uncertainty - prev.standard_uncertainty);

        if (d_low < config->tolerance * fabs(result->low_endpoint) + 1e-15
            && d_high < config->tolerance * fabs(result->high_endpoint) + 1e-15
            && d_u < config->tolerance * result->standard_uncertainty + 1e-15) {
            break;
        }

        prev = *result;
        if ((double)ad_cfg.num_trials >= 1e7) break;
        ad_cfg.num_trials *= 2;
    }

    result->num_trials = ad_cfg.num_trials;
    return (iter < max_iterations) ? 0 : -1;
}

void mc_shortest_coverage_interval(const double sorted_samples[], int M,
                                   double coverage_prob,
                                   double *low, double *high) {
    int n_cover, r, best_r;
    double best_width, width;
    if (!sorted_samples || !low || !high || M < 10) return;
    n_cover = (int)(coverage_prob * (double)M);
    if (n_cover < 2) n_cover = 2;
    if (n_cover >= M) n_cover = M - 1;
    best_r = 0;
    best_width = sorted_samples[n_cover - 1] - sorted_samples[0];
    for (r = 1; r + n_cover <= M; r++) {
        width = sorted_samples[r + n_cover - 1] - sorted_samples[r];
        if (width < best_width) {
            best_width = width;
            best_r = r;
        }
    }
    *low = sorted_samples[best_r];
    *high = sorted_samples[best_r + n_cover - 1];
}
