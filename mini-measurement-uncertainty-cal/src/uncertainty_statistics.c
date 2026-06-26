#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <float.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include "../include/uncertainty_statistics.h"

static int cmp_dbl(const void *a, const void *b) {
    double da = *(const double*)a, db = *(const double*)b;
    return (da < db) ? -1 : (da > db) ? 1 : 0;
}

static double normal_cdf(double z) {
    const double p = 0.2316419, b1 = 0.319381530, b2 = -0.356563782;
    const double b3 = 1.781477937, b4 = -1.821255978, b5 = 1.330274429;
    if (z < -8.0) return 0.0;
    if (z > 8.0) return 1.0;
    double t = 1.0 / (1.0 + p * fabs(z));
    double x = ((((b5*t + b4)*t + b3)*t + b2)*t + b1) * t;
    double phi = 1.0 - 0.5 * exp(-0.5*z*z) * 0.3989422804014327 * x;
    return (z < 0.0) ? 1.0 - phi : phi;
}

static double normal_quantile(double p) {
    /* Acklam's algorithm for the inverse normal CDF.
     * Peter J. Acklam, "An algorithm for computing the inverse normal
     * cumulative distribution function," 2004.
     * Relative error < 1.15e-9 in the entire range.
     *
     * Uses a rational approximation on two intervals:
     *   Lower: 0 < p < 0.02425
     *   Central: 0.02425 <= p <= 0.97575
     *   Upper: 0.97575 < p < 1.0
     */

    /* Coefficients for the central region numerator */
    const double a1 = -39.6968302866538;
    const double a2 =  220.9460984245205;
    const double a3 = -275.9285104469687;
    const double a4 =  138.3577518672690;
    const double a5 = -30.6647980661472;
    const double a6 =  2.5066282774592;

    /* Coefficients for the central region denominator */
    const double b1 = -54.4760987982241;
    const double b2 =  161.5858368580409;
    const double b3 = -155.6989798598866;
    const double b4 =  66.8013118877197;
    const double b5 = -13.2806815528857;

    /* Coefficients for the tail regions */
    const double c1 =  -0.00778489400243029;
    const double c2 =  -0.322396458041136;
    const double c3 =  -2.40075827716184;
    const double c4 =  -2.54973253934373;
    const double c5 =   4.37466414146497;
    const double c6 =   2.93816398269878;

    const double d1 =   0.00778469570904146;
    const double d2 =   0.322467129070040;
    const double d3 =   2.44513413714300;
    const double d4 =   3.75440866190742;

    /* Constants */
    const double p_low  = 0.02425;
    const double p_high = 1.0 - p_low;

    double q, r, val;

    if (p <= 0.0) return -1.0e10;
    if (p >= 1.0) return  1.0e10;

    if (p < p_low) {
        /* Lower tail region */
        q = sqrt(-2.0 * log(p));
        val = (((((c1*q + c2)*q + c3)*q + c4)*q + c5)*q + c6)
            / ((((d1*q + d2)*q + d3)*q + d4)*q + 1.0);
    } else if (p <= p_high) {
        /* Central region */
        q = p - 0.5;
        r = q * q;
        val = q * (((((a1*r + a2)*r + a3)*r + a4)*r + a5)*r + a6)
                / (((((b1*r + b2)*r + b3)*r + b4)*r + b5)*r + 1.0);
    } else {
        /* Upper tail region - use symmetry */
        q = sqrt(-2.0 * log(1.0 - p));
        val = -((((((c1*q + c2)*q + c3)*q + c4)*q + c5)*q + c6)
              / ((((d1*q + d2)*q + d3)*q + d4)*q + 1.0));
    }

    return val;
}
static double lngamma_stirling(double z) {
    double x = z;
    double lg = 0.5*log(2.0*M_PI) + (x-0.5)*log(x) - x;
    double invx = 1.0/x, invx2 = invx*invx;
    lg += invx*(1.0/12.0 + invx2*(-1.0/360.0 + invx2*(1.0/1260.0 - invx2/1680.0)));
    return lg;
}

static double student_t_pdf(double t, double nu) {
    double lg1 = lngamma_stirling((nu+1.0)/2.0);
    double lg2 = lngamma_stirling(nu/2.0);
    double lp = lg1 - lg2 - 0.5*log(nu*M_PI) - 0.5*(nu+1.0)*log(1.0+t*t/nu);
    return exp(lp);
}

static double incbeta_cf(double x, double a, double b) {
    const int MAXIT = 200;
    const double EPS = 3.0e-12, FPMIN = 1.0e-30;
    if (x < 0.0 || x > 1.0) return 0.0;
    if (x == 0.0 || x == 1.0) return x;
    double qab = a+b, qap = a+1.0, qam = a-1.0;
    double c = 1.0, d = 1.0 - qab*x/qap;
    if (fabs(d) < FPMIN) d = FPMIN;
    d = 1.0/d;
    double h = d;
    for (int m = 1; m <= MAXIT; m++) {
        double m2 = 2.0*m;
        double aa = m*(b-m)*x/((qam+m2)*(a+m2));
        d = 1.0 + aa*d; if (fabs(d) < FPMIN) d = FPMIN;
        c = 1.0 + aa/c; if (fabs(c) < FPMIN) c = FPMIN;
        d = 1.0/d; h *= d*c;
        aa = -(a+m)*(qab+m)*x/((a+m2)*(qap+m2));
        d = 1.0 + aa*d; if (fabs(d) < FPMIN) d = FPMIN;
        c = 1.0 + aa/c; if (fabs(c) < FPMIN) c = FPMIN;
        d = 1.0/d;
        double del = d*c; h *= del;
        if (fabs(del-1.0) < EPS) break;
    }
    return h;
}

static double student_t_cdf(double t, double nu) {
    if (nu <= 0.0) return 0.0;
    if (nu > 100.0) return normal_cdf(t);
    double x = nu/(nu + t*t);
    double ib = incbeta_cf(x, 0.5*nu, 0.5);
    return (t >= 0.0) ? (1.0 - 0.5*ib) : (0.5*ib);
}

static double student_t_quantile(double p, double nu) {
    if (nu <= 0.0) return normal_quantile(p);
    if (p <= 0.0) return -1.0e10;
    if (p >= 1.0) return 1.0e10;
    double t = normal_quantile(p);
    for (int i = 0; i < 30; i++) {
        double fv = student_t_cdf(t, nu) - p;
        if (fabs(fv) < 1e-12) break;
        double pdfv = student_t_pdf(t, nu);
        if (fabs(pdfv) < 1e-15) break;
        double dt = fv / pdfv;
        if (fabs(dt) > 5.0) dt = (dt > 0.0 ? 1.0 : -1.0) * 5.0;
        t -= dt;
    }
    return t;
}

double statistics_mean(const double data[], size_t n) {
    if (n == 0) return 0.0;
    double sum = 0.0, c = 0.0;
    for (size_t i = 0; i < n; i++) {
        double y = data[i] - c, t = sum + y;
        c = (t - sum) - y;
        sum = t;
    }
    return sum / (double)n;
}

double statistics_variance(const double data[], size_t n) {
    if (n < 2) return 0.0;
    double m = statistics_mean(data, n);
    double ss = 0.0, c = 0.0;
    for (size_t i = 0; i < n; i++) {
        double d = data[i] - m;
        double y = d*d - c, t = ss + y;
        c = (t - ss) - y;
        ss = t;
    }
    return ss / ((double)n - 1.0);
}

double statistics_stddev(const double data[], size_t n) {
    double v = statistics_variance(data, n);
    return (v > 0.0) ? sqrt(v) : 0.0;
}

double statistics_standard_error(const double data[], size_t n) {
    if (n < 2) return 0.0;
    return statistics_stddev(data, n) / sqrt((double)n);
}

void statistics_welford_update(double new_value, size_t *count,
                               double *mean, double *m2) {
    (*count)++;
    double delta = new_value - *mean;
    *mean += delta / (double)(*count);
    double delta2 = new_value - *mean;
    *m2 += delta * delta2;
}

double statistics_skewness(const double data[], size_t n) {
    if (n < 3) return 0.0;
    double m = statistics_mean(data, n);
    double m2 = 0.0, m3 = 0.0;
    for (size_t i = 0; i < n; i++) {
        double d = data[i] - m, d2 = d*d;
        m2 += d2; m3 += d2*d;
    }
    m2 /= (double)n; m3 /= (double)n;
    if (m2 < DBL_MIN) return 0.0;
    double s3 = pow(sqrt(m2), 3.0);
    if (s3 < DBL_MIN) return 0.0;
    return (sqrt((double)(n*(n-1)))/(double)(n-2)) * (m3/s3);
}

double statistics_kurtosis(const double data[], size_t n) {
    if (n < 4) return 0.0;
    double m = statistics_mean(data, n);
    double m2 = 0.0, m4 = 0.0;
    for (size_t i = 0; i < n; i++) {
        double d = data[i] - m, d2 = d*d;
        m2 += d2; m4 += d2*d2;
    }
    m2 /= (double)n; m4 /= (double)n;
    if (m2 < DBL_MIN) return 0.0;
    double g2 = m4/(m2*m2) - 3.0;
    return ((double)(n-1)/((double)(n-2)*(double)(n-3))) * ((double)(n+1)*g2 + 6.0);
}

double statistics_t_critical(double alpha, double nu) {
    if (nu <= 0.0) return normal_quantile(1.0 - alpha/2.0);
    if (alpha <= 0.0 || alpha >= 1.0) return 0.0;
    return student_t_quantile(1.0 - alpha/2.0, nu);
}

double statistics_t95_lookup(int nu) {
    extern const double T_CRITICAL_95[];
    extern const int T_CRITICAL_MAX_DOF;
    if (nu <= 0) return 0.0;
    if (nu <= T_CRITICAL_MAX_DOF) return T_CRITICAL_95[nu-1];
    return 1.960;
}

double statistics_chi2_critical(double alpha, double nu) {
    if (nu < 1.0) nu = 1.0;
    if (alpha <= 0.0 || alpha >= 1.0) return 0.0;
    double z = normal_quantile(1.0 - alpha);
    double t = 1.0 - 2.0/(9.0*nu) + z*sqrt(2.0/(9.0*nu));
    if (nu < 30.0) t -= (2.0/(3.0*nu))*(z*z - 1.0);
    double c2 = nu * t*t*t;
    return (c2 < 0.0) ? 0.0 : c2;
}

double statistics_allan_variance(const double data[], size_t n, size_t tau) {
    if (n < 2*tau + 1 || tau == 0) return 0.0;
    size_t np = n - 2*tau;
    if (np < 1) return 0.0;
    double sum = 0.0;
    for (size_t k = 0; k < np; k++) {
        double a1 = 0.0, a2 = 0.0;
        for (size_t j = 0; j < tau; j++) {
            a1 += data[k+j];
            a2 += data[k+tau+j];
        }
        a1 /= (double)tau; a2 /= (double)tau;
        double d = a2 - a1;
        sum += d*d;
    }
    return sum / (2.0*(double)np);
}

double statistics_allan_deviation(const double data[], size_t n, size_t tau) {
    double av = statistics_allan_variance(data, n, tau);
    return (av > 0.0) ? sqrt(av) : 0.0;
}

double statistics_shapiro_wilk_w(const double data[], size_t n) {
    if (n < 3 || n > 5000) return 1.0;
    double *srt = (double*)malloc(n*sizeof(double));
    if (!srt) return -1.0;
    memcpy(srt, data, n*sizeof(double));
    qsort(srt, n, sizeof(double), cmp_dbl);
    double xb = statistics_mean(data, n), ss = 0.0;
    for (size_t i = 0; i < n; i++) {
        double d = data[i] - xb; ss += d*d;
    }
    if (ss < DBL_MIN) { free(srt); return 1.0; }
    double *mv = (double*)malloc(n*sizeof(double));
    if (!mv) { free(srt); return -1.0; }
    double sa2 = 0.0;
    for (size_t i = 0; i < n; i++) {
        double p = ((double)i + 0.625) / ((double)n + 0.25);
        mv[i] = normal_quantile(p);
        sa2 += mv[i]*mv[i];
    }
    double nm = sqrt(sa2);
    if (nm < DBL_MIN) { free(mv); free(srt); return 1.0; }
    double num = 0.0;
    for (size_t i = 0; i < n; i++) num += (mv[i]/nm)*srt[i];
    num *= num;
    free(mv); free(srt);
    return num/ss;
}

double statistics_dixon_q(const double data[], size_t n, int suspect) {
    if (n < 3) return 0.0;
    double *srt = (double*)malloc(n*sizeof(double));
    if (!srt) return -1.0;
    memcpy(srt, data, n*sizeof(double));
    qsort(srt, n, sizeof(double), cmp_dbl);
    double rng = srt[n-1] - srt[0];
    if (rng < DBL_MIN) { free(srt); return 0.0; }
    size_t idx;
    if (suspect >= 0 && (size_t)suspect < n) {
        double sv = data[suspect];
        if (sv <= srt[0]) idx = 0;
        else if (sv >= srt[n-1]) idx = n-1;
        else { free(srt); return 0.0; }
    } else {
        double gl = srt[1]-srt[0], gh = srt[n-1]-srt[n-2];
        idx = (gl >= gh) ? 0 : (n-1);
    }
    double gap = (idx == 0) ? (srt[1]-srt[0]) : (srt[n-1]-srt[n-2]);
    double q = gap/rng;
    free(srt);
    return (q > 1.0) ? 1.0 : q;
}

double statistics_correlation(const double x[], const double y[], size_t n) {
    if (n < 2) return 0.0;
    double xb = statistics_mean(x,n), yb = statistics_mean(y,n);
    double sxx=0.0, syy=0.0, sxy=0.0;
    for (size_t i = 0; i < n; i++) {
        double dx = x[i]-xb, dy = y[i]-yb;
        sxx += dx*dx; syy += dy*dy; sxy += dx*dy;
    }
    if (sxx < DBL_MIN || syy < DBL_MIN) return 0.0;
    double dn = sqrt(sxx*syy);
    return (dn < DBL_MIN) ? 0.0 : sxy/dn;
}

double statistics_covariance(const double x[], const double y[], size_t n) {
    if (n < 2) return 0.0;
    double xb = statistics_mean(x,n), yb = statistics_mean(y,n);
    double s = 0.0;
    for (size_t i = 0; i < n; i++) s += (x[i]-xb)*(y[i]-yb);
    return s/((double)n - 1.0);
}

double statistics_min(const double data[], size_t n) {
    if (n == 0) return 0.0;
    double m = data[0];
    for (size_t i = 1; i < n; i++)
        if (data[i] < m) m = data[i];
    return m;
}

double statistics_max(const double data[], size_t n) {
    if (n == 0) return 0.0;
    double m = data[0];
    for (size_t i = 1; i < n; i++)
        if (data[i] > m) m = data[i];
    return m;
}

double statistics_median(double data[], size_t n) {
    if (n == 0) return 0.0;
    if (n == 1) return data[0];
    qsort(data, n, sizeof(double), cmp_dbl);
    return (n%2==1) ? data[n/2] : 0.5*(data[n/2-1]+data[n/2]);
}

double statistics_iqr(double data[], size_t n) {
    if (n < 4) return 0.0;
    qsort(data, n, sizeof(double), cmp_dbl);
    size_t q1 = (size_t)(0.25*(double)(n+3))-1;
    size_t q3 = (size_t)(0.75*(double)(n+1))-1;
    if (q1 >= n) q1 = n-1;
    if (q3 >= n) q3 = n-1;
    return data[q3] - data[q1];
}

/* ======== Extended Statistical Functions ======== */

/**
 * Root Mean Square (RMS).
 * RMS = sqrt( (1/n) * sum x_i^2 )
 * Used for AC measurements, vibration analysis, signal power.
 */
double statistics_rms(const double data[], size_t n) {
    double sum_sq = 0.0;
    size_t i;
    if (n == 0) return 0.0;
    for (i = 0; i < n; i++) sum_sq += data[i] * data[i];
    return sqrt(sum_sq / (double)n);
}

/**
 * Coefficient of Variation (relative standard deviation).
 * CV = s / |mean| * 100%
 * Dimensionless measure of dispersion relative to mean.
 * CV < 1%: excellent measurement repeatability.
 * CV > 10%: poor repeatability, consider increasing sample size.
 */
double statistics_cv(const double data[], size_t n) {
    double mn, sd;
    if (n < 2) return 0.0;
    mn = statistics_mean(data, n);
    if (fabs(mn) < DBL_MIN) return 0.0;
    sd = statistics_stddev(data, n);
    return 100.0 * sd / fabs(mn);
}

/**
 * Standard error of the standard deviation.
 * SE(s) = s / sqrt(2*(n-1))
 * Useful for assessing the precision of Type A uncertainty estimate.
 */
double statistics_stddev_uncertainty(const double data[], size_t n) {
    if (n < 2) return 0.0;
    double s = statistics_stddev(data, n);
    return s / sqrt(2.0 * ((double)n - 1.0));
}

/**
 * Confidence interval for the mean (normal distribution, known variance).
 * CI = mean +/- z_{alpha/2} * sigma / sqrt(n)
 *
 * @param data      Observations
 * @param n         Number of observations
 * @param alpha     Significance level (e.g., 0.05 for 95% CI)
 * @param low       [out] Lower bound
 * @param high      [out] Upper bound
 */
void statistics_mean_confidence_interval(const double data[], size_t n,
                                         double alpha, double *low, double *high) {
    double mn, se, z;
    if (n < 2 || !low || !high) return;
    mn = statistics_mean(data, n);
    se = statistics_standard_error(data, n);
    z = statistics_t_critical(alpha, (double)(n - 1));
    *low = mn - z * se;
    *high = mn + z * se;
}

/**
 * Pooled mean from multiple groups (weighted by sample size).
 * xbar_pooled = sum_j n_j * xbar_j / sum_j n_j
 */
double statistics_pooled_mean(const double means[], const int sizes[], int num_groups) {
    double sum = 0.0, total_n = 0.0;
    int j;
    for (j = 0; j < num_groups; j++) {
        sum += (double)sizes[j] * means[j];
        total_n += (double)sizes[j];
    }
    return (total_n > 0.0) ? (sum / total_n) : 0.0;
}

/**
 * Simple linear regression: y = b0 + b1 * x via OLS.
 * Stores results in b0_out, b1_out, r2_out.
 * Returns 0 on success.
 */
int statistics_linear_regression(const double x[], const double y[], size_t n,
                                 double *b0_out, double *b1_out, double *r2_out) {
    double xbar, ybar, sxx, sxy, syy, b1, b0, r2_num, r2_den;
    size_t i;
    if (n < 3 || !b0_out || !b1_out || !r2_out) return -1;
    xbar = statistics_mean(x, n);
    ybar = statistics_mean(y, n);
    sxx = 0.0; sxy = 0.0; syy = 0.0;
    r2_num = 0.0; r2_den = 0.0;
    for (i = 0; i < n; i++) {
        double dx = x[i] - xbar, dy = y[i] - ybar;
        sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
    }
    if (sxx < DBL_MIN) return -1;
    b1 = sxy / sxx;
    b0 = ybar - b1 * xbar;
    *b0_out = b0;
    *b1_out = b1;
    for (i = 0; i < n; i++) {
        double yp = b0 + b1 * x[i];
        r2_num += (yp - ybar) * (yp - ybar);
        r2_den += (y[i] - ybar) * (y[i] - ybar);
    }
    *r2_out = (r2_den > DBL_MIN) ? (r2_num / r2_den) : 0.0;
    return 0;
}

/**
 * Normal probability plot correlation coefficient (Filliben 1975).
 * Compares ordered data against expected normal order statistics.
 * Values close to 1.0 indicate normality.
 * This is an alternative to Shapiro-Wilk for larger samples.
 */
double statistics_filliben_r(const double data[], size_t n) {
    double *sorted, *expected;
    double r_num, r_den1, r_den2, mn_data, mn_exp;
    size_t i;
    if (n < 5 || n > 5000) return 0.0;
    sorted = (double*)malloc(n * sizeof(double));
    expected = (double*)malloc(n * sizeof(double));
    if (!sorted || !expected) { free(sorted); free(expected); return -1.0; }
    memcpy(sorted, data, n * sizeof(double));
    qsort(sorted, n, sizeof(double), cmp_dbl);
    for (i = 0; i < n; i++) {
        double p = ((double)(i + 1) - 0.3175) / ((double)n + 0.365);
        /* Filliben plotting position for the median order statistic */
        expected[i] = normal_quantile(p);
    }
    mn_data = statistics_mean(sorted, n);
    mn_exp = statistics_mean(expected, n);
    r_num = 0.0; r_den1 = 0.0; r_den2 = 0.0;
    for (i = 0; i < n; i++) {
        double dd = sorted[i] - mn_data;
        double de = expected[i] - mn_exp;
        r_num += dd * de;
        r_den1 += dd * dd;
        r_den2 += de * de;
    }
    free(sorted); free(expected);
    return (r_den1 > DBL_MIN && r_den2 > DBL_MIN)
           ? (r_num / sqrt(r_den1 * r_den2)) : 0.0;
}
