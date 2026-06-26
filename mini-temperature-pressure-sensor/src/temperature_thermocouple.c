/**
 * @file temperature_thermocouple.c
 * @brief Thermocouple ITS-90 conversion, EMF/temperature polynomials,
 *        cold junction compensation, and type suitability analysis.
 * Knowledge: L1-L5, IEC 60584, NIST Monograph 175.
 */

#include "temperature_thermocouple.h"
#include <math.h>

/* Horner polynomial evaluation: P(x) = c[n] + x*(c[n-1] + x*(...)) */
static double horner(const double *c, int n, double x)
{
    double r = c[n];
    for (int i = n-1; i >= 0; i--) r = r*x + c[i];
    return r;
}

static int find_range(const tc_its90_range_t *r, int n, double val)
{
    for (int i = 0; i < n; i++)
        if (val >= r[i].t_min && val <= r[i].t_max) return i;
    return -1;
}

/* ================================================================
 * ITS-90 Coefficient Data (NIST Monograph 175 / IEC 60584)
 * EMF in microvolts, Temperature in degrees Celsius.
 * ================================================================ */

/* Type K forward: -270..0, 0..1372 deg C */
static const double k_fwd_lo[] = {0.0, 3.9450128025e1, 2.3622373598e-2, -3.2858906784e-4,
    -4.9904828777e-6, -6.7509059173e-8, -5.7410327428e-10, -3.1088872894e-12,
    -1.0451609365e-14, -1.9889266878e-17, -1.6322697486e-20};
static const double k_fwd_hi[] = {-1.7600413686e1, 3.8921204975e1, 1.8558770032e-2,
    -9.9457592874e-5, 3.1840945719e-7, -5.6072844889e-10, 5.6075059059e-13,
    -3.2020720003e-16, 9.7151147152e-20, -1.2104721275e-23};
/* Type K inverse (T from EMF): -5.891..0, 0..20.644, 20.644..54.886 mV */
static const double k_inv_lo[] = {0.0, 2.5173462e-2, -1.1662878e-6, -1.0833638e-9,
    -8.9773540e-13, -3.7342377e-16, -8.6632643e-20, -1.0450598e-23, -5.1920577e-28};
static const double k_inv_md[] = {0.0, 2.508355e-2, 7.860106e-8, -2.503131e-10,
    8.315270e-14, -1.228034e-17, 9.804036e-22, -4.413030e-26, 1.057734e-30, -1.052755e-35};
static const double k_inv_hi[] = {-1.318058e2, 4.830222e-2, -1.646031e-6, 5.464731e-11,
    -9.650715e-16, 8.802193e-21, -3.110810e-26};

/* Type J forward: -210..760, 760..1200 */
static const double j_fwd_lo[] = {0.0, 5.0381187815e1, 3.0475836930e-2, -8.5681065720e-5,
    1.3228195295e-7, -1.7052958337e-10, 2.0948090697e-13, -1.2538395336e-16, 1.5631725697e-20};
static const double j_fwd_hi[] = {2.9645625681e2, -1.4976127786, 3.1787103924e-3,
    -3.1847686701e-6, 1.5720819004e-9, -3.0691369056e-13};
static const double j_inv_lo[] = {0.0, 1.9528268e-2, -1.2286185e-6, -1.0752178e-9,
    -5.9086933e-13, -1.7256713e-16, -2.8131513e-20, -2.3963370e-24, -8.3823321e-29};
static const double j_inv_md[] = {0.0, 1.978425e-2, -2.001204e-7, 1.036969e-11,
    -2.549687e-16, 3.585153e-21, -5.344285e-26, 5.099890e-31};
static const double j_inv_hi[] = {-3.11358187e3, 3.00543684e-1, -9.94773230e-6,
    1.70276630e-10, -1.43033468e-15, 4.73886084e-21};

/* Type T forward: -270..0, 0..400 */
static const double t_fwd_lo[] = {0.0, 3.8748106364e1, 4.4194434347e-2, 1.1844323105e-4,
    2.0032973554e-5, 9.0138019559e-7, 2.2651156593e-8, 3.6071154205e-10,
    3.8493939883e-12, 2.8213521925e-14, 1.4251594779e-16, 4.8768662286e-19,
    1.0795539270e-21, 1.3945027062e-24, 7.9795153927e-28};
static const double t_fwd_hi[] = {0.0, 3.8748106364e1, 3.3292227880e-2, 2.0618243404e-4,
    -2.1882256846e-6, 1.0996880928e-8, -3.0815758772e-11, 4.5479135290e-14, -2.7512901673e-17};
static const double t_inv_lo[] = {0.0, 2.5949192e-2, -2.1316967e-7, 7.9018692e-10,
    4.2527777e-13, 1.3304473e-16, 2.0241446e-20, 1.2668171e-24};
static const double t_inv_hi[] = {0.0, 2.592800e-2, -7.602961e-7, 4.637791e-11,
    -2.165394e-15, 6.048144e-20, -7.293422e-25};

/* Type E forward: -270..0, 0..1000 */
static const double e_fwd_lo[] = {0.0, 5.8665508708e1, 4.5410977124e-2, -7.7998048686e-4,
    -2.5800160843e-5, -5.9452583057e-7, -9.3214058667e-9, -1.0287605534e-10,
    -8.0370123621e-13, -4.3979497391e-15, -1.6414776355e-17, -3.9673619516e-20,
    -5.5827328721e-23, -3.4657842013e-26};
static const double e_fwd_hi[] = {0.0, 5.8665508708e1, 4.5032275582e-2, 2.8908407212e-5,
    -3.3056896652e-7, 6.5024403270e-10, -1.9197495504e-13, -1.2536600497e-15,
    2.1489217569e-18, -1.4388041782e-21, 3.5960899481e-25};
static const double e_inv_lo[] = {0.0, 1.6977288e-2, -4.3514970e-7, -1.5859697e-10,
    -9.2502871e-14, -2.6084314e-17, -4.1360199e-21, -3.4034030e-25, -1.1564890e-29};
static const double e_inv_hi[] = {0.0, 1.705703e-2, -2.330176e-7, 6.543558e-12,
    -7.356275e-17, -1.789600e-21, 8.403616e-26, -1.373588e-30, 1.062982e-35, -3.244709e-41};

/* Type N forward: -270..0, 0..1300 */
static const double n_fwd_lo[] = {0.0, 2.6159105962e1, 1.0957484228e-2, -9.3841111554e-5,
    -4.6412039759e-8, -2.6303357716e-9, -2.2653438003e-11, -7.6089300791e-14, -9.3419667835e-17};
static const double n_fwd_hi[] = {0.0, 2.5929394601e1, 1.5710141880e-2, 4.3825627237e-5,
    -2.5261169794e-7, 6.4311819339e-10, -1.0063471519e-12, 9.9745338992e-16,
    -6.0863245607e-19, 2.0849229339e-22, -3.0682196151e-26};
static const double n_inv_lo[] = {0.0, 3.8436847e-2, 1.1010485e-5, 5.2229312e-9,
    7.2060525e-12, 5.8488586e-15, 2.7754916e-18, 7.7075166e-22, 1.1582665e-25, 7.3138868e-30};
static const double n_inv_md[] = {0.0, 3.868960e-2, -1.082670e-6, 4.702050e-11,
    -2.121690e-16, -1.172720e-19, 5.392800e-24, -7.981560e-29};
static const double n_inv_hi[] = {1.972485e1, 3.300943e-2, -3.915159e-7, 9.855391e-12,
    -1.274371e-16, 7.767022e-22};

/* Type R forward: -50..1064.18, 1064.18..1664.5, 1664.5..1768.1 */
static const double r_fwd_lo[] = {0.0, 5.28961729765, 1.39166589782e-2, -2.38855693017e-5,
    3.56916001063e-8, -4.62347666298e-11, 5.00777441034e-14, -3.73105886191e-17,
    1.57716482367e-20, -2.81038625251e-24};
static const double r_fwd_md[] = {2.95157925316e3, -2.52061251332, 1.59564501865e-2,
    -7.64085947576e-6, 2.05305291024e-9, -2.93336789436e-13};
static const double r_fwd_hi[] = {1.52232118209e5, -2.68819888545e2, 1.71280280471e-1,
    -3.45895706453e-5, -9.34633971046e-12};
static const double r_inv_lo[] = {0.0, 1.8891380e-1, -9.3835290e-5, 1.3068619e-7,
    -2.2703580e-10, 3.5145659e-13, -3.8953900e-16, 2.8239471e-19, -1.2607281e-22,
    3.1353611e-26, -3.3187769e-30};
static const double r_inv_md[] = {1.334584505e1, 1.472644573e-1, -1.844024844e-5,
    4.031129726e-9, -6.249428360e-13, 6.468412046e-17, -4.458750426e-21,
    1.994710149e-25, -5.313401790e-30, 6.481976217e-35};
static const double r_inv_hi[] = {-8.199599416e1, 1.553962042e-1, -8.342197663e-6,
    4.279433549e-10, -1.191577910e-14, 1.492290091e-19};

/* Type S forward: -50..1064.18, 1064.18..1664.5, 1664.5..1768.1 */
static const double s_fwd_lo[] = {0.0, 5.40313308631, 1.25934289740e-2, -2.32477968689e-5,
    3.22028823036e-8, -3.31465196389e-11, 2.55744251786e-14, -1.25068871393e-17, 2.71443176145e-21};
static const double s_fwd_md[] = {1.32900444085e3, 3.34509311344, 6.54805192818e-3,
    -1.64856259209e-6, 1.29989605174e-12};
static const double s_fwd_hi[] = {1.46628232619e5, -2.58230512139e2, 1.63693574665e-1,
    -3.30439046987e-5, -9.43223690612e-12};
static const double s_inv_lo[] = {0.0, 1.84949460e-1, -8.00504062e-5, 1.02237430e-7,
    -1.52248592e-10, 1.88821343e-13, -1.59085941e-16, 8.23027880e-20, -2.34181944e-23, 2.79786260e-27};
static const double s_inv_md[] = {1.291507177e1, 1.466298863e-1, -1.534713402e-5,
    3.145945973e-9, -4.163257839e-13, 3.187963771e-17, -1.291637500e-21,
    2.183475087e-26, -1.447379511e-31, 8.211272125e-36};
static const double s_inv_hi[] = {-8.087801117e1, 1.621573104e-1, -8.536869453e-6,
    4.719686976e-10, -1.441693666e-14, 2.081618890e-19};

/* Type B forward: 0..630.615, 630.615..1820 */
static const double b_fwd_lo[] = {0.0, -2.4650818346e-1, 5.9040421171e-3, -1.3257931636e-6,
    1.5668291901e-9, -1.6944529240e-12, 6.2990347094e-16};
static const double b_fwd_hi[] = {-3.8938168621e3, 2.8571747470e1, -8.4885104785e-2,
    1.5785280164e-4, -1.6835344864e-7, 1.1109794013e-10, -4.4515431033e-14,
    9.8975640821e-18, -9.3791330289e-22};
static const double b_inv_lo[] = {9.8423321e1, 6.9971500e2, -8.4765304e2, 1.0052644e3,
    -8.3345952e2, 4.5508542e2, -1.5523037e2, 2.9886750e1, -2.4742860e0};
static const double b_inv_hi[] = {2.1315071e2, 2.8510504e2, -5.2742887e1, 9.9160804,
    -1.2965303, 1.1195870e-1, -6.0625199e-3, 1.8661696e-4, -2.4878585e-6};

/* ─── TC descriptor structure ─── */
typedef struct {
    temp_sensor_type_t type; const char *name;
    double t_min, t_max;
    const double *fwd[3]; int fwd_ord[3]; double fwd_tmin[3], fwd_tmax[3];
    double fwd_exp[3][3];  /* a0,a1,a2 exponential terms per range */
    int fwd_has_exp[3];
    int fwd_cnt;
    const double *inv[3]; int inv_ord[3]; double inv_emin[3], inv_emax[3];
    int inv_cnt;
} tc_desc_t;

static tc_desc_t tc_desc[] = {
    {TEMP_SENSOR_TC_TYPE_K,"K",-270.0,1372.0,
     {k_fwd_lo,k_fwd_hi,NULL},{10,9,0},{-270.0,0.0,0},{0.0,1372.0,0},
     {{0,0,0},{1.185976e2,-1.183432e-4,126.9686},{0,0,0}},{0,1,0},2,
     {k_inv_lo,k_inv_md,k_inv_hi},{8,9,6},{-5891.0,0.0,20644.0},{0.0,20644.0,54886.0},3},
    {TEMP_SENSOR_TC_TYPE_J,"J",-210.0,1200.0,
     {j_fwd_lo,j_fwd_hi,NULL},{8,5,0},{-210.0,760.0,0},{760.0,1200.0,0},
     {{0}},{0,0,0},2,
     {j_inv_lo,j_inv_md,j_inv_hi},{8,7,5},{-8095.0,0.0,42919.0},{0.0,42919.0,69553.0},3},
    {TEMP_SENSOR_TC_TYPE_T,"T",-270.0,400.0,
     {t_fwd_lo,t_fwd_hi,NULL},{14,8,0},{-270.0,0.0,0},{0.0,400.0,0},
     {{0}},{0,0,0},2,
     {t_inv_lo,t_inv_hi,NULL},{7,6,0},{-5629.0,0.0,0},{0.0,20872.0,0},2},
    {TEMP_SENSOR_TC_TYPE_E,"E",-270.0,1000.0,
     {e_fwd_lo,e_fwd_hi,NULL},{13,10,0},{-270.0,0.0,0},{0.0,1000.0,0},
     {{0}},{0,0,0},2,
     {e_inv_lo,e_inv_hi,NULL},{8,9,0},{-8826.0,0.0,0},{0.0,76373.0,0},2},
    {TEMP_SENSOR_TC_TYPE_N,"N",-270.0,1300.0,
     {n_fwd_lo,n_fwd_hi,NULL},{8,10,0},{-270.0,0.0,0},{0.0,1300.0,0},
     {{0}},{0,0,0},2,
     {n_inv_lo,n_inv_md,n_inv_hi},{9,7,5},{-3997.0,0.0,36348.0},{0.0,36348.0,47400.0},3},
    {TEMP_SENSOR_TC_TYPE_R,"R",-50.0,1768.1,
     {r_fwd_lo,r_fwd_md,r_fwd_hi},{9,5,4},{-50.0,1064.18,1664.5},{1064.18,1664.5,1768.1},
     {{0}},{0,0,0},3,
     {r_inv_lo,r_inv_md,r_inv_hi},{10,9,5},{-226.0,11363.0,19739.0},{11363.0,19739.0,21103.0},3},
    {TEMP_SENSOR_TC_TYPE_S,"S",-50.0,1768.1,
     {s_fwd_lo,s_fwd_md,s_fwd_hi},{8,4,4},{-50.0,1064.18,1664.5},{1064.18,1664.5,1768.1},
     {{0}},{0,0,0},3,
     {s_inv_lo,s_inv_md,s_inv_hi},{9,9,5},{-236.0,10332.0,17536.0},{10332.0,17536.0,18694.0},3},
    {TEMP_SENSOR_TC_TYPE_B,"B",0.0,1820.0,
     {b_fwd_lo,b_fwd_hi,NULL},{6,8,0},{0.0,630.615,0},{630.615,1820.0,0},
     {{0}},{0,0,0},2,
     {b_inv_lo,b_inv_hi,NULL},{8,8,0},{291.0,2431.0,0},{2431.0,13820.0,0},2}
};
static int n_tc_desc = sizeof(tc_desc)/sizeof(tc_desc[0]);

static void populate(tc_its90_table_t *t, const tc_desc_t *d)
{
    t->tc_type=d->type; t->name=d->name; t->t_range_min=d->t_min; t->t_range_max=d->t_max;
    t->num_ranges=d->fwd_cnt;
    for (int i=0; i<d->fwd_cnt; i++) {
        int ord=d->fwd_ord[i]; t->ranges[i].order=ord;
        for (int j=0; j<=ord; j++) t->ranges[i].c[j]=d->fwd[i][j];
        t->ranges[i].t_min=d->fwd_tmin[i]; t->ranges[i].t_max=d->fwd_tmax[i];
        t->ranges[i].has_exponential=d->fwd_has_exp[i];
        if (d->fwd_has_exp[i]) {
            t->ranges[i].a_exp[0]=d->fwd_exp[i][0];
            t->ranges[i].a_exp[1]=d->fwd_exp[i][1];
            t->ranges[i].a_exp[2]=d->fwd_exp[i][2];
        }
    }
    t->num_inv_ranges=d->inv_cnt;
    for (int i=0; i<d->inv_cnt; i++) {
        int ord=d->inv_ord[i]; t->inv_ranges[i].order=ord;
        for (int j=0; j<=ord; j++) t->inv_ranges[i].c[j]=d->inv[i][j];
        t->inv_ranges[i].t_min=d->inv_emin[i]; t->inv_ranges[i].t_max=d->inv_emax[i];
        t->inv_ranges[i].has_exponential=0;
    }
}

/* ================================================================
 * Public API
 * ================================================================ */

const tc_its90_table_t* tc_get_table(temp_sensor_type_t tc_type)
{
    static tc_its90_table_t tables[8]; static int init=0;
    if (!init) { for (int i=0; i<n_tc_desc; i++) populate(&tables[i],&tc_desc[i]); init=1; }
    for (int i=0; i<n_tc_desc; i++) if (tables[i].tc_type==tc_type) return &tables[i];
    return NULL;
}

double tc_emf_from_temperature(const tc_its90_table_t *table, double t_c)
{
    if (!table) return NAN;
    int ri=find_range(table->ranges,table->num_ranges,t_c);
    if (ri<0) return NAN;
    const tc_its90_range_t *r=&table->ranges[ri];
    double e=horner(r->c,r->order,t_c);
    if (r->has_exponential) {
        double dt=t_c-r->a_exp[2];
        e+=r->a_exp[0]*exp(r->a_exp[1]*dt*dt);
    }
    return e*1e-3;  /* uV -> mV */
}

double tc_temperature_from_emf(const tc_its90_table_t *table, double emf_mv)
{
    if (!table) return NAN;
    double e_uv=emf_mv*1e3;
    int ri=find_range(table->inv_ranges,table->num_inv_ranges,e_uv);
    if (ri>=0) return horner(table->inv_ranges[ri].c,table->inv_ranges[ri].order,e_uv);
    /* Bisection fallback */
    double lo=table->t_range_min, hi=table->t_range_max;
    double elo=tc_emf_from_temperature(table,lo), ehi=tc_emf_from_temperature(table,hi);
    if (isnan(elo)||isnan(ehi)||emf_mv<elo||emf_mv>ehi) return NAN;
    for (int i=0; i<60; i++) {
        double mid=(lo+hi)*0.5, emid=tc_emf_from_temperature(table,mid);
        if (isnan(emid)) return NAN;
        if (fabs(hi-lo)<1e-10) return mid;
        if (emid<emf_mv) lo=mid; else hi=mid;
    }
    return (lo+hi)*0.5;
}

double tc_cold_junction_compensation(const tc_its90_table_t *table,
                                     double emf_measured, double t_cold)
{
    if (!table) return NAN;
    double emf_cold=tc_emf_from_temperature(table,t_cold);
    if (isnan(emf_cold)) return NAN;
    return tc_temperature_from_emf(table, emf_measured+emf_cold);
}

double tc_seebeck_coefficient(const tc_its90_table_t *table, double t_c)
{
    if (!table) return NAN;
    int ri=find_range(table->ranges,table->num_ranges,t_c);
    if (ri<0) return NAN;
    const tc_its90_range_t *r=&table->ranges[ri];
    double d=0.0, xp=1.0;
    for (int i=1; i<=r->order; i++) { d+=(double)i*r->c[i]*xp; xp*=t_c; }
    if (r->has_exponential) {
        double dt=t_c-r->a_exp[2], arg=r->a_exp[1]*dt*dt;
        if (arg<700.0) d+=r->a_exp[0]*2.0*r->a_exp[1]*dt*exp(arg);
    }
    return d; /* uV/deg C */
}

int tc_in_range(const tc_its90_table_t *table, double t_c)
{
    if (!table) return 0;
    return (t_c>=table->t_range_min && t_c<=table->t_range_max);
}

double tc_cj_uncertainty(const tc_its90_table_t *table,
                         double t_cold, double t_cold_error)
{
    if (!table) return NAN;
    double s=tc_seebeck_coefficient(table,t_cold);
    if (isnan(s)) return NAN;
    return fabs(s)*t_cold_error*1e-3; /* mV */
}

int tc_suitability_score(temp_sensor_type_t tc_type,
                         double max_temp_c, double required_acc)
{
    const tc_its90_table_t *t=tc_get_table(tc_type);
    if (!t) return 0;
    int score=5;
    if (max_temp_c>t->t_range_max*0.9) score-=2;
    else if (max_temp_c>t->t_range_max*0.3 && max_temp_c<t->t_range_max*0.8) score+=1;
    if (required_acc<0.1 && tc_type!=TEMP_SENSOR_TC_TYPE_R &&
        tc_type!=TEMP_SENSOR_TC_TYPE_S && tc_type!=TEMP_SENSOR_TC_TYPE_B) score-=2;
    switch (tc_type) {
    case TEMP_SENSOR_TC_TYPE_K: score+=2; break;
    case TEMP_SENSOR_TC_TYPE_N: score+=2; break;
    case TEMP_SENSOR_TC_TYPE_J: score+=1; if (max_temp_c>550.0) score-=1; break;
    case TEMP_SENSOR_TC_TYPE_T: score+=1; if (max_temp_c>350.0) score-=1; break;
    case TEMP_SENSOR_TC_TYPE_E: score+=2; break;
    case TEMP_SENSOR_TC_TYPE_R: case TEMP_SENSOR_TC_TYPE_S:
        if (max_temp_c>1200.0) { score+=3; } break;
    case TEMP_SENSOR_TC_TYPE_B:
        score+=1;
        if (max_temp_c>1500.0) { score+=3; }
        if (max_temp_c<500.0)  { score-=2; }
        break;
    default: break;
    }
    if (score<0)  { score=0; }
    if (score>10) { score=10; }
    return score;
}
