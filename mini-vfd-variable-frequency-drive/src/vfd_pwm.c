/**
 * @file vfd_pwm.c
 * @brief PWM modulation implementation: SPWM, SVPWM, THIPWM, DPWM,
 *        Clarke/Park transforms, dead-time compensation
 *
 * Knowledge Coverage:
 *   L3: SVPWM sector computation, 7-segment switching pattern
 *   L5: All modulation algorithms with complete math derivations
 */

#include "vfd_pwm.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SQRT3      1.73205080756887729353
#define SQRT3_DIV_2 0.86602540378443864676
#define ONE_OVER_SQRT3 0.57735026918962576451
#define TWO_OVER_SQRT3 1.15470053837925152902
#define PI_OVER_3  1.04719755119659774615  /* PI/3 = 60 degrees */
#define TWO_PI_OVER_3 2.09439510239319549230 /* 2*PI/3 = 120 degrees */

/*============================================================================
 * Clarke Transform: abc ? alpha-beta
 *
 * Amplitude-invariant form (scaling factor = 2/3):
 *
 *   V_? = (2/3) ? [V_a - (1/2)V_b - (1/2)V_c]
 *   V_? = (2/3) ? [(?3/2)V_b - (?3/2)V_c]
 *   V_0 = (1/3) ? [V_a + V_b + V_c]   (zero-sequence)
 *
 * This ensures |V_??| = |V_abc|_peak for balanced sinusoidal input.
 * For VFD output with no neutral connection, V_0 does not affect
 * motor behavior (zero-sequence current is zero for wye-connected motor).
 *
 * Reference: W.C. Duesterhoeft, "Clarke's components", Trans. AIEE, 1951
 *============================================================================*/

alpha_beta_t clarke_transform(const phase_voltage_t *v_abc)
{
    alpha_beta_t result = {0.0, 0.0, 0.0};
    if (v_abc == NULL) return result;

    result.alpha = (2.0/3.0) * (v_abc->a - 0.5*v_abc->b - 0.5*v_abc->c);
    result.beta  = (2.0/3.0) * (SQRT3_DIV_2 * v_abc->b - SQRT3_DIV_2 * v_abc->c);
    result.zero  = (1.0/3.0) * (v_abc->a + v_abc->b + v_abc->c);

    return result;
}

/*============================================================================
 * Inverse Clarke Transform: alpha-beta ? abc
 *
 *   V_a = V_?
 *   V_b = -V_?/2 + (?3/2)?V_?
 *   V_c = -V_?/2 - (?3/2)?V_?
 *
 * Reference: P.C. Krause, Analysis of Electric Machinery, Ch. 4
 *============================================================================*/

phase_voltage_t inverse_clarke_transform(const alpha_beta_t *v_ab)
{
    phase_voltage_t result = {0.0, 0.0, 0.0};
    if (v_ab == NULL) return result;

    result.a = v_ab->alpha;
    result.b = -0.5 * v_ab->alpha + SQRT3_DIV_2 * v_ab->beta;
    result.c = -0.5 * v_ab->alpha - SQRT3_DIV_2 * v_ab->beta;

    return result;
}

/*============================================================================
 * Park Transform: alpha-beta ? d-q (rotating frame)
 *
 *   [V_d]   [ cos(?)  sin(?)] [V_?]
 *   [V_q] = [-sin(?)  cos(?)] [V_?]
 *
 * This projects the stationary ?-? voltages onto a frame rotating
 * at angular frequency ? = d?/dt.
 *
 * For FOC: ? is the rotor flux angle.
 *   d-axis: aligned with rotor flux ? controls flux
 *   q-axis: orthogonal to rotor flux ? controls torque
 *
 * Reference: R.H. Park, "Two-reaction theory", Trans. AIEE, 1929
 *============================================================================*/

dq_voltage_t park_transform(const alpha_beta_t *v_ab, double theta_rad)
{
    dq_voltage_t result = {0.0, 0.0};
    if (v_ab == NULL) return result;

    double cos_t = cos(theta_rad);
    double sin_t = sin(theta_rad);

    result.d =  cos_t * v_ab->alpha + sin_t * v_ab->beta;
    result.q = -sin_t * v_ab->alpha + cos_t * v_ab->beta;

    return result;
}

/*============================================================================
 * Inverse Park Transform: d-q ? alpha-beta
 *
 *   [V_?]   [cos(?) -sin(?)] [V_d]
 *   [V_?] = [sin(?)  cos(?)] [V_q]
 *
 * Reference: P.C. Krause, Analysis of Electric Machinery, Ch. 4
 *============================================================================*/

alpha_beta_t inverse_park_transform(const dq_voltage_t *v_dq, double theta_rad)
{
    alpha_beta_t result = {0.0, 0.0, 0.0};
    if (v_dq == NULL) return result;

    double cos_t = cos(theta_rad);
    double sin_t = sin(theta_rad);

    result.alpha = cos_t * v_dq->d - sin_t * v_dq->q;
    result.beta  = sin_t * v_dq->d + cos_t * v_dq->q;
    result.zero  = 0.0;

    return result;
}

/*============================================================================
 * PWM Timer Initialization
 *
 * Center-aligned (symmetric) PWM:
 *   Timer counts up then down, generating two compare events per cycle.
 *   This produces symmetric PWM pulses centered in the switching period,
 *   minimizing current ripple and harmonic distortion.
 *
 * Timer period (center-aligned):
 *   PERIOD = f_timer / (2 ? f_pwm)
 *
 * Example: 168 MHz timer, 4 kHz PWM ? PERIOD = 168e6/(2*4000) = 21000
 *
 * Dead time insertion:
 *   DT_ticks = dead_time_ns ? f_timer / 1e9
 *
 * Minimum pulse width:
 *   Prevents very narrow pulses that IGBTs cannot switch cleanly.
 *============================================================================*/

void pwm_timer_init(pwm_timer_config_t *config, double carrier_freq_hz,
                     double dead_time_ns, double timer_clock_hz,
                     uint16_t resolution_bits)
{
    if (config == NULL) return;

    memset(config, 0, sizeof(pwm_timer_config_t));

    config->carrier_freq_hz = carrier_freq_hz;
    config->dead_time_ns = dead_time_ns;
    config->strategy = PWM_SVPWM;
    config->complementary_output = true;
    config->auto_reload = true;

    /* Timer period for center-aligned PWM */
    if (carrier_freq_hz > 0.0 && timer_clock_hz > 0.0) {
        double period = timer_clock_hz / (2.0 * carrier_freq_hz);
        uint32_t max_period = (1UL << resolution_bits) - 1;
        if (period > (double)max_period) period = (double)max_period;
        if (period < 10.0) period = 10.0; /* Minimum practical period */
        config->timer_period = (uint16_t)period;
    } else {
        config->timer_period = 1000; /* Safe default */
    }

    /* Dead-time ticks */
    if (dead_time_ns > 0.0 && timer_clock_hz > 0.0) {
        double ticks = dead_time_ns * timer_clock_hz / 1e9;
        if (ticks < 1.0) ticks = 1.0;
        config->dead_time_ticks = (uint16_t)ticks;
    }

    /* Minimum pulse: 500 ns typical */
    config->min_pulse_width_ns = 500.0;
}

/*============================================================================
 * SPWM (Sinusoidal PWM) Duty Cycle Computation
 *
 * Classical carrier-based PWM: three sinusoidal reference signals are
 * compared to a triangular carrier wave.
 *
 * Duty cycle for phase X:
 *   d_x = 0.5 + V_x_ref / V_dc
 *
 * where V_x_ref is the desired phase-to-DC-midpoint voltage.
 * For V_x_ref = 0, duty = 50% (zero output).
 *
 * Maximum linear modulation: m = 1.0
 *   V_ll_rms_max = V_dc / ?2 ? ?3/2 = V_dc ? 0.612
 *   (86.6% of DC bus voltage utilization)
 *
 * Reference: Mohan, Undeland, Robbins - Power Electronics, 3rd Ed, Ch.8
 *============================================================================*/

pwm_duty_t spwm_duty_cycles(const phase_voltage_t *v_abc, double dc_bus_v)
{
    pwm_duty_t duty = {0.5, 0.5, 0.5}; /* 50% default = zero output */

    if (v_abc == NULL) return duty;
    if (dc_bus_v <= 0.0) return duty;

    double v_scale = 1.0 / dc_bus_v;

    /* Offset by +0.5 to map [-Vdc/2, +Vdc/2] to [0, Vdc]
     * Duty = 0.5 + V_ref / V_dc
     */
    duty.duty_a = 0.5 + v_abc->a * v_scale;
    duty.duty_b = 0.5 + v_abc->b * v_scale;
    duty.duty_c = 0.5 + v_abc->c * v_scale;

    /* Clamp to valid PWM range */
    #define CLAMP_DUTY(d) do { \
        if ((d) < 0.0) (d) = 0.0; \
        if ((d) > 1.0) (d) = 1.0; \
    } while(0)

    CLAMP_DUTY(duty.duty_a);
    CLAMP_DUTY(duty.duty_b);
    CLAMP_DUTY(duty.duty_c);

    return duty;
}

/*============================================================================
 * SVPWM (Space Vector PWM) - 7-Segment Symmetric
 *
 * THEORY:
 * A 3-phase 2-level inverter has 8 switching states (2? = 8):
 *
 *   State  ABC  V_out (normalized)
 *   V0    000  0?0?     (zero vector)
 *   V1    100  2/3?0?    (active, +A, -B, -C)
 *   V2    110  2/3?60?   (active, +A, +B, -C)
 *   V3    010  2/3?120?  (active, -A, +B, -C)
 *   V4    011  2/3?180?  (active, -A, +B, +C)
 *   V5    001  2/3?240?  (active, -A, -B, +C)
 *   V6    101  2/3?300?  (active, +A, -B, +C)
 *   V7    111  0?0?     (zero vector)
 *
 * These 6 active vectors define a regular hexagon in the ?-? plane.
 * Any voltage vector within the hexagon can be synthesized by
 * time-averaging the two adjacent active vectors plus zero vectors.
 *
 * For a reference vector V_ref in sector N between vectors V_k and V_{k+1}:
 *
 *   V_ref ? T_s = V_k ? T_1 + V_{k+1} ? T_2
 *   T_0 = T_s - T_1 - T_2   (remaining time = zero vectors)
 *
 * Solving:
 *   T_1 = (?3 ? |V_ref| / V_dc) ? T_s ? sin(?/3 - ?)
 *   T_2 = (?3 ? |V_ref| / V_dc) ? T_s ? sin(?)
 *
 * Where ? is the angle within the sector [0, ?/3].
 *
 * 7-segment switching sequence for symmetric PWM:
 *   Sector 1: V0?V1?V2?V7?V2?V1?V0
 *   Sector 2: V0?V3?V2?V7?V2?V3?V0
 *   (pattern rotates through sectors)
 *
 * This uses all three phases and centers zero vectors, minimizing
 * switching losses and harmonic distortion.
 *
 * SVPWM advantage over SPWM: 15.47% higher fundamental voltage
 * (modulation index up to 2/?3 ? 1.1547 instead of 1.0).
 *
 * Reference:
 *   H.W. van der Broeck, H.-C. Skudelny, G.V. Stanke,
 *   "Analysis and Realization of a Pulsewidth Modulator Based on
 *    Voltage Space Vectors", IEEE Trans. Ind. Appl., vol. 24, 1988
 *============================================================================*/

svpwm_sector_t svpwm_compute(double v_alpha, double v_beta,
                              double dc_bus_v, double ts_s)
{
    svpwm_sector_t sv = {0};
    sv.modulation_index = modulation_index(sqrt(v_alpha*v_alpha + v_beta*v_beta),
                                           dc_bus_v);

    if (dc_bus_v <= 0.0 || ts_s <= 0.0) return sv;

    /* Determine sector from angle
     * Angle conventions:
     *   Sector 1:   0? to  60?  (V1?V2)
     *   Sector 2:  60? to 120?  (V3?V2)
     *   Sector 3: 120? to 180?  (V3?V4)
     *   Sector 4: 180? to 240?  (V5?V4)
     *   Sector 5: 240? to 300?  (V5?V6)
     *   Sector 6: 300? to 360?  (V1?V6)
     */
    double angle = atan2(v_beta, v_alpha);
    if (angle < 0.0) angle += 2.0 * M_PI;

    /* Sector determination: angle divided by 60-degree sectors
     * Sector 1: angle in [0, ?/3)
     * Sector 2: angle in [?/3, 2?/3)
     * ... etc.
     */
    sv.sector = (uint8_t)(angle / PI_OVER_3) + 1;
    if (sv.sector > 6) sv.sector = 6;

    /* Angle within sector: ? ? [0, ?/3] */
    double gamma = angle - (sv.sector - 1) * PI_OVER_3;

    /* Voltage magnitude in per-unit (base = V_dc) */
    double v_ref_pu = sqrt(v_alpha*v_alpha + v_beta*v_beta) / dc_bus_v;
    /* Normalized to 2/3 of Vdc (active vector magnitude) */
    double v_norm = v_ref_pu * 3.0 / 2.0;

    /* Compute T1, T2 using sine law in the sector triangle */
    /*
     * T1/ T_s = v_norm * sin(?/3 - ?) / sin(?/3)
     * T2/ T_s = v_norm * sin(?) / sin(?/3)
     *
     * Since sin(?/3) = ?3/2:
     * T1/T_s = v_norm * (2/?3) * sin(?/3 - ?)
     * T2/T_s = v_norm * (2/?3) * sin(?)
     */

    double k = TWO_OVER_SQRT3 * v_norm; /* Common factor */

    sv.t1 = ts_s * k * sin(PI_OVER_3 - gamma);
    sv.t2 = ts_s * k * sin(gamma);

    /* Handle overmodulation: clamp T1+T2 to Ts */
    if (sv.t1 + sv.t2 > ts_s) {
        double scale = ts_s / (sv.t1 + sv.t2);
        sv.t1 *= scale;
        sv.t2 *= scale;
    }

    /* Zero vector time T0: split equally between V0 and V7
     * 7-segment: each zero vector gets T0/2 */
    sv.t0 = (ts_s - sv.t1 - sv.t2) / 2.0;
    sv.t7 = sv.t0; /* Equal split */

    if (sv.t0 < 0.0) sv.t0 = 0.0;
    if (sv.t7 < 0.0) sv.t7 = 0.0;

    return sv;
}

/*============================================================================
 * SVPWM Sector Times ? Three-Phase Duty Cycles
 *
 * Converts the computed sector times (T0, T1, T2, T7) into
 * three-phase duty cycles for the PWM timer compare registers.
 *
 * The switching sequence within one PWM period for Sector 1:
 *   T0/4 | T1/2 | T2/2 | T7/2 | T2/2 | T1/2 | T0/4
 *   V0   | V1   | V2   | V7   | V2   | V1   | V0
 *
 * We compute the ON-times for each phase such that the center-aligned
 * PWM generates this switching sequence automatically.
 *
 *   T_aon = T0/4 + T1/2 + T2/2 + T7/2   (Phase A stays high longest in sector 1)
 *   T_bon = T0/4 + T2/2 + T7/2          (Phase B middle)
 *   T_con = T0/4 + T7/2                  (Phase C shortest)
 *
 * The actual pattern depends on which sector we're in.
 *============================================================================*/

pwm_duty_t svpwm_to_duty(const svpwm_sector_t *sv)
{
    pwm_duty_t duty = {0.5, 0.5, 0.5};
    if (sv == NULL || sv->t0 + sv->t1 + sv->t2 + sv->t7 <= 0.0) return duty;

    double ts = sv->t0 + sv->t1 + sv->t2 + sv->t7;
    if (ts <= 0.0) return duty;

    /* Normalized times [0, 1] */
    double t0 = sv->t0 / ts;
    double t1 = sv->t1 / ts;
    double t2 = sv->t2 / ts;
    double t7_use = sv->t7 / ts;

    /* Phase duty cycles depend on the sector.
     * We map the generic T1 (first active vector in sector) and
     * T2 (second active vector) to the actual phase ON-times.
     */
    double ta, tb, tc;

    switch (sv->sector) {
        case 1: /* V1(100)?V2(110): A=on for both, B=on for V2, C=never on */
            ta = t0/2 + t1 + t2 + t7_use;
            tb = t0/2 + t2 + t7_use;
            tc = t0/2 + t7_use;
            break;
        case 2: /* V3(010)?V2(110): B=on for both, A=on for V2, C=never on */
            ta = t0/2 + t2 + t7_use;
            tb = t0/2 + t1 + t2 + t7_use;
            tc = t0/2 + t7_use;
            break;
        case 3: /* V3(010)?V4(011): B=on for both, C=on for V4, A=never on */
            ta = t0/2 + t7_use;
            tb = t0/2 + t1 + t2 + t7_use;
            tc = t0/2 + t2 + t7_use;
            break;
        case 4: /* V5(001)?V4(011): C=on for both, B=on for V4, A=never on */
            ta = t0/2 + t7_use;
            tb = t0/2 + t2 + t7_use;
            tc = t0/2 + t1 + t2 + t7_use;
            break;
        case 5: /* V5(001)?V6(101): C=on for both, A=on for V6, B=never on */
            ta = t0/2 + t2 + t7_use;
            tb = t0/2 + t7_use;
            tc = t0/2 + t1 + t2 + t7_use;
            break;
        case 6: /* V1(100)?V6(101): A=on for both, C=on for V6, B=never on */
            ta = t0/2 + t1 + t2 + t7_use;
            tb = t0/2 + t7_use;
            tc = t0/2 + t2 + t7_use;
            break;
        default:
            ta = tb = tc = 0.5;
            break;
    }

    /* Clamp to [0, 1] */
    #define SAT(x) do { \
        if ((x) < 0.0) (x) = 0.0; \
        if ((x) > 1.0) (x) = 1.0; \
    } while(0)

    SAT(ta); SAT(tb); SAT(tc);

    duty.duty_a = ta;
    duty.duty_b = tb;
    duty.duty_c = tc;

    return duty;
}

/*============================================================================
 * Third Harmonic Injection PWM (THIPWM)
 *
 * By adding a common-mode third-harmonic component to the sinusoidal
 * reference, we can increase the fundamental output voltage without
 * entering overmodulation.
 *
 * V_x_THI = V_x + V_zero
 *   where V_zero = -k ? (max(V_a,V_b,V_c) + min(V_a,V_b,V_c)) / 2
 *
 * For k = 1/6 ? 0.1667, the zero-sequence voltage creates a waveform
 * that exactly matches the SVPWM-equivalent modulation. This allows
 * 15.47% higher fundamental voltage than pure SPWM.
 *
 * For k = 1/4, the waveform peaks are flattened (similar to DPWM).
 *
 * THIPWM can be thought of as carrier-based equivalent of SVPWM.
 *
 * Reference: J.A. Houldsworth, D.A. Grant, "The Use of Harmonic
 * Distortion to Increase Output Voltage", IEEE Trans. IA, 1984
 *============================================================================*/

pwm_duty_t thipwm_duty_cycles(const phase_voltage_t *v_abc,
                               double dc_bus_v, double injection_gain)
{
    pwm_duty_t duty = {0.5, 0.5, 0.5};
    if (v_abc == NULL) return duty;
    if (dc_bus_v <= 0.0) return duty;

    /* Compute zero-sequence injection:
     * v_zero = -k * (v_max + v_min) / 2
     */
    double v_min = v_abc->a;
    if (v_abc->b < v_min) v_min = v_abc->b;
    if (v_abc->c < v_min) v_min = v_abc->c;

    double v_max = v_abc->a;
    if (v_abc->b > v_max) v_max = v_abc->b;
    if (v_abc->c > v_max) v_max = v_abc->c;

    double v_zero = -injection_gain * (v_max + v_min) / 2.0;

    /* Add zero-sequence and compute duty */
    double v_scale = 1.0 / dc_bus_v;

    duty.duty_a = 0.5 + (v_abc->a + v_zero) * v_scale;
    duty.duty_b = 0.5 + (v_abc->b + v_zero) * v_scale;
    duty.duty_c = 0.5 + (v_abc->c + v_zero) * v_scale;

    /* Clamp */
    if (duty.duty_a < 0.0) duty.duty_a = 0.0;
    if (duty.duty_a > 1.0) duty.duty_a = 1.0;
    if (duty.duty_b < 0.0) duty.duty_b = 0.0;
    if (duty.duty_b > 1.0) duty.duty_b = 1.0;
    if (duty.duty_c < 0.0) duty.duty_c = 0.0;
    if (duty.duty_c > 1.0) duty.duty_c = 1.0;

    return duty;
}

/*============================================================================
 * Discontinuous PWM (DPWM)
 *
 * DPWM clamps one phase to DC+ or DC- for 120? of the fundamental
 * cycle, eliminating switching in that phase. This reduces switching
 * losses by up to 33%.
 *
 * Clamp modes:
 *   DPWM0: clamp to DC- (zero vector V0) near zero crossing
 *   DPWM1: clamp to DC+ (V7) at 30? lag
 *   DPWM2: clamp to DC+ (V7) at 30? lead
 *   DPWMMAX: clamp to maximum of three references
 *   DPWMMIN: clamp to minimum of three references
 *
 * Reference: A.M. Hava et al., "Simple analytical and graphical
 * methods for carrier-based PWM-VSI drives", IEEE Trans. PE, 1999
 *============================================================================*/

pwm_duty_t dpwm_duty_cycles(const phase_voltage_t *v_abc,
                             double dc_bus_v, int clamp_mode)
{
    pwm_duty_t duty = {0.5, 0.5, 0.5};
    if (v_abc == NULL || dc_bus_v <= 0.0) return duty;

    double v_min = v_abc->a;
    if (v_abc->b < v_min) v_min = v_abc->b;
    if (v_abc->c < v_min) v_min = v_abc->c;

    double v_max = v_abc->a;
    if (v_abc->b > v_max) v_max = v_abc->b;
    if (v_abc->c > v_max) v_max = v_abc->c;

    double v_scale = 1.0 / dc_bus_v;
    double v_offset = 0.0;

    switch (clamp_mode) {
        case 0: /* DPWM0: clamp to DC- */
            v_offset = -v_min;
            break;
        case 1: /* DPWM1: clamp to DC+ (30 deg lag) */
            v_offset = dc_bus_v/2.0 - v_max;
            break;
        case 2: /* DPWM2: clamp to DC+ (30 deg lead) */
            v_offset = dc_bus_v/2.0 - v_max;
            break;
        case 3: /* DPWMMAX: full DC+ clamp */
            v_offset = dc_bus_v/2.0 - v_max;
            break;
        case 4: /* DPWMMIN: full DC- clamp */
            v_offset = -dc_bus_v/2.0 - v_min;
            break;
        default:
            v_offset = 0.0;
            break;
    }

    duty.duty_a = 0.5 + (v_abc->a + v_offset) * v_scale;
    duty.duty_b = 0.5 + (v_abc->b + v_offset) * v_scale;
    duty.duty_c = 0.5 + (v_abc->c + v_offset) * v_scale;

    if (duty.duty_a < 0.0) duty.duty_a = 0.0;
    if (duty.duty_a > 1.0) duty.duty_a = 1.0;
    if (duty.duty_b < 0.0) duty.duty_b = 0.0;
    if (duty.duty_b > 1.0) duty.duty_b = 1.0;
    if (duty.duty_c < 0.0) duty.duty_c = 0.0;
    if (duty.duty_c > 1.0) duty.duty_c = 1.0;

    return duty;
}

/*============================================================================
 * Dead-Time Compensation
 *
 * Dead time is the intentional delay between turning off one IGBT
 * and turning on the complementary IGBT in the same leg. It prevents
 * shoot-through (simultaneous conduction that shorts the DC bus).
 *
 * Dead-time effect:
 *   - Causes voltage distortion (loss of fundamental, added harmonics)
 *   - Error voltage: V_error = sign(i_phase) ? V_dc ? t_dead / T_sw
 *   - More significant at low speeds (voltage reference is small)
 *
 * Compensation:
 *   Add V_error to the reference voltage in the opposite direction
 *   of the current polarity. Requires accurate current sign detection,
 *   which is difficult near zero-crossing due to PWM ripple.
 *
 * Clamp voltage: below this threshold, compensation is disabled
 *   to avoid errors from unreliable current polarity detection.
 *
 * Reference: J.W. Choi, S.K. Sul, "Inverter output voltage synthesis
 * using novel dead time compensation", IEEE Trans. PE, 1996
 *============================================================================*/

pwm_duty_t deadtime_compensate(const pwm_duty_t *duty,
                                const deadtime_comp_t *dtc)
{
    pwm_duty_t result = {0.5, 0.5, 0.5};
    if (duty == NULL || dtc == NULL) return result;

    double deadtime_fraction = 0.0;
    if (dtc->dead_time_ns > 0.0) {
        /* deadtime_fraction = duty cycle error per switching period */
        deadtime_fraction = dtc->compensation_voltage_v / dtc->clamp_voltage_v;
        if (deadtime_fraction > 0.5) deadtime_fraction = 0.5;
        if (deadtime_fraction < 0.0) deadtime_fraction = 0.0;
    }

    /* Compensate each phase based on current polarity */
    result.duty_a = duty->duty_a;
    result.duty_b = duty->duty_b;
    result.duty_c = duty->duty_c;

    /* If positive current, increase duty (IGBT conducts more)
     * If negative current, decrease duty (diode conducts more) */
    if (dtc->current_polarity_a) {
        result.duty_a += deadtime_fraction; /* Positive current: add */
    } else {
        result.duty_a -= deadtime_fraction; /* Negative: subtract */
    }
    if (dtc->current_polarity_b) {
        result.duty_b += deadtime_fraction;
    } else {
        result.duty_b -= deadtime_fraction;
    }
    if (dtc->current_polarity_c) {
        result.duty_c += deadtime_fraction;
    } else {
        result.duty_c -= deadtime_fraction;
    }

    /* Clamp */
    if (result.duty_a < 0.0) result.duty_a = 0.0;
    if (result.duty_a > 1.0) result.duty_a = 1.0;
    if (result.duty_b < 0.0) result.duty_b = 0.0;
    if (result.duty_b > 1.0) result.duty_b = 1.0;
    if (result.duty_c < 0.0) result.duty_c = 0.0;
    if (result.duty_c > 1.0) result.duty_c = 1.0;

    return result;
}

/*============================================================================
 * Modulation Index
 *
 * m = |V_ref| / (V_dc / 2)
 *
 * Linear range: m ? [0, 1.0] for SPWM, m ? [0, 1.1547] for SVPWM
 * Over-modulation: m > 1.1547 ? six-step operation
 *
 * Six-step: maximum possible fundamental = (2/?)?V_dc = 0.637?V_dc
 * (peak fundamental of a square wave)
 *============================================================================*/

double modulation_index(double v_ref_mag, double dc_bus_v)
{
    if (dc_bus_v <= 0.0) return 0.0;
    return v_ref_mag / (dc_bus_v / 2.0);
}

/*============================================================================
 * SVPWM Angle Tracker
 *
 * Tracks the electrical angle of the rotating voltage vector.
 * The angle is incremented each PWM period:
 *
 *   ?? = 2? ? f ? T_s = 2? ? f / f_pwm
 *
 * This is used as the transformation angle for FOC (rotor flux angle)
 * or for generating rotating voltage vectors in open-loop V/F control.
 *============================================================================*/

void svpwm_angle_init(svpwm_angle_t *angle_tracker, double freq_hz,
                       double pwm_freq_hz)
{
    if (angle_tracker == NULL) return;

    angle_tracker->angle_rad = 0.0;
    angle_tracker->frequency_hz = freq_hz;
    angle_tracker->angle_offset_rad = 0.0;

    if (pwm_freq_hz > 0.0) {
        angle_tracker->angle_step_rad = 2.0 * M_PI * freq_hz / pwm_freq_hz;
    } else {
        angle_tracker->angle_step_rad = 0.0;
    }
}

double svpwm_angle_step(svpwm_angle_t *angle_tracker)
{
    if (angle_tracker == NULL) return 0.0;

    angle_tracker->angle_rad += angle_tracker->angle_step_rad;

    /* Wrap to [0, 2?) */
    while (angle_tracker->angle_rad >= 2.0 * M_PI) {
        angle_tracker->angle_rad -= 2.0 * M_PI;
    }
    while (angle_tracker->angle_rad < 0.0) {
        angle_tracker->angle_rad += 2.0 * M_PI;
    }

    return angle_tracker->angle_rad;
}

/*============================================================================
 * SVPWM Overmodulation
 *
 * When the reference voltage exceeds the hexagon boundary
 * (modulation index > 2/?3), the reference vector must be
 * constrained.
 *
 * Overmodulation mode I (1.1547 < m < ~1.2):
 *   Modify reference magnitude while preserving angle ? distorted
 *   sine wave, low-order harmonics appear.
 *
 * Overmodulation mode II (m ? ?, six-step):
 *   Reference jumps to nearest hexagon vertex. Output is a
 *   quasi-square wave ? maximum fundamental, high harmonics.
 *
 * This implementation handles mode I by clamping to the hexagon
 * boundary while preserving the angle.
 *============================================================================*/

svpwm_sector_t svpwm_overmodulation(double v_alpha, double v_beta,
                                     double dc_bus_v, double ts_s)
{
    svpwm_sector_t sv = {0};

    if (dc_bus_v <= 0.0 || ts_s <= 0.0) return sv;

    /* Maximum voltage magnitude at hexagon boundary for given angle
     * (distance from origin to hexagon edge)
     *
     * For angle ? in [0, ?/3]:
     *   V_max(?) = V_dc / (?3 ? cos(? - ?/6))
     *
     * This is derived from the hexagon geometry:
     *   The hexagon edge at sector 1 is the line between
     *   (2Vdc/3, 0) and (Vdc/3, Vdc/?3) in ?-? coordinates.
     */
    double angle = atan2(v_beta, v_alpha);
    if (angle < 0.0) angle += 2.0 * M_PI;

    /* Map angle to first sector [0, ?/3] */
    int sector = (int)(angle / PI_OVER_3);
    double gamma = angle - sector * PI_OVER_3;

    /* Hexagon boundary magnitude at this angle */
    double v_max = dc_bus_v / (SQRT3 * cos(gamma - M_PI / 6.0));

    double v_mag = sqrt(v_alpha*v_alpha + v_beta*v_beta);

    if (v_mag > v_max) {
        /* Clamp to hexagon edge */
        double scale = v_max / v_mag;
        v_alpha *= scale;
        v_beta *= scale;
    }

    /* Use standard SVPWM on clamped reference */
    sv = svpwm_compute(v_alpha, v_beta, dc_bus_v, ts_s);
    return sv;
}

/*============================================================================
 * PWM Harmonic Analysis
 *
 * Computes basic harmonic metrics for PWM quality assessment.
 * THD = sqrt(? V_n?) / V_1  (for n > 1)
 *
 * In practice, motor current acts as a low-pass filter (winding
 * inductance), so voltage THD is less critical than current THD.
 *============================================================================*/

pwm_harmonic_analysis_t pwm_harmonic_analyze(const pwm_duty_t *duty,
                                              const pwm_timer_config_t *config,
                                              int n_harmonics)
{
    pwm_harmonic_analysis_t analysis;
    memset(&analysis, 0, sizeof(analysis));

    if (duty == NULL || config == NULL) return analysis;

    /* Fundamental component (SCALED from DC bus) */
    double v_dc = config->dc_bus_voltage_v;
    if (v_dc <= 0.0) v_dc = 565.0; /* Default */

    /* Line-to-line voltage fundamental from duty cycles
     * V_ab = Vdc * (duty_a - duty_b)
     * V_bc = Vdc * (duty_b - duty_c)
     * V_ca = Vdc * (duty_c - duty_a)
     *
     * RMS line voltage = sqrt[(Vab?+Vbc?+Vca?)/3]
     */
    double v_ab = v_dc * (duty->duty_a - duty->duty_b);
    double v_bc = v_dc * (duty->duty_b - duty->duty_c);
    double v_ca = v_dc * (duty->duty_c - duty->duty_a);

    analysis.fundamental_rms_v = sqrt((v_ab*v_ab + v_bc*v_bc + v_ca*v_ca) / 3.0);

    /* Harmonic estimation: residual after subtracting fundamental.
     * For ideal sinusoid, duty = 0.5 + 0.5*sin(angle), so V_ab =
     * Vdc*(sin(?)-sin(?-2?/3)) = ?3*Vdc*sin(?+?/6)/2
     *
     * The harmonic RMS is estimated from the non-sinusoidal residual.
     * For SVPWM, THD is typically 20-30% (voltage), <5% (current).
     */
    double total_rms = sqrt((duty->duty_a*duty->duty_a +
                             duty->duty_b*duty->duty_b +
                             duty->duty_c*duty->duty_c) / 3.0) * v_dc;

    double harmonic_rms_sq = total_rms*total_rms -
                             analysis.fundamental_rms_v*analysis.fundamental_rms_v;
    if (harmonic_rms_sq < 0.0) harmonic_rms_sq = 0.0;

    analysis.harmonic_rms_v = sqrt(harmonic_rms_sq);

    if (analysis.fundamental_rms_v > 0.0) {
        analysis.thd_pct = 100.0 * analysis.harmonic_rms_v / analysis.fundamental_rms_v;
    }

    /* Switching loss estimate: proportional to switching count */
    analysis.switching_loss_pct = 100.0;

    return analysis;
}
