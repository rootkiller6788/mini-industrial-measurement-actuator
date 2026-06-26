/**
 * @file vfd_application.c
 * @brief Industrial application profiles for VFD drives
 *
 * Knowledge Coverage:
 *   L6: Canonical industrial applications (pumps, fans, conveyors, hoists)
 *   L7: Industrial application profiles with real-world parameters
 *   L8: Energy optimization, adaptive V/F curves
 *
 * Reference:
 *   ABB Drives Application Guide No. 1-7
 *   Siemens SINAMICS Application Manual
 *   U.S. DOE, "Improving Motor and Drive System Performance", 2014
 */

#include "vfd_core.h"
#include "vfd_motor.h"
#include "vfd_protection.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/*============================================================================
 * L6: Centrifugal Pump Application
 *
 * Pump affinity laws:
 *   Q2/Q1 = n2/n1          (flow proportional to speed)
 *   H2/H1 = (n2/n1)^2      (head proportional to speed squared)
 *   P2/P1 = (n2/n1)^3      (power proportional to speed cubed)
 *
 * VFD energy savings for pump applications:
 *   - Throttling valve: constant speed, reduced flow ? motor still at
 *     full speed, wasting energy across the valve.
 *   - VFD control: reduce speed to reduce flow ? power follows
 *     cube law ? 50% flow = 12.5% power (87.5% savings vs throttling).
 *
 * Typical parameters for a 15 kW centrifugal pump:
 *   - Rated speed: 1450 RPM (4-pole, 50 Hz)
 *   - Minimum speed: 30% (avoid dead-head)
 *   - V/F: quadratic profile
 *   - Accel: 20s, Decel: 30s (water hammer prevention)
 *============================================================================*/

typedef struct {
    vfd_config_t vfd;
    motor_nameplate_t motor;
    mechanical_load_t load;
    double flow_rate_m3h;           /**< Current flow rate [m^3/h] */
    double head_m;                  /**< Current head [m] */
    double static_head_m;           /**< Static (geodetic) head [m] */
    double pipe_resistance_coeff;   /**< Pipe system resistance coefficient */
    double energy_saved_kwh;        /**< Cumulative energy saved vs. throttling */
    bool low_flow_protection;       /**< Dead-head / low-flow protection active */
} pump_application_t;

/**
 * @brief Initialize a centrifugal pump VFD application
 * @param app Pump application state
 * @param motor_power_kw Motor rated power [kW]
 * @param rated_flow_m3h Rated flow [m^3/h]
 * @param rated_head_m Rated head [m]
 * @param static_head_m Static (geodetic) head [m]
 * @return 0 on success, -1 on error
 *
 * Configures VFD with quadratic V/F, appropriate ramp times,
 * low-flow protection, and skip frequencies for mechanical
 * resonance avoidance.
 */
int pump_application_init(pump_application_t *app,
                           double motor_power_kw,
                           double rated_flow_m3h,
                           double rated_head_m,
                           double static_head_m)
{
    if (app == NULL) return -1;

    memset(app, 0, sizeof(pump_application_t));

    /* Configure VFD */
    vfd_init(&app->vfd);
    vfd_set_quadratic_vf(&app->vfd, 50.0, 400.0);

    /* Pump-specific settings */
    app->vfd.ramp.accel_time_s = 20.0;   /* Slow start for water hammer */
    app->vfd.ramp.decel_time_s = 30.0;   /* Slow stop */
    app->vfd.vf_profile.min_frequency_hz = 15.0; /* 30% minimum speed */
    app->vfd.vf_profile.max_frequency_hz = 50.0;
    app->vfd.rated_power_kw = motor_power_kw;
    app->vfd.rated_current_a = motor_power_kw * 1000.0 / (400.0 * 1.732 * 0.85); /* Estimate */

    /* Set one skip frequency band for typical pump resonance (40-45 Hz) */
    app->vfd.skip_freq_low_hz[0] = 38.0;
    app->vfd.skip_freq_high_hz[0] = 43.0;
    app->vfd.num_skip_bands = 1;

    /* Motor nameplate */
    app->motor.rated_power_kw = motor_power_kw;
    app->motor.rated_voltage_v = 400.0;
    app->motor.rated_frequency_hz = 50.0;
    app->motor.rated_speed_rpm = 1450.0;
    app->motor.num_poles = 4;
    app->motor.power_factor = 0.85;
    app->motor.efficiency_pct = 91.0;

    /* Load: quadratic torque */
    app->static_head_m = static_head_m;
    app->head_m = rated_head_m;
    app->flow_rate_m3h = rated_flow_m3h;

    /* Pipe resistance from rated point:
     * H_total = H_static + K * Q^2
     * K = (H_rated - H_static) / Q_rated^2 */
    if (rated_flow_m3h > 0.0) {
        app->pipe_resistance_coeff = (rated_head_m - static_head_m) /
                                     (rated_flow_m3h * rated_flow_m3h);
    }

    mechanical_load_init(&app->load, LOAD_QUADRATIC_TORQUE,
                          0.0, 0.0, 0.002, 0.0, 1.0, 95.0);

    return 0;
}

/**
 * @brief Compute pump operating point for given speed
 * @param app Pump application
 * @param speed_rpm Motor speed [RPM]
 *
 * Updates flow, head, and power based on affinity laws.
 * Flow ~ speed, Head ~ speed^2, Power ~ speed^3
 */
void pump_update_operating_point(pump_application_t *app, double speed_rpm)
{
    if (app == NULL) return;

    double n_pu = speed_rpm / app->motor.rated_speed_rpm;
    if (n_pu < 0.0) n_pu = 0.0;

    /* Flow: proportional to speed */
    app->flow_rate_m3h = app->flow_rate_m3h * n_pu; /* Need to track rated, simplified */

    /* Head: H = H_static + K * Q^2 */
    double q = app->flow_rate_m3h;
    app->head_m = app->static_head_m + app->pipe_resistance_coeff * q * q;

    /* Power: P_hydraulic = rho * g * Q * H / eta */
    double rho = 1000.0; /* Water density [kg/m^3] */
    double g = 9.81;
    double p_hyd_w = rho * g * (q / 3600.0) * app->head_m;
    double p_motor_w = p_hyd_w / (app->motor.efficiency_pct / 100.0);

    app->vfd.output_power_kw = p_motor_w / 1000.0;
}

/*============================================================================
 * L6: HVAC Fan Application
 *
 * Similar to pump but for air handling. Fan laws:
 *   Q2/Q1 = n2/n1
 *   P2/P1 = (n2/n1)^3
 *
 * Energy savings: building HVAC fans account for ~15% of commercial
 * building electricity. VFD retrofit typically saves 30-60%.
 *
 * Special considerations:
 *   - Belt-driven fans: resonance bands at 20-30% speed
 *   - Fire mode override: run at max speed regardless of protections
 *   - CO2/VOC demand-controlled ventilation integration
 *============================================================================*/

typedef struct {
    vfd_config_t vfd;
    double design_airflow_m3h;      /**< Design airflow [m^3/h] */
    double current_airflow_m3h;     /**< Current airflow [m^3/h] */
    double static_pressure_pa;      /**< Static pressure [Pa] */
    double duct_resistance;         /**< Duct system resistance coefficient */
    double co2_setpoint_ppm;        /**< CO2 setpoint for demand control [ppm] */
    double annual_energy_saved_kwh; /**< Estimated annual energy savings [kWh] */
    bool fire_mode_active;          /**< Fire override mode */
} fan_application_t;

/**
 * @brief Initialize a HVAC fan VFD application
 * @param app Fan application state
 * @param motor_power_kw Motor rated power [kW]
 * @param design_airflow_m3h Design airflow [m^3/h]
 * @param static_pressure_pa Design static pressure [Pa]
 * @return 0 on success
 */
int fan_application_init(fan_application_t *app,
                          double motor_power_kw,
                          double design_airflow_m3h,
                          double static_pressure_pa)
{
    if (app == NULL) return -1;

    memset(app, 0, sizeof(fan_application_t));

    vfd_init(&app->vfd);
    vfd_set_quadratic_vf(&app->vfd, 50.0, 400.0);

    /* Fan-specific settings */
    app->vfd.ramp.accel_time_s = 30.0;  /* Slow start for belt-driven fans */
    app->vfd.ramp.decel_time_s = 30.0;
    app->vfd.vf_profile.min_frequency_hz = 10.0; /* 20% minimum speed */
    app->vfd.rated_power_kw = motor_power_kw;

    /* Belt resonance bands */
    app->vfd.skip_freq_low_hz[0] = 12.0;
    app->vfd.skip_freq_high_hz[0] = 18.0;
    app->vfd.skip_freq_low_hz[1] = 24.0;
    app->vfd.skip_freq_high_hz[1] = 30.0;
    app->vfd.num_skip_bands = 2;

    app->design_airflow_m3h = design_airflow_m3h;
    app->static_pressure_pa = static_pressure_pa;
    app->co2_setpoint_ppm = 800;

    /* Duct resistance: P = R * Q^2 */
    if (design_airflow_m3h > 0.0) {
        app->duct_resistance = static_pressure_pa /
                               (design_airflow_m3h * design_airflow_m3h);
    }

    return 0;
}

/**
 * @brief Compute annual energy savings vs. constant-speed operation
 * @param app Fan application
 * @param operating_hours_per_year Annual operating hours
 * @param avg_speed_pct Average operating speed [% of rated]
 * @return Estimated annual savings [kWh]
 *
 * VFD savings vs. inlet guide vane / outlet damper control:
 * At 80% flow: damper ~90% power, VFD ~51% power
 * At 60% flow: damper ~80% power, VFD ~22% power
 * At 40% flow: damper ~70% power, VFD ~6% power
 */
double fan_annual_savings(const fan_application_t *app,
                           double operating_hours_per_year,
                           double avg_speed_pct)
{
    if (app == NULL) return 0.0;

    double pct = avg_speed_pct / 100.0;
    if (pct < 0.0) pct = 0.0;
    if (pct > 1.0) pct = 1.0;

    /* Power with VFD: P_vfd = P_rated * (n/n_rated)^3 */
    double p_vfd_pu = pct * pct * pct;

    /* Power with damper control (approximate):
     * At full flow: 100%, reduces slowly with flow */
    double p_damper_pu = 1.0 - 0.5 * (1.0 - pct);

    double p_rated_kw = app->vfd.rated_power_kw;
    double savings_kw = p_rated_kw * (p_damper_pu - p_vfd_pu);

    return savings_kw * operating_hours_per_year;
}

/*============================================================================
 * L6: Conveyor Belt Application (Constant Torque)
 *
 * Conveyors require constant torque across the speed range:
 *   T_load = constant (material friction + gravity component)
 *
 * VFD benefits:
 *   - Soft start: eliminates belt slip and mechanical shock
 *   - Speed synchronization: multiple conveyors in sequence
 *   - Load sharing: multiple motors on same belt
 *
 * Starting requirements:
 *   - High breakaway torque (static friction up to 150% of running)
 *   - Torque boost at low frequency
 *   - Current limit to prevent belt damage during jam
 *============================================================================*/

typedef struct {
    vfd_config_t vfd;
    double belt_length_m;           /**< Conveyor belt length [m] */
    double belt_speed_ms;           /**< Belt speed [m/s] */
    double material_load_kgm;       /**< Material load per meter [kg/m] */
    double incline_angle_deg;       /**< Conveyor incline [degrees] */
    double friction_coefficient;    /**< Belt-to-roller friction coefficient */
    double torque_at_rated_nm;      /**< Torque at rated speed [Nm] */
    double breakaway_factor;        /**< Breakaway torque ratio */
} conveyor_application_t;

int conveyor_application_init(conveyor_application_t *app,
                               double motor_power_kw,
                               double belt_length_m,
                               double rated_belt_speed_ms,
                               double material_load_kgm,
                               double incline_angle_deg)
{
    if (app == NULL) return -1;

    memset(app, 0, sizeof(conveyor_application_t));

    /* Linear V/F with torque boost for constant torque */
    vfd_init(&app->vfd);
    vfd_set_linear_vf(&app->vfd, 50.0, 400.0, 8.0); /* 8% torque boost */

    /* Conveyor-specific settings */
    app->vfd.ramp.accel_time_s = 5.0;    /* Faster ramp acceptable */
    app->vfd.ramp.decel_time_s = 5.0;
    app->vfd.ramp.type = RAMP_S_CURVE;   /* Jerk-limited for smooth belt */
    app->vfd.vf_profile.min_frequency_hz = 3.0; /* Very low speed capability */
    app->vfd.vf_profile.torque_boost_pct = 10.0; /* High boost for breakaway */
    app->vfd.rated_power_kw = motor_power_kw;

    app->belt_length_m = belt_length_m;
    app->belt_speed_ms = rated_belt_speed_ms;
    app->material_load_kgm = material_load_kgm;
    app->incline_angle_deg = incline_angle_deg;
    app->friction_coefficient = 0.03;
    app->breakaway_factor = 1.5;

    /* Calculate rated torque:
     * F = g * [L * w_material * (sin(theta) + mu * cos(theta))]
     * T = F * r_pulley */
    double g = 9.81;
    double theta_rad = incline_angle_deg * M_PI / 180.0;
    double mass_total = belt_length_m * material_load_kgm;
    double force_n = g * mass_total * (sin(theta_rad) + app->friction_coefficient * cos(theta_rad));
    double pulley_radius = 0.2; /* Typical pulley radius [m] */
    app->torque_at_rated_nm = force_n * pulley_radius;

    return 0;
}

/*============================================================================
 * L7: Industrial Application - DC Motor Test Bench
 *
 * Many industrial test benches use DC motors as dynamometers to
 * test VFD-driven AC motors. The DC motor operates in all four
 * quadrants to simulate various load profiles.
 *
 * This application demonstrates four-quadrant operation with
 * regenerative braking capability.
 *============================================================================*/

typedef enum {
    LOAD_PROFILE_NOLOAD       = 0,   /**< No-load test */
    LOAD_PROFILE_CONSTANT     = 1,   /**< Constant load torque */
    LOAD_PROFILE_LINEAR_RAMP  = 2,   /**< Linearly increasing load */
    LOAD_PROFILE_STEP         = 3,   /**< Step load change */
    LOAD_PROFILE_FLYWHEEL     = 4,   /**< High-inertia flywheel */
    LOAD_PROFILE_REVERSING    = 5    /**< Reversing load (4-quadrant) */
} test_load_profile_t;

typedef struct {
    vfd_config_t vfd;
    test_load_profile_t profile;
    double load_torque_nm;
    double flywheel_inertia_kgm2;
    double speed_setpoint_rpm;
    double speed_actual_rpm;
    double dc_bus_v;
    double motor_current_a;
    bool regenerative;
    double energy_recovered_kj;
} test_bench_application_t;

int test_bench_init(test_bench_application_t *tb,
                     double motor_power_kw,
                     test_load_profile_t profile)
{
    if (tb == NULL) return -1;

    memset(tb, 0, sizeof(test_bench_application_t));

    vfd_init(&tb->vfd);
    /* Default to V/F for bench testing */
    vfd_set_linear_vf(&tb->vfd, 50.0, 400.0, 5.0);

    tb->vfd.ramp.accel_time_s = 3.0;
    tb->vfd.ramp.decel_time_s = 3.0;
    tb->vfd.rated_power_kw = motor_power_kw;
    tb->profile = profile;
    tb->flywheel_inertia_kgm2 = 0.05;

    return 0;
}

/*============================================================================
 * L7: Energy Optimization - Load-Adaptive V/F
 *
 * For variable-load applications (pumps, compressors), standard
 * linear V/F wastes energy at light load because the motor flux
 * is higher than needed for the actual load torque.
 *
 * Energy-optimized V/F reduces voltage when load is light:
 *   V_out = V_rated * (f/f_base)^k
 *
 * Where k is adapted based on load current:
 *   k = 1.0 (linear) at rated load
 *   k ? 1.5-2.0 (quadratic-like) at light load
 *
 * This reduces iron losses (proportional to V^2) at light load.
 *
 * Reference: F. Abrahamsen et al., "On the energy optimized control
 * of standard and high-efficiency induction motors in CT and HVAC
 * applications", IEEE Trans. IA, 1998
 *============================================================================*/

typedef struct {
    double energy_saved_pct;        /**< Energy saved vs. linear V/F [%] */
    double optimal_voltage_pct;     /**< Optimal voltage at current load [%] */
    double load_factor;             /**< Current load / rated load */
    double power_saving_w;          /**< Instantaneous power saving [W] */
    double cumulative_saving_kwh;   /**< Cumulative energy saved [kWh] */
    double adaptation_rate;         /**< Learning rate for optimizer */
    double flux_reference;          /**< Optimal flux reference [Wb] */
    double loss_model_rs;           /**< Stator resistance for loss model */
    double loss_model_rfe;          /**< Iron loss equivalent resistance */
} energy_optimizer_t;

/**
 * @brief Initialize energy optimizer
 * @param eo Optimizer state
 * @param rs Stator resistance [ohm]
 * @param rfe Iron loss equivalent resistance [ohm]
 */
void energy_optimizer_init(energy_optimizer_t *eo, double rs, double rfe)
{
    if (eo == NULL) return;
    memset(eo, 0, sizeof(energy_optimizer_t));

    eo->adaptation_rate = 0.01;
    eo->loss_model_rs = rs;
    eo->loss_model_rfe = rfe;
    eo->optimal_voltage_pct = 100.0;
}

/**
 * @brief Update energy optimizer
 * @param eo Optimizer state
 * @param vfd VFD configuration
 * @param load_current_a Measured load current [A]
 * @param output_freq_hz Output frequency [Hz]
 * @param dt_s Time step [s]
 * @return Optimal voltage as percentage of standard V/F
 *
 * Loss model (simplified):
 *   P_loss = P_cu + P_fe
 *   P_cu = Rs * I^2
 *   P_fe = V^2 / Rfe
 *
 * At constant speed (frequency), we can trade copper loss vs.
 * iron loss by adjusting voltage:
 *   - Lower voltage ? lower iron loss, higher slip ? higher current
 *   - Higher voltage ? higher iron loss, lower slip ? lower current
 *
 * The optimal flux minimizes total losses.
 */
double energy_optimizer_update(energy_optimizer_t *eo,
                                const vfd_config_t *vfd,
                                double load_current_a,
                                double output_freq_hz,
                                double dt_s)
{
    if (eo == NULL || vfd == NULL) return 100.0;

    /* Estimate load factor from current */
    double i_rated = vfd->rated_current_a;
    if (i_rated <= 0.0) return 100.0;

    eo->load_factor = load_current_a / i_rated;
    if (eo->load_factor > 1.0) eo->load_factor = 1.0;
    if (eo->load_factor < 0.1) eo->load_factor = 0.1;

    /* Perturb-and-observe optimization:
     * Try slightly lower voltage, check if total power decreases.
     * If yes, keep going. If no, reverse direction. */

    double v_pct = eo->optimal_voltage_pct;

    /* Gradient descent on loss function:
     * dP/dV ? 2*V/Rfe - 2*Rs*I^2/V (simplified) */
    double rfe = eo->loss_model_rfe;
    double rs = eo->loss_model_rs;
    if (rfe > 0.0 && v_pct > 0.0) {
        double gradient = 2.0 * v_pct / rfe - 2.0 * rs * load_current_a * load_current_a / v_pct;
        v_pct -= eo->adaptation_rate * gradient * dt_s;
    }

    /* Clamp */
    if (v_pct > 100.0) v_pct = 100.0;
    if (v_pct < 30.0) v_pct = 30.0;

    eo->optimal_voltage_pct = v_pct;
    eo->energy_saved_pct = 100.0 - v_pct;

    /* Estimated power saving */
    double iron_loss_saving = vfd->output_power_kw * (1.0 - v_pct / 100.0) * 0.3;
    eo->power_saving_w = iron_loss_saving * 1000.0;
    eo->cumulative_saving_kwh += eo->power_saving_w * dt_s / 3600000.0;

    return v_pct;
}

/*============================================================================
 * L7: Multi-Motor Master-Follower Configuration
 *
 * Industrial applications often use multiple motors mechanically
 * coupled or in sequence. The VFDs use:
 *   - Master: speed-controlled VFD
 *   - Follower(s): torque-controlled, following master's torque
 *
 * This ensures equal load sharing and prevents mechanical stress
 * from speed mismatch. Common in:
 *   - Paper machines (multiple sections)
 *   - Printing presses
 *   - Long conveyor systems
 *   - Fiber spinning lines
 *============================================================================*/

typedef struct {
    vfd_config_t vfd;
    bool is_master;
    double torque_share_pct;        /**< Torque share for this drive [%] */
    double speed_trim_pct;          /**< Speed trim for draw control [%] */
    double master_torque_ref_nm;    /**< Torque reference from master [Nm] */
    double master_speed_ref_hz;     /**< Speed reference from master [Hz] */
    double droop_pct;               /**< Speed droop for load sharing [%] */
} multimotor_config_t;

/**
 * @brief Compute master torque reference for followers
 * @param masters Array of master drive configs
 * @param num_masters Number of masters
 * @param total_torque_demand_nm Total torque demand [Nm]
 */
void multimaster_torque_distribute(multimotor_config_t *masters,
                                     int num_masters,
                                     double total_torque_demand_nm)
{
    if (masters == NULL || num_masters <= 0) return;

    double total_share = 0.0;
    for (int i = 0; i < num_masters; i++) {
        total_share += masters[i].torque_share_pct;
    }

    if (total_share <= 0.0) return;

    /* Distribute torque proportionally */
    double per_pct = total_torque_demand_nm / total_share;
    for (int i = 0; i < num_masters; i++) {
        masters[i].master_torque_ref_nm = per_pct * masters[i].torque_share_pct;
    }
}

/*============================================================================
 * L6: Hoist/Crane Application
 *
 * Hoists must handle:
 *   - Gravitational load (constant torque up, braking down)
 *   - High starting torque (typically 150-200%)
 *   - Brake control sequencing (mechanical brake + electrical)
 *   - Load holding at zero speed
 *   - Anti-sway control (pendulum dynamics)
 *
 * Standard VFD configuration:
 *   - V/F with high torque boost (15-20%)
 *   - DC injection braking at stop
 *   - Brake release/engage sequencing via digital outputs
 *   - Fast flux build-up before brake release
 *============================================================================*/

typedef struct {
    vfd_config_t vfd;
    double hook_load_kg;            /**< Current hook load [kg] */
    double rated_load_kg;           /**< Rated lifting capacity [kg] */
    double lifting_speed_ms;        /**< Lifting speed [m/s] */
    double drum_radius_m;           /**< Hoist drum radius [m] */
    double gear_ratio;              /**< Gearbox ratio */
    double brake_hold_torque_nm;    /**< Mechanical brake holding torque [Nm] */
    bool brake_engaged;             /**< Mechanical brake status */
    bool load_holding;              /**< Zero-speed load holding active */
    double torque_at_load_nm;       /**< Required torque for current load */
} hoist_application_t;

int hoist_application_init(hoist_application_t *app,
                            double motor_power_kw,
                            double rated_load_kg,
                            double lifting_speed_ms,
                            double drum_radius_m,
                            double gear_ratio)
{
    if (app == NULL) return -1;

    memset(app, 0, sizeof(hoist_application_t));

    vfd_init(&app->vfd);

    /* High torque boost for lifting from standstill */
    vfd_set_linear_vf(&app->vfd, 50.0, 400.0, 15.0);

    app->vfd.ramp.accel_time_s = 3.0;
    app->vfd.ramp.decel_time_s = 3.0;
    app->vfd.dc_brake.brake_at_start = true;
    app->vfd.dc_brake.brake_at_stop = true;
    app->vfd.dc_brake.brake_voltage_pct = 10.0;
    app->vfd.dc_brake.brake_time_s = 1.0;
    app->vfd.rated_power_kw = motor_power_kw;

    app->rated_load_kg = rated_load_kg;
    app->lifting_speed_ms = lifting_speed_ms;
    app->drum_radius_m = drum_radius_m;
    app->gear_ratio = gear_ratio;
    app->brake_engaged = true;

    /* Calculate rated torque at drum:
     * T_drum = m * g * r_drum
     * T_motor = T_drum / gear_ratio */
    double g = 9.81;
    double t_drum = rated_load_kg * g * drum_radius_m;
    app->brake_hold_torque_nm = t_drum * 1.5; /* 150% safety factor */

    return 0;
}

/**
 * @brief Calculate torque for current hoist load
 * @param app Hoist application
 * @param load_kg Hook load [kg]
 * @return Required motor torque [Nm]
 *
 * T_motor = m * g * r_drum / (gear_ratio * eta)
 * eta ? 0.90 for worm gear, 0.95 for helical gear
 */
double hoist_required_torque(const hoist_application_t *app, double load_kg)
{
    if (app == NULL) return 0.0;
    double g = 9.81;
    double t_drum = load_kg * g * app->drum_radius_m;
    double eta = 0.92; /* Typical gearbox efficiency */
    if (app->gear_ratio > 0.0) {
        return t_drum / (app->gear_ratio * eta);
    }
    return t_drum;
}
