/**
 * @file vfd_protection.c
 * @brief VFD protection mechanisms: fault detection, thermal model, brake chopper
 */

#include "vfd_protection.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

fault_severity_t fault_get_severity(vfd_fault_code_t code)
{
    switch (code) {
        case FAULT_NONE:              return FAULT_SEV_INFO;
        case FAULT_OVERCURRENT:       return FAULT_SEV_CRITICAL;
        case FAULT_SHORT_CIRCUIT:     return FAULT_SEV_CRITICAL;
        case FAULT_GROUND_FAULT:      return FAULT_SEV_CRITICAL;
        case FAULT_DC_OVERCURRENT:    return FAULT_SEV_CRITICAL;
        case FAULT_OVERVOLTAGE:       return FAULT_SEV_MAJOR;
        case FAULT_UNDERVOLTAGE:      return FAULT_SEV_MAJOR;
        case FAULT_INPUT_PHASE_LOSS:  return FAULT_SEV_MINOR;
        case FAULT_OUTPUT_PHASE_LOSS: return FAULT_SEV_MAJOR;
        case FAULT_DRIVE_OVERTEMP:    return FAULT_SEV_MAJOR;
        case FAULT_MOTOR_OVERTEMP:    return FAULT_SEV_MAJOR;
        case FAULT_IGBT_OVERTEMP:     return FAULT_SEV_CRITICAL;
        case FAULT_MOTOR_STALL:       return FAULT_SEV_MINOR;
        case FAULT_MOTOR_OVERLOAD:    return FAULT_SEV_MINOR;
        case FAULT_OVERSPEED:         return FAULT_SEV_MAJOR;
        case FAULT_ENCODER_LOSS:      return FAULT_SEV_MAJOR;
        case FAULT_SAFE_TORQUE_OFF:   return FAULT_SEV_CRITICAL;
        case FAULT_EMERGENCY_STOP:    return FAULT_SEV_CRITICAL;
        case FAULT_COMM_LOSS:         return FAULT_SEV_MINOR;
        case FAULT_DRIVE_INTERNAL:    return FAULT_SEV_CRITICAL;
        default:                      return FAULT_SEV_MAJOR;
    }
}

const char* fault_get_description(vfd_fault_code_t code)
{
    switch (code) {
        case FAULT_NONE:            return "No fault";
        case FAULT_OVERCURRENT:     return "Overcurrent - output current exceeded hardware trip level";
        case FAULT_SHORT_CIRCUIT:   return "Short circuit - phase-to-phase or phase-to-ground";
        case FAULT_GROUND_FAULT:    return "Ground fault - leakage current to earth";
        case FAULT_OVERVOLTAGE:     return "DC bus overvoltage - check deceleration time";
        case FAULT_UNDERVOLTAGE:    return "DC bus undervoltage - check input supply";
        case FAULT_INPUT_PHASE_LOSS: return "Input phase loss - check mains connection";
        case FAULT_DRIVE_OVERTEMP:  return "Drive overtemperature - check cooling fan";
        case FAULT_MOTOR_OVERTEMP:  return "Motor thermal overload - check load";
        case FAULT_IGBT_OVERTEMP:   return "IGBT junction overtemperature";
        case FAULT_MOTOR_STALL:     return "Motor stall - rotor locked";
        case FAULT_MOTOR_OVERLOAD:  return "Motor overload - sustained excessive current";
        case FAULT_OVERSPEED:       return "Overspeed - motor speed exceeded limit";
        case FAULT_ENCODER_LOSS:    return "Encoder feedback loss";
        case FAULT_SAFE_TORQUE_OFF: return "Safe Torque Off activated";
        case FAULT_EMERGENCY_STOP:  return "Emergency stop activated";
        case FAULT_COMM_LOSS:       return "Communication loss";
        default:                    return "Unknown fault";
    }
}

int fault_mask_to_string(uint32_t fault_mask, char *buf, size_t buf_size)
{
    if (buf == NULL || buf_size == 0) return 0;
    if (fault_mask == 0) {
        return snprintf(buf, buf_size, "No faults");
    }
    int written = 0;
    uint32_t mask = fault_mask;
    for (int bit = 0; bit < 32 && written < (int)buf_size - 1; bit++) {
        if (mask & (1u << bit)) {
            int n = snprintf(buf + written, buf_size - written, "%sF%02d ",
                             written > 0 ? "" : "", bit + 1);
            written += n;
        }
    }
    return written;
}

void protection_init(protection_engine_t *pe, double rated_current_a,
                      double rated_voltage_v, double dc_bus_nominal_v)
{
    if (pe == NULL) return;
    memset(pe, 0, sizeof(protection_engine_t));
    pe->overcurrent.instantaneous_trip_a = rated_current_a * 2.5;
    pe->overcurrent.software_trip_a = rated_current_a * 1.5;
    pe->overcurrent.sw_trip_delay_s = 60.0;
    pe->overcurrent.stall_current_a = rated_current_a * 1.2;
    pe->overcurrent.stall_delay_s = 5.0;
    pe->overcurrent.ground_fault_thresh_a = rated_current_a * 0.5;
    pe->voltage.dc_overvoltage_v = dc_bus_nominal_v * 1.4;
    pe->voltage.dc_undervoltage_v = dc_bus_nominal_v * 0.55;
    pe->voltage.dc_brake_activate_v = dc_bus_nominal_v * 1.25;
    pe->voltage.overvoltage_delay_s = 0.5;
    pe->voltage.input_phase_loss_pct = 15.0;
    pe->warnings.current_warning_pct = 110.0;
    pe->warnings.temp_warning_c = 80.0;
    pe->warnings.overload_warning_pct = 90.0;
    motor_thermal_init(&pe->motor_thermal, rated_current_a, 600.0, 1200.0, 1.15, 0.01);
}

/* Protection monitoring cycle */
uint32_t protection_step(protection_engine_t *pe,
                          double i_a, double i_b, double i_c,
                          double v_dc, double temp_heatsink,
                          double output_freq, bool motor_running,
                          double dt_s)
{
    if (pe == NULL) return 0;
    uint32_t new_faults = 0;
    double i_rms = sqrt((i_a*i_a + i_b*i_b + i_c*i_c) / 3.0);

    /* Instantaneous overcurrent */
    if (i_a > pe->overcurrent.instantaneous_trip_a ||
        i_b > pe->overcurrent.instantaneous_trip_a ||
        i_c > pe->overcurrent.instantaneous_trip_a) {
        new_faults |= FAULT_OVERCURRENT;
    }

    /* Software overcurrent with time delay */
    if (i_rms > pe->overcurrent.software_trip_a) {
        pe->overcurrent_timer_s += dt_s;
        if (pe->overcurrent_timer_s > pe->overcurrent.sw_trip_delay_s)
            new_faults |= FAULT_MOTOR_OVERLOAD;
    } else {
        pe->overcurrent_timer_s *= 0.99;
        if (pe->overcurrent_timer_s < 0.0) pe->overcurrent_timer_s = 0.0;
    }

    /* Stall detection */
    if (i_rms > pe->overcurrent.stall_current_a && output_freq < 2.0 && motor_running) {
        pe->stall_timer_s += dt_s;
        if (pe->stall_timer_s > pe->overcurrent.stall_delay_s)
            new_faults |= FAULT_MOTOR_STALL;
    } else {
        pe->stall_timer_s = 0.0;
    }

    /* DC bus overvoltage */
    if (v_dc > pe->voltage.dc_overvoltage_v) {
        pe->overvoltage_timer_s += dt_s;
        if (pe->overvoltage_timer_s > pe->voltage.overvoltage_delay_s)
            new_faults |= FAULT_OVERVOLTAGE;
    } else {
        pe->overvoltage_timer_s = 0.0;
    }

    /* DC bus undervoltage */
    if (v_dc < pe->voltage.dc_undervoltage_v && motor_running)
        new_faults |= FAULT_UNDERVOLTAGE;

    /* Heatsink overtemperature */
    if (temp_heatsink > 95.0)
        new_faults |= FAULT_DRIVE_OVERTEMP;

    /* Motor thermal model */
    double thermal_state = motor_thermal_update(&pe->motor_thermal, i_rms, motor_running, dt_s);
    if (thermal_state >= 1.0)
        new_faults |= FAULT_MOTOR_OVERTEMP;

    /* Update active faults and record history */
    pe->active_faults |= new_faults;
    if (new_faults != 0) {
        fault_record_t rec;
        memset(&rec, 0, sizeof(rec));
        rec.code = new_faults;
        rec.output_freq_at_fault = output_freq;
        rec.output_current_at_fault = i_rms;
        rec.dc_bus_at_fault = v_dc;
        rec.temp_at_fault = temp_heatsink;
        pe->fault_history[pe->fault_history_index] = rec;
        pe->fault_history_index = (pe->fault_history_index + 1) % 16;
    }

    return new_faults;
}

bool protection_fault_reset(protection_engine_t *pe)
{
    if (pe == NULL) return false;
    if (pe->motor_thermal.thermal_state > pe->motor_thermal.reset_threshold)
        return false;
    pe->active_faults = 0;
    pe->overcurrent_timer_s = 0.0;
    pe->overvoltage_timer_s = 0.0;
    pe->stall_timer_s = 0.0;
    return true;
}

bool protection_can_start(const protection_engine_t *pe)
{
    if (pe == NULL) return false;
    return (pe->active_faults == 0 && !pe->sto.sto_active);
}

/* Motor Thermal Model (I2t) */
void motor_thermal_init(motor_thermal_model_t *mtm, double rated_current_a,
                         double heating_tau_s, double cooling_tau_s,
                         double service_factor, double ts_s)
{
    if (mtm == NULL) return;
    memset(mtm, 0, sizeof(motor_thermal_model_t));
    mtm->thermal_state = 0.0;
    mtm->heating_tau_s = heating_tau_s;
    mtm->cooling_tau_s = cooling_tau_s;
    mtm->current_rated_a = rated_current_a;
    mtm->overload_factor = service_factor;
    mtm->trip_threshold = 1.0;
    mtm->reset_threshold = 0.8;
    mtm->sample_time_s = ts_s;
}

double motor_thermal_update(motor_thermal_model_t *mtm, double motor_current_a,
                             bool motor_running, double dt_s)
{
    if (mtm == NULL || dt_s <= 0.0) return 0.0;
    double i_pu = motor_current_a / mtm->current_rated_a;
    double tau = motor_running ? mtm->heating_tau_s : mtm->cooling_tau_s;
    double i2 = i_pu * i_pu;
    if (tau > 0.0)
        mtm->thermal_state += (dt_s / tau) * (i2 - mtm->thermal_state);
    if (mtm->thermal_state < 0.0) mtm->thermal_state = 0.0;
    mtm->motor_running = motor_running;
    return mtm->thermal_state;
}

/* IGBT Thermal Model */
void igbt_thermal_init(igbt_thermal_model_t *itm,
                        const double rth_jc_kw[4], const double tau_s[4],
                        double v_ce0, double r_ce)
{
    if (itm == NULL) return;
    memset(itm, 0, sizeof(igbt_thermal_model_t));
    for (int i = 0; i < 4; i++) {
        itm->rth_jc_kw[i] = rth_jc_kw[i];
        itm->tau_thermal_s[i] = tau_s[i];
    }
    itm->conduction_loss_v0 = v_ce0;
    itm->conduction_loss_r_on_ohm = r_ce;
    itm->switching_loss_j = 0.005; /* 5 mJ default */
}

double igbt_thermal_update(igbt_thermal_model_t *itm,
                            double i_a, double i_b, double i_c,
                            double duty_a, double duty_b, double duty_c,
                            double f_sw, double v_dc,
                            double heat_temp, double dt_s)
{
    if (itm == NULL) return 0.0;
    double i_avg = (fabs(i_a) + fabs(i_b) + fabs(i_c)) / 3.0;
    double i_rms = i_avg * 1.05;
    double p_cond = itm->conduction_loss_v0 * i_avg +
                    itm->conduction_loss_r_on_ohm * i_rms * i_rms;
    double p_sw = itm->switching_loss_j * f_sw * (i_avg / 10.0);
    if (i_avg < 1.0) p_sw *= (i_avg / 1.0);
    itm->power_loss_w = p_cond + p_sw;
    itm->heatsink_temp_c = heat_temp;
    double junction_rise = 0.0;
    for (int i = 0; i < 4; i++) {
        if (itm->tau_thermal_s[i] > 0.0) {
            double alpha = dt_s / (itm->tau_thermal_s[i] + dt_s);
            itm->temp_rise_states[i] = (1.0 - alpha) * itm->temp_rise_states[i] +
                                       alpha * itm->power_loss_w * itm->rth_jc_kw[i];
            junction_rise += itm->temp_rise_states[i];
        }
    }
    itm->junction_temp_c = heat_temp + junction_rise;
    return itm->junction_temp_c;
}

/* Brake Chopper */
void brake_chopper_init(brake_chopper_t *bc, double activate_v,
                         double deactivate_v, double r_ohm, double power_kw)
{
    if (bc == NULL) return;
    memset(bc, 0, sizeof(brake_chopper_t));
    bc->activate_voltage_v = activate_v;
    bc->deactivate_voltage_v = deactivate_v;
    bc->resistor_ohm = r_ohm;
    bc->resistor_power_kw = power_kw;
    bc->max_duty_cycle = 0.8;
    bc->min_on_time_s = 0.001;
    bc->thermal_tau_s = 60.0;
    bc->resistor_temp_limit_c = 200.0;
}

double brake_chopper_update(brake_chopper_t *bc, double v_dc, double dt_s)
{
    if (bc == NULL) return 0.0;
    if (!bc->brake_active && v_dc >= bc->activate_voltage_v)
        bc->brake_active = true;
    else if (bc->brake_active && v_dc <= bc->deactivate_voltage_v)
        bc->brake_active = false;
    if (bc->brake_active && bc->resistor_ohm > 0.0) {
        double v_margin = v_dc - bc->deactivate_voltage_v;
        double v_range = bc->activate_voltage_v - bc->deactivate_voltage_v;
        if (v_range > 0.0) {
            bc->duty_cycle = v_margin / v_range;
            if (bc->duty_cycle > bc->max_duty_cycle)
                bc->duty_cycle = bc->max_duty_cycle;
            if (bc->duty_cycle < 0.05) bc->duty_cycle = 0.05;
        }
        double p_brake = v_dc * v_dc / bc->resistor_ohm * bc->duty_cycle;
        bc->energy_dissipated_kj += p_brake * dt_s / 1000.0;
        double p_kw = p_brake / 1000.0;
        if (bc->thermal_tau_s > 0.0 && bc->resistor_power_kw > 0.0) {
            double thermal_in = p_kw / bc->resistor_power_kw;
            bc->resistor_temp_est_c += (dt_s / bc->thermal_tau_s) *
                (thermal_in * bc->resistor_temp_limit_c - bc->resistor_temp_est_c);
            if (bc->resistor_temp_est_c < 25.0) bc->resistor_temp_est_c = 25.0;
        }
    } else {
        bc->duty_cycle = 0.0;
        if (bc->thermal_tau_s > 0.0)
            bc->resistor_temp_est_c += (dt_s / bc->thermal_tau_s) * (25.0 - bc->resistor_temp_est_c);
    }
    return bc->duty_cycle;
}

/* Safety Functions */
void sto_init(safe_torque_off_t *sto)
{
    if (sto == NULL) return;
    memset(sto, 0, sizeof(safe_torque_off_t));
    sto->sto_activation_time_us = 100;
}

bool sto_update(safe_torque_off_t *sto, bool ch_a, bool ch_b)
{
    if (sto == NULL) return true;
    sto->sto_channel_a = ch_a;
    sto->sto_channel_b = ch_b;
    sto->sto_active = !(ch_a && ch_b);
    sto->sto_feedback_ok = (ch_a == ch_b);
    return sto->sto_active;
}

void ss1_init(safe_stop1_t *ss1, double decel_time_s, double safe_speed_hz,
               double max_stop_time_s)
{
    if (ss1 == NULL) return;
    memset(ss1, 0, sizeof(safe_stop1_t));
    ss1->decel_ramp_s = decel_time_s;
    ss1->safe_speed_hz = safe_speed_hz;
    ss1->max_stop_time_s = max_stop_time_s;
}

bool ss1_update(safe_stop1_t *ss1, double current_speed_hz, double dt_s)
{
    if (ss1 == NULL) return true;
    if (!ss1->ss1_active) return false;
    return (current_speed_hz <= ss1->safe_speed_hz);
}
