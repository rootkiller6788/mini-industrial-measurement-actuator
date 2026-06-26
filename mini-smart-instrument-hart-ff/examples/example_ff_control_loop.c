/**
 * @file    example_ff_control_loop.c
 * @brief   FF Control Loop with AI-PID-AO -- L6 End-to-End Example
 *
 * Demonstrates a complete Foundation Fieldbus control loop:
 *   Transducer Block (Pressure) -> AI Block -> PID Block -> AO Block -> Valve TB
 *
 * This example maps to L6 (Canonical Problems):
 *   "Temperature/pressure/level cascade control with FF blocks"
 *
 * Build: make examples
 * Run:   ./example_ff_control_loop
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../include/smart_instrument.h"
#include "../include/foundation_fieldbus.h"
#include "../include/transducer_block.h"

int main(void) {
    printf("\n========================================\n");
    printf("  FF Pressure Control Loop -- AI->PID->AO\n");
    printf("========================================\n\n");

    /* Step 1: Configure Transducer Block (Pressure sensor) */
    tb_pressure_t pressure_tb;
    tb_pressure_init(&pressure_tb, SENSOR_TYPE_PRESSURE_GAUGE,
                     0.0, 2000.0, UNIT_KPA);

    printf("Transducer Block: Pressure (0-2000 kPa)\n");
    printf("  Calibrated : %s\n", pressure_tb.cal.is_calibrated ? "yes" : "no");
    printf("  Zero Offset: %.2f\n", pressure_tb.cal.zero_offset);
    printf("  Gain Factor: %.4f\n", pressure_tb.cal.gain_factor);
    printf("\n");

    /* Step 2: Configure AI Function Block */
    ff_function_block_config_t ai_fb;
    ff_function_block_init(&ai_fb, FF_FB_AI);
    ai_fb.target_mode = FF_MODE_AUTO;
    ai_fb.actual_mode = FF_MODE_AUTO;
    strncpy(ai_fb.block_tag, "AI_PT201", FF_TAG_LEN);

    /* AI scaling: Raw 4-20mA -> Engineering 0-2000 kPa */
    float xd_low = 4.0f, xd_high = 20.0f;
    float out_low = 0.0f, out_high = 2000.0f;

    printf("AI Block: PT201\n");
    printf("  XD Scale: %.1f-%.1f mA\n", (double)xd_low, (double)xd_high);
    printf("  OUT Scale: %.1f-%.1f kPa\n", (double)out_low, (double)out_high);
    printf("\n");

    /* Step 3: Configure PID Block */
    ff_function_block_config_t pid_fb;
    ff_function_block_init(&pid_fb, FF_FB_PID);
    pid_fb.target_mode = FF_MODE_AUTO;
    pid_fb.actual_mode = FF_MODE_AUTO;
    strncpy(pid_fb.block_tag, "PID_PC201", FF_TAG_LEN);

    float Kp = 2.5f;
    float Ti = 30.0f;    /* Integral time (seconds) */
    float Td = 5.0f;     /* Derivative time (seconds) */
    float SP = 1000.0f;  /* Setpoint: control at 1000 kPa */

    printf("PID Block: PC201\n");
    printf("  Setpoint  : %.1f kPa\n", (double)SP);
    printf("  Kp = %.1f, Ti = %.1f sec, Td = %.1f sec\n",
           (double)Kp, (double)Ti, (double)Td);
    printf("  Mode      : AUTO\n");
    printf("\n");

    /* Step 4: Configure AO Block */
    ff_function_block_config_t ao_fb;
    ff_function_block_init(&ao_fb, FF_FB_AO);
    ao_fb.target_mode = FF_MODE_CAS;  /* Cascade from PID */
    ao_fb.actual_mode = FF_MODE_CAS;
    strncpy(ao_fb.block_tag, "AO_PV201", FF_TAG_LEN);

    float ao_out_low = 0.0f, ao_out_high = 100.0f;  /* 0-100% valve command */
    float rate_limit = 5.0f;  /* Max 5%/sec rate */

    printf("AO Block: PV201 (Valve Positioner)\n");
    printf("  OUT Scale: %.1f-%.1f %%\n", (double)ao_out_low, (double)ao_out_high);
    printf("  Rate Limit: %.1f %%/sec\n", (double)rate_limit);
    printf("\n");

    /* Step 5: Run the control loop for several cycles */
    printf("Running Control Loop (0.5 sec per cycle)...\n");
    printf("-----------------------------------------------------------\n");
    printf("  Cycle | Raw(mA) | PV(kPa)  | Error  | PID Out | Valve%%\n");
    printf("-----------------------------------------------------------\n");

    /* Simulated process: a pressure vessel with a disturbance */
    float process_pressure = 800.0f;  /* Starting below setpoint */
    float valve_position = 50.0f;     /* Valve starts at 50% open */
    float pid_integral = 0.0f;
    float pid_prev_error = 0.0f;
    float dt = 0.5f;  /* 500 ms execution period */

    /* Simulate process dynamics: simplified first-order + gain
       Pressure[k+1] = Pressure[k] + (Valve% * 20 - Pressure[k]) * dt/Tau
       where Valve% drives pressure with gain 20 kPa/%, Tau = 5 sec */
    float tau_process = 5.0f;   /* Process time constant */
    float valve_gain = 20.0f;   /* 20 kPa per % valve opening */

    for (int cycle = 0; cycle < 20; cycle++) {
        /* 1. Simulate raw sensor reading (simplified: pressure -> mA) */
        float raw_mA = 4.0f + (process_pressure / 2000.0f) * 16.0f;

        /* 2. AI Block: scale raw to engineering */
        float pv = ff_ai_block_execute(raw_mA, xd_low, xd_high, out_low, out_high);

        /* 3. PID Block: compute control action */
        float error = SP - pv;
        float pid_out = ff_pid_block_execute(SP, pv, Kp, Ti, Td, dt,
                                             &pid_integral, &pid_prev_error);

        /* 4. AO Block: limit rate and convert to 0-100% */
        float new_valve = ff_ao_block_execute(pid_out * 0.05f,  /* Scale to 0-100 */
                                              ao_out_low, ao_out_high,
                                              rate_limit, valve_position, dt);

        /* 5. Update process */
        float process_input = new_valve * valve_gain;
        process_pressure += (process_input - process_pressure) * (dt / tau_process);
        valve_position = new_valve;

        printf("  %3d   | %6.2f   | %7.1f  | %+6.1f  | %7.1f  | %5.1f%%\n",
               cycle+1, (double)raw_mA, (double)pv, (double)error,
               (double)pid_out, (double)new_valve);
    }

    printf("-----------------------------------------------------------\n\n");

    printf("Final State:\n");
    printf("  Process Pressure : %.1f kPa (SP: %.1f kPa)\n",
           (double)process_pressure, (double)SP);
    printf("  Valve Position   : %.1f %%\n", (double)valve_position);
    printf("  Steady Error     : %.1f kPa\n", (double)(SP - process_pressure));
    printf("\n");

    printf("========================================\n");
    printf("  Control Loop Demo Complete\n");
    printf("========================================\n\n");

    return 0;
}
