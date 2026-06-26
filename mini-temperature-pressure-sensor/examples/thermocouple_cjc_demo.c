/**
 * @example thermocouple_cjc_demo.c
 * @brief Demonstrates thermocouple measurement with cold junction compensation.
 *
 * This example shows a complete Type K thermocouple measurement chain:
 *   - Hot junction at furnace temperature (800 deg C)
 *   - Cold junction at ambient temperature (23 deg C, measured by thermistor)
 *   - CJC calculation to recover true hot junction temperature
 *   - Uncertainty analysis of cold junction measurement
 *
 * This is the canonical L6 problem: furnace temperature measurement.
 *
 * Build: gcc -std=c11 -I../include -o tc_example thermocouple_cjc_demo.c ../src/*.c -lm
 */

#include <stdio.h>
#include <math.h>
#include "sensor_types.h"
#include "temperature_thermocouple.h"
#include "temperature_thermistor.h"

int main(void)
{
    printf("==========================================================\n");
    printf("  Thermocouple Cold Junction Compensation Demo\n");
    printf("  Type K, Furnace Temperature Measurement\n");
    printf("==========================================================\n\n");

    /* ── Scenario: Steel heat treatment furnace ── */
    double t_hot_true = 800.0;    /* Actual furnace temperature */
    double t_cold      = 23.0;    /* Ambient temperature at TC terminals */
    double t_cold_err  = 0.1;     /* Thermistor accuracy for CJC */

    printf("Scenario: Steel heat treatment furnace\n");
    printf("  Hot junction (furnace): %.1f deg C\n", t_hot_true);
    printf("  Cold junction (ambient): %.1f deg C\n", t_cold);
    printf("  CJC sensor accuracy: +/-%.1f deg C\n\n", t_cold_err);

    /* ── Get Type K ITS-90 table ── */
    const tc_its90_table_t *tc = tc_get_table(TEMP_SENSOR_TC_TYPE_K);
    if (tc == NULL) {
        printf("ERROR: Cannot load Type K table\n");
        return 1;
    }
    printf("Thermocouple: Type K (NiCr-NiAl)\n");
    printf("  Range: %.0f to %.0f deg C\n", tc->t_range_min, tc->t_range_max);

    /* ── EMF computation ── */
    double emf_hot  = tc_emf_from_temperature(tc, t_hot_true);
    double emf_cold = tc_emf_from_temperature(tc, t_cold);
    double emf_measured = emf_hot - emf_cold;

    printf("  E(T_hot, 0) = %.4f mV\n", emf_hot);
    printf("  E(T_cold, 0) = %.4f mV\n", emf_cold);
    printf("  E_measured = %.4f mV\n\n", emf_measured);

    /* ── CJC: recover hot junction temperature ── */
    double t_recovered = tc_cold_junction_compensation(tc, emf_measured, t_cold);
    printf("CJC Recovery:\n");
    printf("  Recovered T_hot = %.3f deg C\n", t_recovered);
    printf("  Error = %.4f deg C\n\n", fabs(t_recovered - t_hot_true));

    /* ── Seebeck coefficient at hot junction ── */
    double seebeck_hot = tc_seebeck_coefficient(tc, t_hot_true);
    printf("Seebeck coefficient at %.0f deg C: %.2f uV/deg C\n",
           t_hot_true, seebeck_hot);

    /* ── Seebeck coefficient at cold junction ── */
    double seebeck_cold = tc_seebeck_coefficient(tc, t_cold);
    printf("Seebeck coefficient at %.0f deg C: %.2f uV/deg C\n\n",
           t_cold, seebeck_cold);

    /* ── Cold junction uncertainty analysis ── */
    printf("─── Uncertainty Analysis ───\n");
    printf("Cold junction temperature uncertainty: +/-%.2f deg C\n", t_cold_err);

    /* EMF error from CJC. */
    double emf_err = tc_cj_uncertainty(tc, t_cold, t_cold_err);
    printf("  -> EMF uncertainty: %.4f mV\n", emf_err);

    /* Approximate temperature error at hot end.
     * dT_hot = dEMF / S(T_hot) */
    double temp_err = emf_err * 1e3 / seebeck_hot;
    printf("  -> Temperature error at hot end: %.3f deg C\n\n", temp_err);

    /* ── Type comparison for this application ── */
    printf("─── Thermocouple Type Comparison (800 deg C service) ───\n");
    temp_sensor_type_t types[] = {
        TEMP_SENSOR_TC_TYPE_K, TEMP_SENSOR_TC_TYPE_J,
        TEMP_SENSOR_TC_TYPE_N, TEMP_SENSOR_TC_TYPE_E,
        TEMP_SENSOR_TC_TYPE_R, TEMP_SENSOR_TC_TYPE_S,
        TEMP_SENSOR_TC_TYPE_B
    };
    const char *names[] = {"K", "J", "N", "E", "R", "S", "B"};
    double se_max[] = {1372.0, 1200.0, 1300.0, 1000.0, 1768.1, 1768.1, 1820.0};

    for (int i = 0; i < 7; i++) {
        int score = tc_suitability_score(types[i], t_hot_true, 1.0);
        const tc_its90_table_t *t = tc_get_table(types[i]);
        double se = tc_emf_from_temperature(t, t_hot_true);
        printf("  Type %s: EMF=%.3fmV, Score=%d/10, Max=%d C\n",
               names[i], se, score, (int)se_max[i]);
    }

    printf("\n==========================================================\n");
    printf("  Key insight: CJC accuracy directly impacts measurement.\n");
    printf("  A 0.1 deg C CJC error at 23 deg C causes ~0.1 deg C\n");
    printf("  error at 800 deg C for Type K (S_hot ~ S_cold).\n");
    printf("==========================================================\n");

    return 0;
}
