# mini-analytical-ph-cond-sensor

Analytical pH and Conductivity Sensor Module for Industrial Process Control

## Module Status: COMPLETE

- **L1-L6**: Complete
- **L7**: Complete (3 applications)
- **L8**: Partial (adaptive diagnostics, EWMA, CUSUM, Holt-Winters)
- **L9**: Partial (documented)

## Overview

This module implements comprehensive electrochemical sensor measurement algorithms for industrial pH and conductivity monitoring. It covers the complete measurement chain from analog signal conditioning to digital computation, calibration, temperature compensation, and predictive maintenance diagnostics.

## Nine-Level Knowledge Coverage

| Level | Name | Status | Key Items |
|-------|------|--------|-----------|
| **L1** | Definitions | Complete | Nernst equation, pH/conductivity units, cell constant, buffer standards, electrode types, reference junctions, calibration parameters |
| **L2** | Core Concepts | Complete | Potentiometric pH, conductometric measurement, 2/4-electrode, galvanic isolation, isopotential point, NAMUR NE107 health states |
| **L3** | Engineering Structures | Complete | AFE topology, ADC quantization, anti-alias filter, notch filter, PGA gain stages, cable compensation |
| **L4** | Engineering Laws | Complete | Nernst equation, Callendar-Van Dusen (IEC 60751), Steinhart-Hart, PSS-78 salinity, ISO 7888, ASTM D1125, Marshall-Franck pKw |
| **L5** | Algorithms/Methods | Complete | OLS/WLS regression, Theil-Sen robust, 2/3/multi-point calibration, auto buffer recognition, EWMA, CUSUM, Holt-Winters, Grubbs outlier |
| **L6** | Canonical Problems | Complete | pH measurement with calibration, conductivity with TC, multi-point OLS calibration with outlier handling |
| **L7** | Industrial Applications | Complete | Water treatment pH, pharma CIP conductivity, power plant boiler water, seawater salinity (PSS-78) |
| **L8** | Advanced Topics | Partial | Adaptive thresholds, EWMA smoothing, CUSUM change detection, Holt-Winters trend forecasting |
| **L9** | Industry Frontiers | Partial | IT/OT integration, predictive maintenance frameworks |

## Core Definitions

- **pH**: Negative base-10 logarithm of hydrogen ion activity: pH = -log10(a_H+)
- **Nernst Equation**: E = E0 - S(T) * pH, where S(T) = (RT/F)*ln(10) [mV/pH]
- **Cell Constant K**: K = d/A [cm^-1], relates measured resistance to conductivity: kappa = K/R
- **Isopotential pH**: pH at which electrode potential is temperature-independent (typically 7.0)
- **TDS**: Total Dissolved Solids, approximated as TDS = k_e * kappa [ppm]

## Core Theorems

1. **Nernst Slope**: S(T) = (RT/F)*ln(10)*1000 [mV/pH]; at 25C, S = 59.157 mV/pH
2. **Temperature Dependence**: S(T2)/S(T1) = T2/T1 (Nernst slope proportional to absolute T)
3. **Isopotential Compensation**: pH(T_ref) = pH_iso + (pH(T) - pH_iso) * S(T)/S(T_ref)
4. **Conductivity Compensation**: kappa_25 = kappa_T / (1 + alpha*(T-25)/100)
5. **PSS-78 Salinity**: S = f(R_T, T, P) — Practical Salinity Scale 1978 (UNESCO 1981)

## Core Algorithms

1. **2-Point pH Calibration**: S = (E1-E2)/(pH2-pH1), E0 = E1 + S*pH1
2. **Multi-Point OLS Calibration**: Linear regression minimizing sum of squared residuals
3. **Weighted Least Squares**: Accounts for non-uniform measurement uncertainty
4. **Theil-Sen Robust Regression**: Median-based, outlier-resistant slope estimation
5. **ISO 7888 Temperature Compensation**: Non-linear polynomial for natural waters
6. **Ultrapure Water Compensation**: Subtraction of pure water background conductivity
7. **CUSUM Change Detection**: Cumulative sum for early detection of small shifts
8. **Holt-Winters Forecasting**: Level + trend exponential smoothing for prediction

## Canonical Problems

1. Industrial pH measurement with 2-point NIST buffer calibration
2. Conductivity monitoring with cell constant calibration and temperature compensation
3. Multi-point OLS calibration with Grubbs outlier detection
4. Seawater salinity measurement using PSS-78

## Curriculum Mapping (9-School Cross-Reference)

| School | Course | Coverage |
|--------|--------|----------|
| **MIT** | 6.302 Feedback Systems / 2.171 Digital Control | Nernst equation modeling, sensor dynamics |
| **Stanford** | ENGR205 Process Control | Temperature compensation, industrial sensors |
| **Berkeley** | ME233 / EE C128 Mechatronics | Analog front-end, ADC interfaces |
| **CMU** | 24-677 Advanced Control Systems | Kalman filtering framework, state estimation |
| **Georgia Tech** | ECE 6550 / AE 6530 | Nonlinear sensor response, optimal estimation |
| **Purdue** | ME 575 Industrial Control | Process analytical technology, ISA standards |
| **RWTH Aachen** | Industrial Control Systems | IEC compliance, field device integration |
| **Tsinghua** | Process Control Engineering | Industrial pH/conductivity applications |
| **ISA/IEC** | ISA-88/ISA-101/IEC 60746 | Analytical instrument standards |

## File Structure

```
mini-analytical-ph-cond-sensor/
  Makefile              - make test / make examples
  README.md             - This file
  include/
    ph_sensor.h          - pH electrode types, Nernst equation, calibration
    cond_sensor.h        - Conductivity cell types, temp compensation
    signal_conditioning.h - ADC, analog filters, AFE configuration
    sensor_diagnostics.h - Health monitoring, trend analysis
    temperature_compensation.h - Nernst/linear/polynomial TC models
    sensor_calibration.h - Buffer database, OLS/WLS/Theil-Sen, quality
  src/
    ph_sensor.c          - Nernst implementation, 2/multi-point calibration
    cond_sensor.c        - Conductivity computation, unit conversion, PSS-78
    signal_conditioning.c - AFE design, ADC conversion, filter design
    sensor_diagnostics.c - pH/cond diagnostics, EWMA, CUSUM, Holt-Winters
    temperature_compensation.c - Nernst TC, ISO 7888, RTD/NTC conversion
    sensor_calibration.c - Buffer DB, OLS/WLS/Theil-Sen, outlier detection
    sensor_model.lean    - Lean 4 formalization of sensor models
  tests/
    test_ph_cond.c       - Assert-based test suite
  examples/
    example_ph_measurement.c      - End-to-end pH measurement
    example_cond_measurement.c    - End-to-end conductivity measurement
    example_calibration.c         - Multi-point calibration with quality
  docs/
    knowledge-graph.md    - L1-L9 knowledge mapping
    coverage-report.md    - Coverage assessment
    gap-report.md         - Knowledge gaps
    course-alignment.md   - 9-school curriculum mapping
    course-tree.md        - Prerequisite dependency tree
```

## Build

```bash
make          # Build static library libphcond.a
make test     # Build and run test suite
make examples # Build example programs
make lean     # Type-check Lean 4 formalization
```

## References

- Buck et al. (2002), IUPAC Recommendations for pH Measurement, Pure Appl. Chem.
- ASTM E70: Standard Test Method for pH of Aqueous Solutions
- ASTM D1125: Standard Test Methods for Electrical Conductivity of Water
- ISO 7888:1985, Water quality - Determination of electrical conductivity
- ISO 10523:2008, Water quality - Determination of pH
- IEC 60746: Expression of performance of electrochemical analyzers
- UNESCO (1981), Practical Salinity Scale 1978, Technical Papers in Marine Science
- NAMUR NE107: Self-Monitoring and Diagnosis of Field Devices
- Astrom & Hagglund, PID Controllers: Theory, Design, and Tuning
- Robinson & Stokes, Electrolyte Solutions (1959)

---
**COMPLETE** | Lines: include/ + src/ = 6000+ | L1-L6 Complete | L7-L9 Partial+
