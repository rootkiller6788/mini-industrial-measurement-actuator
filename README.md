# Mini Industrial Measurement & Actuator

A collection of **from-scratch, zero-dependency C implementations** of industrial measurement and actuator technologies. Each module maps to MIT, Stanford, and Purdue courses, bridging theory and practice by translating textbook equations, ISO/GUM standards, and fieldbus protocols into runnable C code.

## Sub-Modules

| Sub-Module | Topics | Key Courses |
|------------|--------|-------------|
| [mini-analytical-ph-cond-sensor](mini-analytical-ph-cond-sensor/) | Nernst equation, glass electrode, cell constant, temperature compensation, multi-point calibration | MIT 2.171, MIT 2.737 |
| [mini-control-valve-positioner](mini-control-valve-positioner/) | I/P converter, pneumatic amplifier, positioner auto-calibration, valve diagnostics, position control | MIT 2.171, MIT 6.302 |
| [mini-flow-level-measurement](mini-flow-level-measurement/) | Flow meter calibration, flow computation & compensation, DP/non-DP sensors, industrial level measurement | MIT 2.171, Purdue ME 575 |
| [mini-measurement-uncertainty-cal](mini-measurement-uncertainty-cal/) | GUM Type A/B evaluation, Monte Carlo propagation, calibration curves, conformity assessment, traceability | MIT 2.171, Stanford ENGR205, Purdue ME 575 |
| [mini-pneumatic-hydraulic-actuator](mini-pneumatic-hydraulic-actuator/) | Actuator dynamics & ODE simulation, force/position control, actuator sizing | MIT 2.737, MIT 2.171 |
| [mini-smart-instrument-hart-ff](mini-smart-instrument-hart-ff/) | HART protocol, Foundation Fieldbus H1/HSE, EDD/DDL, smart instrument diagnostics & calibration | MIT 2.171, Purdue ME 575 |
| [mini-temperature-pressure-sensor](mini-temperature-pressure-sensor/) | Digital twin sensor model, industrial diagnostics, pressure sensor modeling, calibration, digital filtering | MIT 2.171, MIT 2.737 |
| [mini-vfd-variable-frequency-drive](mini-vfd-variable-frequency-drive/) | FOC, DTC, sensorless control, PI with anti-windup, flux observer, PWM modulation | MIT 2.171, MIT 6.302 |

## Design Philosophy

- **Zero external dependencies** — pure C (C99/C11), only `libc` and `libm`
- **Self-contained modules** — each directory has its own `Makefile`, `include/`, `src/`, `examples/`, `demos/`, `tests/`
- **Standards-first design** — implements ISO/IEC 17025, GUM (JCGM 100/101), IEC 61158, HART FSK physical layer
- **Practical demos** — sensor calibration, valve positioner tuning, VFD control, uncertainty budgets, fieldbus communication

## Building

Each module is standalone. Navigate to a module directory and run:

```bash
cd mini-analytical-ph-cond-sensor
make all    # build everything
make test   # run tests
```

Requires **GCC** and **GNU Make**.

## Project Structure

```
mini-industrial-measurement-actuator/
├── mini-analytical-ph-cond-sensor/     # pH & conductivity sensor, Nernst equation, cell constant, buffer calibration
├── mini-control-valve-positioner/      # I/P converter, pneumatic amplifier, positioner auto-calibration, valve diagnostics
├── mini-flow-level-measurement/        # Flow meter calibration, flow computation & compensation, level measurement
├── mini-measurement-uncertainty-cal/   # GUM uncertainty framework, Monte Carlo propagation, conformity assessment, traceability
├── mini-pneumatic-hydraulic-actuator/  # Actuator dynamics & ODE simulation, force/position control, sizing calculations
├── mini-smart-instrument-hart-ff/      # HART protocol, Foundation Fieldbus, EDD/DDL, smart instrument calibration
├── mini-temperature-pressure-sensor/   # Digital twin sensor, predictive diagnostics, pressure sensor modeling, calibration
└── mini-vfd-variable-frequency-drive/  # FOC, DTC, sensorless control, PI anti-windup, flux observer, PWM modulation
```

## License

MIT
