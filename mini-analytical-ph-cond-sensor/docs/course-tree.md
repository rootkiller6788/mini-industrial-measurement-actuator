# Course Tree — Prerequisite Dependencies

## Module Dependency Graph

```
Electrochemistry Basics
  |
  +-- Nernst Equation (L1/L4)
  |     |
  |     +-- pH Measurement Principle (L2)
  |     |     |
  |     |     +-- Electrode Types (L1)
  |     |     +-- Calibration Methods (L5)
  |     |     +-- Temperature Compensation (L4)
  |     |
  |     +-- Ion-Selective Electrodes (L7)
  |
  +-- Solution Conductivity (L1)
        |
        +-- Cell Constant Theory (L1)
        +-- AC Measurement Methods (L3)
        +-- Temperature Compensation (L4)
        +-- Unit Conversions (L6)
        +-- Salinity (PSS-78) (L4/L7)

Signal Processing Prerequisites:
  |
  +-- Analog Electronics
  |     +-- Operational Amplifiers
  |     +-- Filters (RC, Active, Notch)
  |     +-- ADC Theory (Quantization, ENOB)
  |
  +-- Digital Signal Processing
  |     +-- Moving Average / EWMA
  |     +-- Linear Regression (OLS)
  |     +-- Robust Statistics (Theil-Sen)
  |
  +-- Control Theory
        +-- Feedback Loops (PID for pH control)
        +-- Feedforward (Temp compensation as FF)
        +-- Kalman Filtering (Sensor fusion)
```

## Knowledge Prerequisites for This Module

1. **Chemistry**: Acid-base theory, buffer solutions, ionic conductivity
2. **Physics**: Ohm's law, temperature effects on resistivity
3. **Electronics**: Operational amplifiers, ADC, filters
4. **Mathematics**: Linear algebra (OLS), statistics (regression, outlier detection)
5. **Programming**: C language, floating-point arithmetic, Lean 4 basics

## Modules That Depend On This Module

1. mini-pid-control-engineering — pH as controlled variable
2. mini-advanced-pid-tuning — pH control with nonlinear process
3. mini-feedforward-cascade-ratio — Temperature feedforward for pH
4. mini-dcs-architecture-application — Analytical sensor integration
5. mini-safety-instrumented-system — SIL-rated pH/conductivity sensors
6. mini-advanced-process-control-apc — Soft sensors for inferential measurement
