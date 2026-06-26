# Course Dependency Tree — mini-control-valve-positioner

## Prerequisites (What You Must Know Before)

1. **Basic control theory**: PID concept, feedback loop, transfer function
2. **Fluid mechanics fundamentals**: Bernoulli, Reynolds number, compressible flow
3. **Pneumatics basics**: Pressure, flow, orifice, ideal gas law
4. **C programming**: Structs, function pointers, dynamic memory
5. **Industrial instrumentation**: 4-20 mA loop, HART protocol basics

## Dependency Graph

```
mini-control-valve-positioner
├── PID control theory (from mini-pid-control-engineering/)
├── 4-20 mA loop standard (from mini-smart-instrument-hart-ff/)
├── Pneumatic actuator fundamentals (from mini-pneumatic-hydraulic-actuator/)
├── ISA-75.01 valve sizing (standalone, included here)
├── Measurement uncertainty (from mini-measurement-uncertainty-cal/)
└── Process control fundamentals (from ENGR205 / 6.302)
```

## What This Module Enables (Dependents)

1. **mini-pid-control-engineering**: Positioner as actuator model
2. **mini-feedforward-cascade-ratio**: Split-range and cascade with valve positioners
3. **mini-safety-instrumented-system** (IEC 61508): Partial stroke testing for SIS
4. **mini-advanced-process-control-apc**: Valve stiction compensation in APC loops
5. **mini-industrial-mpc-implementation**: Valve dynamics constraint in MPC

## Knowledge Dependencies Within This Module

```
L1 (Definitions)
├── L2 (Core Concepts)
│   ├── L3 (Engineering Structures: PID forms, EP chain)
│   │   ├── L4 (Standards: ISA sizing, Lean proofs)
│   │   │   └── L5 (Algorithms: sizing, tuning, stiction)
│   │   │       └── L6 (Problems: examples)
│   │   └── L5 (Algorithms: motion profiles, compensation)
│   └── L4 (Standards: NE43, NE107, FCI 70-2)
├── L7 (Applications: SIPART PS2, DVC6200)
├── L8 (Advanced: RUL, trends, signature analysis)
└── L9 (Frontiers: WirelessHART, IIoT, digital twin)
```
