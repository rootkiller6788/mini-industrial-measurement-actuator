# Course Alignment — mini-smart-instrument-hart-ff

## 9-School + ISA/IEC Curriculum Mapping

### MIT — 6.302 Feedback Systems, 2.171 Digital Control

| Course Topic | Module Mapping | File |
|-------------|----------------|------|
| First-order system dynamics | Damping filter (tau time constant) | src/smart_instrument.c |
| Transfer function models | 7 xfer function types (linear, sqrt, polynomial, tank) | src/smart_instrument.c |
| PID control algorithm | FF PID non-interacting form | src/ff_function_blocks.c |
| Process transfer functions | Lead-lag filter discretization | src/ff_function_blocks.c |

### Stanford — ENGR205 Process Control, AA272 GNSS, EE392 Industrial AI

| Course Topic | Module Mapping | File |
|-------------|----------------|------|
| Smart sensor architectures | Complete smart_instrument_t model | include/smart_instrument.h |
| Industrial communication protocols | HART frame encoding/decoding | src/hart_frame.c |
| Statistical process monitoring | Welford online statistics | src/instrument_diagnostics.c |
| Predictive maintenance | Degradation tracking with RUL estimation | src/instrument_diagnostics.c |

### Berkeley — ME233 Advanced Control, EE C128 Mechatronics

| Course Topic | Module Mapping | File |
|-------------|----------------|------|
| Sensor linearization | Signal characterizer (piecewise LUT) | src/ff_function_blocks.c |
| Actuator models | Valve positioner diagnostics | src/instrument_diagnostics.c |
| Calibration methods | 5-point calibration with hysteresis | src/smart_calibration.c |

### CMU — 24-677 Advanced Control Systems, 18-771 Linear Systems

| Course Topic | Module Mapping | File |
|-------------|----------------|------|
| Mode transition management | FF block mode hierarchy validation | src/ff_function_blocks.c |
| Safety-critical systems | NAMUR NE43 alarm saturation levels | src/smart_instrument.c |
| System identification | Linear regression for calibration curves | src/smart_calibration.c |

### Georgia Tech — ECE 6550 Nonlinear Control, AE 6530 Optimal Estimation

| Course Topic | Module Mapping | File |
|-------------|----------------|------|
| Nonlinear sensor response | Thermocouple NIST polynomial inversion | src/transducer_block.c |
| Measurement uncertainty | GUM Type A/B combined uncertainty | src/smart_calibration.c |
| Residual-based diagnostics | Impulse line blockage detection | src/instrument_diagnostics.c |

### Purdue — ECE 602 Lumped Systems, ME 575 Industrial Control

| Course Topic | Module Mapping | File |
|-------------|----------------|------|
| Process measurement fundamentals | PV/SV/TV/FV dynamic variable model | include/smart_instrument.h |
| Fieldbus technologies | Foundation Fieldbus H1 with LAS | src/ff_function_blocks.c |
| Control valve characteristics | FF AO block with rate limiting | src/ff_function_blocks.c |

### RWTH Aachen — Industrial Control Systems, PLC/SCADA Engineering

| Course Topic | Module Mapping | File |
|-------------|----------------|------|
| HART protocol layers | Complete physical/data-link/application layers | src/hart_frame.c, src/hart_commands.c |
| Field device integration | FDT/DTM instance model | src/device_description.c |
| Bus scheduling | FF LAS macrocycle builder | src/ff_function_blocks.c |

### Tsinghua — Process Control Engineering, Motion Control, Industrial IoT

| Course Topic | Module Mapping | File |
|-------------|----------------|------|
| Intelligent instruments | Smart instrument with digital communication | include/smart_instrument.h |
| Transducer types | 6 TB profiles (pressure, temp, flow, level, valve, analytical) | include/transducer_block.h |
| Instrument calibration | 5-point cal with drift-based interval | src/smart_calibration.c |

### ISA/IEC Standards

| Standard | Module Mapping | File |
|----------|----------------|------|
| IEC 60770-1 (Transmitters) | Range, span, damping | src/smart_instrument.c |
| IEC 61158 Type 1 (Fieldbus) | FF H1, LAS, VCR | src/ff_function_blocks.c |
| IEC 61804-2 (FF Blocks) | AI, AO, PID algorithms | src/ff_function_blocks.c |
| IEC 61804-3 (EDDL) | DD variables, DTM | src/device_description.c |
| IEC 60751 (RTD) | Callendar-Van Dusen equation | src/transducer_block.c |
| IEC 60584 (Thermocouple) | NIST ITS-90 Type K | src/transducer_block.c |
| NAMUR NE43 (Signal Levels) | 3.8/20.5 mA saturation | src/smart_instrument.c |
| NAMUR NE107 (Diagnosis) | F/C/S/M status signals | src/instrument_diagnostics.c |
| IEC 62591 (WirelessHART) | Documented | docs/knowledge-graph.md |
