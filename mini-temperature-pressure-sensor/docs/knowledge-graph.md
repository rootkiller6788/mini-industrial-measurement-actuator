# Knowledge Graph — mini-temperature-pressure-sensor

## Nine-Level Knowledge Coverage

### L1: Definitions — COMPLETE
- Temperature measurement units (Celsius, Fahrenheit, Kelvin, Rankine)
  - ITS-90: Kelvin = Celsius + 273.15 (exact)
  - ITS-90: Rankine = Kelvin * 9/5
- Pressure measurement units (Pa, kPa, MPa, bar, mbar, psi, atm, mmHg, mmH2O, Torr)
  - SI unit: Pascal = 1 N/m^2
  - Standard atmosphere: 1 atm = 101325 Pa
- Pressure reference types (gauge, absolute, differential, sealed gauge)
- Temperature sensor types:
  - RTD (Pt100, Pt1000): IEC 60751
  - Thermocouple (K, J, T, E, N, R, S, B): IEC 60584
  - Thermistor (NTC, PTC)
  - Semiconductor IC sensors (LM35, DS18B20)
- Pressure sensor types:
  - Strain gauge, Piezoresistive (MEMS), Capacitive
  - Piezoelectric, Resonant, Optical (FBG)
- RTD wiring: 2-wire, 3-wire, 4-wire (Kelvin connection)
- Accuracy classes:
  - RTD: Class AA, A, B, C (IEC 60751)
  - Thermocouple: Class 1, 2, 3 (IEC 60584)
- Sensor specifications (range, accuracy, resolution, repeatability, hysteresis, drift)
- Measurement data structures (temperature, pressure, status flags)
- ADC configuration (resolution, ENOB, reference voltage, sampling rate)
- 4-20 mA current loop (ISA-50.1, NAMUR NE43)
- Wheatstone bridge configurations (quarter, half, full)
- Uncertainty distribution types (normal, rectangular, triangular, U-shaped)

### L2: Core Concepts — COMPLETE
- Callendar-Van Dusen equation (RTD resistance vs temperature)
- Seebeck effect and thermoelectric voltage generation
- Law of Intermediate Metals / Law of Intermediate Temperatures
- Cold Junction Compensation (CJC)
- Steinhart-Hart equation (thermistor)
- Beta parameter model (thermistor)
- Self-heating error in thermistors
- Wheatstone bridge nonlinearity
- Temperature compensation of pressure sensors (zero + sensitivity)
- Hydrostatic pressure (rho * g * h)
- Calibration traceability (ISO/IEC 17025)
- Uncertainty budget methodology (GUM, JCGM 100:2008)
- Signal-to-Noise Ratio (SNR)
- Common-Mode Rejection Ratio (CMRR)
- Johnson-Nyquist thermal noise
- ADC quantization error

### L3: Engineering Structures — COMPLETE
- Polynomial evaluation (Horner's method)
- ITS-90 piecewise polynomial structure
- Newton-Raphson iteration for CVD inversion
- Cubic spline interpolation for sensor linearization
- Least squares normal equations
- Vandermonde matrix for polynomial regression
- Gaussian elimination with partial pivoting
- Tridiagonal matrix algorithm (Thomas algorithm)
- Circular buffer for digital filters
- Direct Form I IIR filter structure
- Bilinear transform for digital filter design
- Welford's online statistics algorithm

### L4: Engineering Standards — COMPLETE
- IEC 60751:2022 — Industrial platinum resistance thermometers
  - alpha = 0.00385055
  - Class AA/A/B/C tolerances
- IEC 60584:2013 — Thermocouples
  - Class 1/2/3 tolerances
  - ITS-90 reference functions
- NIST Monograph 175 (1993) — ITS-90 thermocouple database
- ISA-50.1 — Analog signal compatibility (4-20 mA)
- NAMUR NE43 — Signal level standardization
- ISO/IEC 17025:2017 — Testing and calibration laboratories
- JCGM 100:2008 (GUM) — Uncertainty in measurement
- ISA-37.1 — Electrical transducer nomenclature
- ISA-5.1 — Instrumentation symbols

### L5: Algorithms/Methods — COMPLETE
- Newton-Raphson root finding (CVD inverse)
- Horner polynomial evaluation
- Ordinary Least Squares (OLS) linear regression
- Polynomial regression via normal equations
- Gaussian elimination with partial pivoting
- Cramer's rule (3-point Steinhart-Hart calibration)
- Natural cubic spline construction (tridiagonal solver)
- Binary search for LUT interpolation
- Bisection method (TC EMF inversion fallback)
- Welford's online mean/variance algorithm
- Cardano's cubic formula (depressed cubic solution)
- SMA with O(1) sliding window update
- EMA (exponential moving average) first-order IIR
- Median filter with insertion sort
- Second-order Butterworth IIR (bilinear transform)
- Kalman filter (1D random walk model)
- ADC oversampling and decimation
- Dithering for quantization distortion reduction

### L6: Canonical Problems — COMPLETE
- Precision RTD temperature measurement (Pt100, 4-wire)
- Furnace temperature measurement with thermocouple CJC
  (Steel heat treatment at 800 deg C, Type K)
- Hydraulic system pressure monitoring
  (Full-bridge strain gauge, 4-20 mA transmitter)
- Clean room environmental monitoring (temperature + humidity)
- Boiler feed water temperature control (high-pressure)
- Turbine bearing temperature monitoring (Type E TC)
- Chemical reactor temperature profiling (Type J TC)
- HVAC duct pressure measurement (differential pressure)
- Tank level via hydrostatic pressure (water, oil)
- Injection molding barrel temperature control (Type K)

### L7: Industrial Applications — PARTIAL (3)
- **Emerson Rosemount 3144P**: Smart temperature transmitter
  - HART protocol, dual sensor input, sensor drift alert
  - Implemented via: 4-20 mA + HART signal chain model
- **Yokogawa EJX110A**: Differential pressure transmitter
  - Silicon resonant sensor, +/-0.04% accuracy
  - Implemented via: pressure sensor specification validation
- **Honeywell STT850**: SmartLine temperature transmitter
  - Callendar-Van Dusen linearization, CJC accuracy 0.1 deg C
  - Implemented via: RTD + TC conversion functions
- **Wika A-10**: General purpose pressure transmitter
  - Strain gauge, 0.25% accuracy, stainless steel diaphragm

### L8: Advanced Topics — PARTIAL (2)
- Kalman filter for sensor fusion (temperature + pressure correlation)
- Self-validating sensor diagnostics (drift detection)
- Predictive calibration interval optimization
- Digital twin for process sensor validation
- Industrial AI for sensor fault detection

### L9: Research Frontiers — PARTIAL (documented)
- IT/OT convergence for smart sensors
- WirelessHART / ISA100.11a mesh networks
- Edge AI for predictive sensor maintenance
- Self-calibrating MEMS sensors
- Graphene-based pressure sensors (next-generation)
