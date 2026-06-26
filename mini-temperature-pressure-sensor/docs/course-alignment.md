# Course Alignment ¡ª mini-temperature-pressure-sensor

## Nine-School Curriculum Mapping

| School | Course | Relevant Topics | Implementation |
|--------|--------|----------------|---------------|
| **MIT** | 2.171 Digital Control | Sensor interface design, ADC selection, quantization | signal_conditioning.c (ADC, anti-alias filter) |
| **Stanford** | ENGR205 Process Control | Industrial measurement, 4-20 mA, HART | pressure_sensor.c, signal_conditioning.c |
| **Berkeley** | ME233 Adv. Control / EE C128 Mechatronics | Sensor integration, instrumentation amplifiers | signal_conditioning.c (IA gain, CMRR) |
| **CMU** | 24-677 Adv. Ctrl Systems | Signal processing for control, Kalman filtering | sensor_filter.c (Kalman, Butterworth) |
| **Georgia Tech** | ECE 6550 Nonlinear Control | Nonlinear sensor characterization | sensor_calibration.c (spline, polynomial) |
| **Purdue** | ME 575 Industrial Control | Process measurement, thermocouples, RTDs | temperature_rtd.c, temperature_thermocouple.c |
| **RWTH Aachen** | Industrial Control Systems | PLC analog input modules, fieldbus | signal_conditioning.c (4-20 mA, NAMUR) |
| **Tsinghua** | Process Control Engineering | Industrial transmitter design, calibration | sensor_calibration.c (OLS, GUM uncertainty) |
| **ISA/IEC** | ISA-88/95/101 ¡¤ IEC 60751/60584/61131 | Measurement standards, accuracy classes | All files (standards-compliant) |

## Textbook References
- Fraden, J. (2016) *Handbook of Modern Sensors*, 5th ed. Springer
- Kester, W. (2005) *The Data Conversion Handbook*, Analog Devices
- Burns, G.W. et al. (1993) *NIST Monograph 175*
- JCGM 100:2008 *Guide to the Expression of Uncertainty in Measurement*
- Kalman, R.E. (1960) *A New Approach to Linear Filtering and Prediction Problems*
