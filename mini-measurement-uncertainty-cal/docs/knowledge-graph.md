# Knowledge Graph - Measurement Uncertainty & Calibration

## L1: Definitions (COMPLETE)

| Concept | C Implementation | Lean Definition |
|---------|-----------------|-----------------|
| Measurement uncertainty | `uncertainty_component_t` | `Measurement` |
| Type A evaluation | `UNCERTAINTY_TYPE_A` | `combined_variance` |
| Type B evaluation | `UNCERTAINTY_TYPE_B` | `UncertaintyComponent` |
| Standard uncertainty | `standard_uncertainty` field | `Measurement.std_uncertainty` |
| Combined uncertainty | `combined_uncertainty` in budget | `combined_variance` |
| Expanded uncertainty | `expanded_uncertainty` in budget | `guard_band` |
| Coverage factor k | `coverage_factor` field | `TraceabilityLink.coverage_factor` |
| Degrees of freedom | `degrees_of_freedom` | `degrees_of_freedom : Nat` |
| Confidence level | `confidence_level_t` enum | Implicit in k factor |
| Probability distributions | `probability_distribution_t` | N/A |
| Calibration | `calibration_curve_t` | `LinearCalibration` |
| Traceability | `traceability_chain_t` | `TraceabilityLink` |
| Guard band | `conformity_guard_band()` | `guard_band` |
| Decision rules | `decision_rule_type_t` | `DecisionResult` |
| LOD / LOQ | `limit_of_detection / quantification` | N/A |

## L2: Core Concepts (COMPLETE)

- **Law of Propagation of Uncertainty (LPU)**: `propagation_combined()` - GUM Eq. (10)/(13)
- **Uncertainty budget**: `uncertainty_budget_t` with components and combined result
- **Sensitivity coefficients**: `propagation_sensitivity()` - central finite difference
- **Type A vs Type B**: `gum_add_type_a()` vs `gum_add_type_b()`
- **Welch-Satterthwaite**: `gum_compute_effective_dof()` - GUM G.4.1
- **Correlation in uncertainty**: `propagation_combined()` with corr matrix
- **Coverage intervals**: Monte Carlo and symmetric intervals
- **Calibration hierarchy**: `traceability_chain_t` - SI to field

## L3: Engineering Structures (COMPLETE)

- **Uncertainty budget table**: `gum_print_budget()` - EA-4/02 format
- **Vandermonde matrix**: `calibration_polynomial_fit()` - X^T X b = X^T y
- **Gaussian elimination**: `gauss_elim()` with partial pivoting
- **Covariance matrix**: `propagation_covariance_matrix()` - symmetric storage
- **Traceability chain**: linked list of `traceability_link_t`
- **Welch-Satterthwaite denominator**: sum of (c_i*u_i)^4 / nu_i

## L4: Engineering Standards (COMPLETE)

- **JCGM 100:2008 (GUM)**: Full implementation of Sec 4-6, Annex G
- **JCGM 101:2008 (GUM-S1)**: Monte Carlo propagation
- **ISO/IEC 17025**: Calibration status, recalibration check, interval optimization
- **ISO 14253-1**: Guard bands, decision rules, acceptance zones
- **ISO 5725-2**: Pooled standard deviation, repeatability
- **ISO 11095**: Linear and polynomial calibration, inverse prediction
- **EA-4/02**: Uncertainty budget reporting format
- **NCSL RP-1**: Calibration interval estimation
- **ANSI/NCSL Z540.3**: Test Uncertainty Ratio (TUR)
- **ILAC G8**: Decision rules and shared risk
- **JCGM 106:2012**: Conformity assessment
- **IEEE Std 1139**: Allan variance

## L5: Algorithms (COMPLETE)

| Algorithm | Implementation | Complexity |
|-----------|---------------|------------|
| Kahan compensated summation | `statistics_mean()` | O(n) |
| Two-pass variance | `statistics_variance()` | O(n) |
| Welford online update | `statistics_welford_update()` | O(1)/sample |
| Normal CDF (Abramowitz-Stegun) | `normal_cdf()` | O(1) |
| Normal quantile (Beasley-Springer-Moro) | `normal_quantile()` | O(1) |
| Incomplete beta (Lentz CF) | `incbeta_cf()` | O(iter) |
| Student t quantile (Newton-Raphson) | `student_t_quantile()` | O(iter) |
| Chi-squared (Wilson-Hilferty) | `statistics_chi2_critical()` | O(1) |
| Allan variance (overlapping) | `statistics_allan_variance()` | O(n*tau) |
| Shapiro-Wilk (Royston) | `statistics_shapiro_wilk_w()` | O(n log n) |
| Dixon Q-test | `statistics_dixon_q()` | O(n log n) |
| Gaussian elimination | `gauss_elim()` | O(n^3) |
| OLS linear fit | `calibration_linear_fit()` | O(n) |
| Weighted least squares | `calibration_weighted_linear_fit()` | O(n) |
| Polynomial fit (Vandermonde+GE) | `calibration_polynomial_fit()` | O(n*p^2 + p^3) |
| Horner polynomial evaluation | `calibration_evaluate()` | O(d) |
| LCG pseudo-random | `mc_rand_uniform()` | O(1) |
| Box-Muller normal | `mc_rand_normal()` | O(1) |
| Monte Carlo propagation | `mc_evaluate()` | O(M*n) |
| Adaptive Monte Carlo | `mc_adaptive_evaluate()` | O(M*k*n) |
| Shortest coverage interval | `mc_shortest_coverage_interval()` | O(M) |
| Stirling log-Gamma | `lngamma_stirling()` | O(1) |
| Filliben correlation | `statistics_filliben_r()` | O(n log n) |
| Bayesian update | `traceability_bayesian_update()` | O(1) |

## L6: Canonical Problems (COMPLETE)

1. **Calibration Uncertainty Budget**: `examples/calibration_uncertainty_budget.c`
   Thermometer calibration at 100 deg C with full EA-4/02 budget

2. **Monte Carlo Validation**: `examples/monte_carlo_validation.c`
   GUM-S1 validation of P=V^2/R model with 500K trials

3. **Multi-Step Traceability**: `examples/multi_step_traceability.c`
   Pressure gauge calibration chain (National -> Working -> Field)

## L7: Industrial Applications (PARTIAL)

- Temperature calibration per ITS-90 and IEC 60751
- Pressure gauge calibration with deadweight testers
- Digital multimeter calibration (4-20 mA, voltage)
- Flow meter calibration (ISO 5167)
- NIST-traceable calibration certificate interpretation
- Beamex / Fluke calibration management

## L8: Advanced Topics (PARTIAL)

- Bayesian prior incorporation (`traceability_bayesian_update`)
- Monte Carlo adaptive convergence (GUM-S1 Sec 7.9)
- Second-order non-linearity correction (`propagation_second_order_correction`)
- Filliben normality test as Shapiro-Wilk alternative
- Weighted least squares for heteroscedastic calibration data

## L9: Research Frontiers (PARTIAL)

- Digital calibration certificates (DCC) per ISO/IEC 17025:2017
- AI-assisted uncertainty evaluation (documented only)
- Quantum metrology traceability (documented only)
- Autonomous calibration systems (documented only)
