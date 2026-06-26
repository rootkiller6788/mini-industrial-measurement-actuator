/**
 * @file digital_twin_sensor.h
 * @brief Digital twin sensor model for Industry 4.0/5.0 applications.
 *
 * Knowledge Coverage:
 *   L9 Research Frontiers — Digital twin for process sensors,
 *       IT/OT convergence, edge AI for predictive maintenance,
 *       Industry 5.0 human-centric sensor systems,
 *       autonomous operation (L4 autonomy) sensor requirements,
 *       industrial zero-trust sensor security architecture.
 *
 * Digital Twin Concept:
 *
 * A digital twin is a virtual representation of a physical sensor that
 * mirrors its state, behavior, and degradation in real time. The twin:
 *   1. Receives real-time measurement data from the physical sensor
 *   2. Maintains an internal state model (calibration, drift, health)
 *   3. Predicts future behavior (remaining useful life, drift trajectory)
 *   4. Provides what-if simulation capabilities
 *   5. Enables autonomous decision-making (self-calibration, self-diagnosis)
 *
 * IT/OT Convergence:
 *   In Industry 4.0/5.0, the traditional air gap between IT (information
 *   technology) and OT (operational technology) is dissolving. Sensor
 *   digital twins bridge this gap by providing IT systems with semantic
 *   models of physical sensor assets, enabling:
 *   - OPC UA information models for sensor metadata
 *   - Asset Administration Shell (AAS) integration per IEC 63278
 *   - Predictive maintenance workflows in ERP/MES systems
 *   - Secure zero-trust access to sensor data streams
 *
 * Edge AI Integration:
 *   The digital twin runs at the edge (on a gateway or embedded controller)
 *   and uses lightweight AI models (TinyML) for:
 *   - Anomaly detection without cloud connectivity
 *   - Local sensor calibration optimization
 *   - Autonomous drift compensation
 *   - Federated learning across sensor fleets
 *
 * Autonomous Operation (ISO/SAE L4):
 *   Level 4 autonomous sensors require:
 *   - Self-diagnosis: detect internal faults without external reference
 *   - Self-calibration: adjust calibration using internal checks
 *   - Self-validation: quantify own measurement uncertainty in real-time
 *   - Fail-operational: continue functioning after single fault
 *
 * Zero-Trust Security:
 *   Every sensor data access is authenticated and authorized.
 *   The digital twin implements IEC 62443 zone-and-conduit model,
 *   ensuring that sensor data integrity is cryptographically verifiable
 *   at every step from physical measurement to cloud analytics.
 *
 * References:
 *   - Grieves & Vickers (2017) "Digital Twin: Mitigating Unpredictable...",
 *     in Transdisciplinary Perspectives on Complex Systems, Springer.
 *   - IEC 63278: Asset Administration Shell for Industrial Applications
 *   - IEC 62443: Industrial communication networks — Network and system security
 *   - OPC UA Part 100: Device Information Model
 *   - ISO/SAE 21434: Road vehicles — Cybersecurity engineering
 *   - 3GPP TS 22.261: Service requirements for the 5G system
 *     (URLLC for industrial sensor networks)
 *   - MIT 2.171 / Stanford EE392 — digital twin industrial AI
 */

#ifndef DIGITAL_TWIN_SENSOR_H
#define DIGITAL_TWIN_SENSOR_H

#include "sensor_types.h"
#include "industrial_sensor_diagnostics.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 * L9: Digital Twin State Model
 * ================================================================ */

/** Digital twin lifecycle states per ISO 23247 (Digital Twin framework). */
typedef enum {
    TWIN_STATE_INIT        = 0, /**< Twin created, not yet synchronized */
    TWIN_STATE_SYNCED      = 1, /**< Twin synchronized with physical asset */
    TWIN_STATE_SIMULATING  = 2, /**< Twin running what-if simulation */
    TWIN_STATE_PREDICTING  = 3, /**< Twin forecasting future state */
    TWIN_STATE_DEGRADED    = 4, /**< Physical sensor degraded, twin tracking */
    TWIN_STATE_OFFLINE     = 5  /**< Physical sensor disconnected */
} twin_lifecycle_state_t;

/**
 * Digital twin sensor model.
 *
 * Maintains a synchronized virtual copy of a physical temperature or
 * pressure sensor, including its calibration state, degradation model,
 * and predictive analytics.
 */
typedef struct {
    /* Identity */
    char         sensor_id[64];     /**< Unique sensor identifier (e.g., EUI-64) */
    char         asset_id[64];      /**< Asset Administration Shell ID */
    twin_lifecycle_state_t state;   /**< Current lifecycle state */

    /* Physical sensor specification (mirror of physical asset) */
    temp_sensor_spec_t temp_spec;   /**< Temperature sensor specification */
    pres_sensor_spec_t pres_spec;   /**< Pressure sensor specification */
    int              is_temp_sensor; /**< 1 = temperature, 0 = pressure */

    /* Real-time state (synchronized from physical sensor) */
    double         last_measured_value;  /**< Most recent measurement */
    double         last_raw_reading;     /**< Most recent raw reading */
    double         last_uncertainty;     /**< Measurement uncertainty (k=2) */
    uint64_t       last_timestamp_us;    /**< Timestamp of last sync */
    uint32_t       total_measurements;   /**< Total measurements since commissioning */

    /* Calibration state */
    linear_calibration_t calibration;    /**< Current calibration model */
    uint64_t       last_calib_time;      /**< Timestamp of last calibration */
    double         calibration_drift;    /**< Estimated drift since last calib */

    /* Health & Diagnostics */
    sensor_health_status_t health;       /**< NAMUR NE107 health status */
    drift_detection_result_t drift_info; /**< Latest drift analysis */
    double         predicted_rul_days;   /**< Predicted remaining useful life */

    /* Edge AI: anomaly detection */
    double         anomaly_score;        /**< Current anomaly score (0=normal, >1=anomalous) */
    double         anomaly_threshold;    /**< Threshold for anomaly flagging */
    int            anomaly_detected;     /**< 1 if current measurement is anomalous */

    /* Zero-trust security */
    uint32_t       access_count;         /**< Number of data access requests */
    uint32_t       auth_failures;        /**< Number of authentication failures */
    int            security_level;       /**< IEC 62443 security level (0-4) */

    /* Predictive model parameters */
    double         degradation_rate;     /**< Estimated degradation rate (%/year) */
    double         failure_probability;  /**< Probability of failure within next interval */
    uint64_t       predicted_eol_time;   /**< Predicted end-of-life timestamp */
} digital_twin_sensor_t;

/* ================================================================
 * L9: Digital Twin Operations
 * ================================================================ */

/**
 * Initialize a digital twin for a temperature sensor.
 *
 * Creates the virtual representation and sets initial calibration
 * and health state. The twin starts in TWIN_STATE_INIT and transitions
 * to TWIN_STATE_SYNCED after the first measurement synchronization.
 *
 * This implements the IEC 63278 Asset Administration Shell creation
 * workflow for industrial sensor assets.
 *
 * @param twin        Digital twin state to initialize
 * @param sensor_id   Unique sensor identifier
 * @param spec        Physical sensor specification (copied into twin)
 */
void digital_twin_init_temp(digital_twin_sensor_t *twin,
                            const char *sensor_id,
                            const temp_sensor_spec_t *spec);

/**
 * Initialize a digital twin for a pressure sensor.
 */
void digital_twin_init_pres(digital_twin_sensor_t *twin,
                            const char *sensor_id,
                            const pres_sensor_spec_t *spec);

/**
 * Synchronize the digital twin with a new physical measurement.
 *
 * Updates the twin's internal state, runs anomaly detection,
 * updates the degradation model, and recomputes health status.
 *
 * This is the core IT/OT convergence operation: the physical
 * sensor (OT) feeds data to the digital twin (IT), which
 * enriches it with context, predictions, and diagnostics.
 *
 * @param twin         Digital twin
 * @param measurement  New measurement from physical sensor
 * @param raw_reading  Raw sensor reading (resistance, voltage, etc.)
 * @param uncertainty  Measurement uncertainty (k=2)
 * @param timestamp_us Timestamp of the measurement
 */
void digital_twin_sync(digital_twin_sensor_t *twin,
                       double measurement, double raw_reading,
                       double uncertainty, uint64_t timestamp_us);

/**
 * Run a what-if simulation on the digital twin.
 *
 * Predicts what the sensor would read if conditions changed:
 *   - What if temperature changes by delta_T?
 *   - What if the sensor degrades by delta_drift%?
 *
 * This is used for:
 *   - Virtual sensor testing without physical prototypes
 *   - Operator training ("what happens if this sensor fails?")
 *   - Predictive maintenance planning
 *
 * @param twin          Digital twin
 * @param delta_value   Hypothetical change in measurand
 * @param delta_drift   Hypothetical additional drift (%)
 * @return              Predicted measurement under these conditions
 */
double digital_twin_simulate(const digital_twin_sensor_t *twin,
                             double delta_value, double delta_drift);

/**
 * Predict remaining useful life using the degradation model.
 *
 * Uses an exponential degradation model:
 *   health(t) = health_0 * exp(-degradation_rate * t)
 *
 * RUL is the time until health drops below a critical threshold.
 *
 * @param twin                Digital twin
 * @param critical_health     Health fraction at which sensor is unusable (e.g., 0.5)
 * @return                    Predicted RUL in days
 */
double digital_twin_predict_rul(const digital_twin_sensor_t *twin,
                                double critical_health);

/**
 * Generate a standardized asset health report.
 *
 * Produces a structured report suitable for OPC UA information
 * models or MES/ERP integration, including:
 *   - Current measurement with uncertainty
 *   - Health status per NAMUR NE107
 *   - Calibration status and drift
 *   - Predicted maintenance date
 *   - Security audit summary
 *
 * @param twin    Digital twin
 * @param report  Output buffer (caller allocates >= 512 bytes)
 * @param size    Size of output buffer
 * @return        Number of bytes written, or -1 on error
 */
int digital_twin_health_report(const digital_twin_sensor_t *twin,
                               char *report, int size);

/**
 * Check zero-trust access authorization.
 *
 * Implements the IEC 62443 zone-and-conduit access control:
 *   1. Verify the requester's identity (authentication)
 *   2. Check authorization level against sensor security level
 *   3. Log the access attempt (success or failure)
 *
 * @param twin          Digital twin
 * @param auth_token    Authentication token (simplified: integer code)
 * @param requested_op  Operation code: 0=read, 1=write, 2=configure
 * @return              1 if authorized, 0 if denied
 */
int digital_twin_check_access(digital_twin_sensor_t *twin,
                              int auth_token, int requested_op);

/**
 * Export the digital twin state as a JSON-compatible key-value structure.
 *
 * Enables IT/OT integration via REST APIs, MQTT Sparkplug payloads,
 * or OPC UA PubSub data sets.
 *
 * @param twin    Digital twin
 * @param buffer  Output buffer
 * @param size    Buffer size
 * @return        Bytes written, or -1 on error
 */
int digital_twin_export_state(const digital_twin_sensor_t *twin,
                              char *buffer, int size);

#ifdef __cplusplus
}
#endif

#endif /* DIGITAL_TWIN_SENSOR_H */

