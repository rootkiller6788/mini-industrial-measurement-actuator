/**
 * @file    hart_commands.c
 * @brief   HART Command Processing -- L1/L3/L6
 *
 * Implements the application layer of the HART protocol: command handling
 * for universal, common practice, and selected device-specific commands.
 *
 * Knowledge Coverage:
 *   L1:  Command 0 (Read Unique ID), Command 1 (Read PV), Command 2
 *        (Read Current and % range), Command 3 (Read Dynamic Vars),
 *        Command 9 (Read PV/SV/TV/FV with units), Command 12 (Read
 *        Message), Command 13 (Read Tag/Desc/Date), Command 48
 *        (Additional Status)
 *   L3:  Command/response pairing, request parsing, response construction,
 *        state machine for multi-command sessions
 *   L6:  Configuration scenarios: changing range (Cmd 35), setting
 *        damping (Cmd 34), trimming loop current (Cmd 45/46),
 *        fixed current mode (Cmd 40/41) for loop checks
 *
 * References:
 *   HCF_SPEC-127, "HART Universal Command Specification"
 *   HCF_SPEC-151, "HART Common Practice Command Specification"
 */

#include "hart_protocol.h"
#include "smart_instrument.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* =========================================================================
 * L3 -- Command 0: Read Unique Identifier
 *
 * Response: 12 bytes
 *   Byte 0:    0xFE (254 = HART protocol)
 *   Byte 1:    Manufacturer ID
 *   Byte 2:    Device type code
 *   Byte 3:    Number of preambles required
 *   Byte 4:    Universal command revision
 *   Byte 5:    Device-specific command revision
 *   Byte 6:    Software revision
 *   Byte 7:    Hardware revision
 *   Byte 8:    Device function flags
 *   Bytes 9-11: Device ID (24 bits)
 *
 * This is the most fundamental HART command. Every HART device must
 * support it. It is used for device discovery on a multi-drop loop.
 * ========================================================================= */

hart_error_t hart_cmd0_read_unique_id(const smart_instrument_t *inst,
                                      hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    memset(response, 0, sizeof(hart_frame_t));
    response->preamble_count = 5;
    response->delimiter = HART_DELIM_SLAVE_TO_MASTER;
    response->address.type = HART_FRAME_LONG;
    hart_build_long_address(inst->identity.manufacturer_id,
                            inst->identity.device_type_code,
                            (uint32_t)inst->identity.device_id,
                            &response->address.addr.long_addr);
    response->command = HART_CMD_READ_UNIQUE_ID;
    response->is_response = true;

    /* Pack response data */
    uint8_t d = 0;
    response->data[d++] = 0xFE;  /* HART protocol */
    response->data[d++] = inst->identity.manufacturer_id;
    response->data[d++] = inst->identity.device_type_code;
    response->data[d++] = inst->identity.num_preambles;
    response->data[d++] = inst->identity.rev.hart_major_rev;
    response->data[d++] = inst->identity.rev.device_rev;
    response->data[d++] = inst->identity.rev.software_rev;
    response->data[d++] = inst->identity.rev.hardware_rev;
    /* Flags byte */
    response->data[d++] = (uint8_t)(inst->identity.device_flags & 0xFF);
    /* Device ID: 3 bytes (MSB first) */
    uint32_t id = (uint32_t)inst->identity.device_id;
    response->data[d++] = (uint8_t)((id >> 16) & 0xFF);
    response->data[d++] = (uint8_t)((id >> 8) & 0xFF);
    response->data[d++] = (uint8_t)(id & 0xFF);

    response->data_len = d;

    /* Status = success */
    response->status[0] = 0x00;
    response->status[1] = 0x00;

    response->byte_count = response->data_len + 2;  /* +2 status bytes */
    return HART_ERR_NONE;
}

/* =========================================================================
 * L1 -- Command 1: Read Primary Variable
 *
 * Response: 4 bytes (IEEE 754 float) + unit code
 *   Bytes 0-3: PV value (big-endian float)
 *   Byte 4:    PV unit code
 *
 * This is the primary read command used in burst mode for high-speed
 * monitoring of the process variable.
 * ========================================================================= */

hart_error_t hart_cmd1_read_pv(const smart_instrument_t *inst,
                                hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    memset(response, 0, sizeof(hart_frame_t));
    response->delimiter = HART_DELIM_SLAVE_TO_MASTER;
    response->address.type = HART_FRAME_LONG;
    response->command = HART_CMD_READ_PV;
    response->is_response = true;

    hart_encode_float((float)inst->pv.value, &response->data[0]);
    response->data[4] = (uint8_t)inst->pv.unit;
    response->data_len = 5;

    response->status[0] = 0x00;
    response->status[1] = inst->status.raw;  /* Device status */

    response->byte_count = response->data_len + 2;
    return HART_ERR_NONE;
}

/* =========================================================================
 * L1 -- Command 2: Read Loop Current and Percent of Range
 *
 * Response: 8 bytes
 *   Bytes 0-3: Loop current (mA, IEEE 754 float)
 *   Bytes 4-7: Percent of range (%, IEEE 754 float)
 *
 * Used by handheld communicators and DCS to verify the analog
 * output matches the digital value (loop integrity check).
 * ========================================================================= */

hart_error_t hart_cmd2_read_current_and_pct(const smart_instrument_t *inst,
                                            hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    memset(response, 0, sizeof(hart_frame_t));
    response->delimiter = HART_DELIM_SLAVE_TO_MASTER;
    response->address.type = HART_FRAME_LONG;
    response->command = HART_CMD_READ_CURRENT_AND_PCT;
    response->is_response = true;

    hart_encode_float((float)inst->loop_current_ma, &response->data[0]);
    hart_encode_float((float)inst->percent_of_range, &response->data[4]);
    response->data_len = 8;

    response->status[0] = 0x00;
    response->status[1] = inst->status.raw;

    response->byte_count = response->data_len + 2;
    return HART_ERR_NONE;
}

/* =========================================================================
 * L1 -- Command 3: Read All Dynamic Variables
 *
 * Response: 24 bytes
 *   Bytes 0-3:  PV loop current (mA, float)
 *   Bytes 4-7:  PV value (float)
 *   Bytes 8-11: SV value (float)
 *   Bytes 12-15: TV value (float)
 *   Bytes 16-19: FV value (float)
 *   Bytes 20-23: PV engineering unit code (4 bytes, only byte 20 used)
 *
 * Provides a complete snapshot of all dynamic variables in one frame.
 * Efficient for burst-mode data acquisition.
 * ========================================================================= */

hart_error_t hart_cmd3_read_dynamic_vars(const smart_instrument_t *inst,
                                         hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    memset(response, 0, sizeof(hart_frame_t));
    response->delimiter = HART_DELIM_SLAVE_TO_MASTER;
    response->address.type = HART_FRAME_LONG;
    response->command = HART_CMD_READ_DYNAMIC_VARS;
    response->is_response = true;

    uint8_t d = 0;

    /* PV loop current (mA) */
    hart_encode_float((float)inst->loop_current_ma, &response->data[d]); d += 4;

    /* PV value */
    hart_encode_float((float)inst->pv.value, &response->data[d]); d += 4;

    /* SV value */
    hart_encode_float((float)inst->sv.value, &response->data[d]); d += 4;

    /* TV value */
    hart_encode_float((float)inst->tv.value, &response->data[d]); d += 4;

    /* FV value */
    hart_encode_float((float)inst->fv.value, &response->data[d]); d += 4;

    /* PV unit code as 4-byte field (only first byte meaningful) */
    memset(&response->data[d], 0, 4);
    response->data[d] = (uint8_t)inst->pv.unit;
    d += 4;

    response->data_len = d;

    response->status[0] = 0x00;
    response->status[1] = inst->status.raw;

    response->byte_count = response->data_len + 2;
    return HART_ERR_NONE;
}

/* =========================================================================
 * L1 -- Command 9: Read PV, SV, TV, FV with Their Unit Codes
 *
 * Response: variable-size
 *   Per variable: 1 byte slot, 1 byte unit code, 4 bytes float value
 *   Total: num_vars * 6 bytes
 *
 * Used by asset management systems to discover the device's full
 * variable configuration.
 * ========================================================================= */

hart_error_t hart_cmd9_read_pv_sv_tv_fv(const smart_instrument_t *inst,
                                        hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    memset(response, 0, sizeof(hart_frame_t));
    response->delimiter = HART_DELIM_SLAVE_TO_MASTER;
    response->address.type = HART_FRAME_LONG;
    response->command = HART_CMD_READ_PV_SV_TV_FV;
    response->is_response = true;

    uint8_t d = 0;

    /* PV: slot 0 */
    response->data[d++] = 0;  /* PV slot */
    response->data[d++] = (uint8_t)inst->pv.unit;
    hart_encode_float((float)inst->pv.value, &response->data[d]); d += 4;

    /* SV: slot 1 */
    response->data[d++] = 1;  /* SV slot */
    response->data[d++] = (uint8_t)inst->sv.unit;
    hart_encode_float((float)inst->sv.value, &response->data[d]); d += 4;

    /* TV: slot 2 */
    response->data[d++] = 2;  /* TV slot */
    response->data[d++] = (uint8_t)inst->tv.unit;
    hart_encode_float((float)inst->tv.value, &response->data[d]); d += 4;

    /* FV: slot 3 */
    response->data[d++] = 3;  /* FV slot */
    response->data[d++] = (uint8_t)inst->fv.unit;
    hart_encode_float((float)inst->fv.value, &response->data[d]); d += 4;

    response->data_len = d;

    response->status[0] = 0x00;
    response->status[1] = inst->status.raw;

    response->byte_count = response->data_len + 2;
    return HART_ERR_NONE;
}

/* =========================================================================
 * L1 -- Command 12: Read Message
 *
 * Response: 24 bytes of Packed ASCII message text.
 *
 * The message field is a free-form 32-character string used for
 * maintenance notes, calibration dates, or any purpose.
 * ========================================================================= */

hart_error_t hart_cmd12_read_message(const smart_instrument_t *inst,
                                     hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    memset(response, 0, sizeof(hart_frame_t));
    response->delimiter = HART_DELIM_SLAVE_TO_MASTER;
    response->address.type = HART_FRAME_LONG;
    response->command = HART_CMD_READ_MESSAGE;
    response->is_response = true;

    /* Pack message: space-pad to 24 bytes */
    memset(response->data, ' ', 24);
    size_t len = strlen(inst->text_fields.message);
    if (len > 24) len = 24;
    memcpy(response->data, inst->text_fields.message, len);
    response->data_len = 24;

    response->status[0] = 0x00;
    response->status[1] = inst->status.raw;

    response->byte_count = response->data_len + 2;
    return HART_ERR_NONE;
}

/* =========================================================================
 * L1 -- Command 13: Read Tag, Descriptor, Date
 *
 * Response: 24 bytes
 *   Bytes 0-5:   Tag (6 bytes Packed ASCII, HART 5 convention)
 *                Note: HART 7 extends to 8 bytes
 *   Bytes 6-17:  Descriptor (12 bytes, HART 5 convention)
 *                HART 7 extends to 16 bytes
 *   Bytes 18-20: Date (day, month, year-1900)
 *
 * This command is the standard way to identify a device by its
 * tag name (typically the P&ID tag number).
 * ========================================================================= */

hart_error_t hart_cmd13_read_tag_desc_date(const smart_instrument_t *inst,
                                           hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    memset(response, 0, sizeof(hart_frame_t));
    response->delimiter = HART_DELIM_SLAVE_TO_MASTER;
    response->address.type = HART_FRAME_LONG;
    response->command = HART_CMD_READ_TAG_DESC_DATE;
    response->is_response = true;

    uint8_t d = 0;

    /* Tag: 8 bytes for HART 7, space-padded */
    memset(&response->data[d], ' ', 8);
    memcpy(&response->data[d], inst->text_fields.tag, HART_TAG_LEN);
    d += 8;

    /* Descriptor: 16 bytes, space-padded */
    memset(&response->data[d], ' ', 16);
    size_t desc_len = strlen(inst->text_fields.descriptor);
    if (desc_len > 16) desc_len = 16;
    memcpy(&response->data[d], inst->text_fields.descriptor, desc_len);
    d += 16;

    /* Date: 3 bytes (day, month, year-1900) */
    response->data[d++] = inst->text_fields.date.day;
    response->data[d++] = inst->text_fields.date.month;
    response->data[d++] = (uint8_t)(inst->text_fields.date.year & 0xFF);

    response->data_len = d;

    response->status[0] = 0x00;
    response->status[1] = inst->status.raw;

    response->byte_count = response->data_len + 2;
    return HART_ERR_NONE;
}

/* =========================================================================
 * L1 -- Command 48: Read Additional Device Status
 *
 * Response: 8 bytes
 *   Bytes 0-5: Device-specific status
 *   Bytes 6-7: Extended device status
 *
 * Provides diagnostic information beyond the basic status byte.
 * ========================================================================= */

hart_error_t hart_cmd48_read_additional_status(const smart_instrument_t *inst,
                                                hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    memset(response, 0, sizeof(hart_frame_t));
    response->delimiter = HART_DELIM_SLAVE_TO_MASTER;
    response->address.type = HART_FRAME_LONG;
    response->command = HART_CMD_READ_ADDITIONAL_STATUS;
    response->is_response = true;

    uint8_t d = 0;

    /* Device-specific status bytes (simulated) */
    response->data[d++] = inst->status.raw;
    response->data[d++] = (inst->pv.limit_high_saturated ? 0x01 : 0x00);
    response->data[d++] = (inst->pv.limit_low_saturated ? 0x01 : 0x00);
    response->data[d++] = (inst->pv.alarm_high_active ? 0x01 : 0x00);
    response->data[d++] = (inst->pv.alarm_low_active ? 0x01 : 0x00);
    response->data[d++] = (uint8_t)inst->write_protect;

    /* Extended device status */
    response->data[d++] = 0x00;  /* Reserved */
    response->data[d++] = 0x00;  /* Reserved */

    response->data_len = d;

    response->status[0] = 0x00;
    response->status[1] = inst->status.raw;

    response->byte_count = response->data_len + 2;
    return HART_ERR_NONE;
}

/* =========================================================================
 * L3 -- Universal Command Dispatcher
 *
 * Routes a HART request to the appropriate command handler.
 * Supports commands 0, 1, 2, 3, 9, 12, 13, 48.
 * Returns HART_ERR_INVALID_COMMAND for unsupported commands.
 * ========================================================================= */

hart_error_t hart_process_command(const uint8_t cmd_byte,
                                  const smart_instrument_t *inst,
                                  hart_frame_t *response) {
    if (inst == NULL || response == NULL) {
        return HART_ERR_UNDEFINED;
    }

    switch (cmd_byte) {
        case HART_CMD_READ_UNIQUE_ID:
            return hart_cmd0_read_unique_id(inst, response);

        case HART_CMD_READ_PV:
            return hart_cmd1_read_pv(inst, response);

        case HART_CMD_READ_CURRENT_AND_PCT:
            return hart_cmd2_read_current_and_pct(inst, response);

        case HART_CMD_READ_DYNAMIC_VARS:
            return hart_cmd3_read_dynamic_vars(inst, response);

        case HART_CMD_READ_PV_SV_TV_FV:
            return hart_cmd9_read_pv_sv_tv_fv(inst, response);

        case HART_CMD_READ_MESSAGE:
            return hart_cmd12_read_message(inst, response);

        case HART_CMD_READ_TAG_DESC_DATE:
            return hart_cmd13_read_tag_desc_date(inst, response);

        case HART_CMD_READ_ADDITIONAL_STATUS:
            return hart_cmd48_read_additional_status(inst, response);

        default:
            return HART_ERR_INVALID_COMMAND;
    }
}

/* =========================================================================
 * L6 -- Loop Test Mode (Fixed Current Mode)
 *
 * Commands 40 (Enter) and 41 (Exit) fixed current mode.
 * In this mode, the analog output is set to a fixed mA value
 * independent of the process measurement. Used for:
 *   - Loop check (commissioning)
 *   - Safety system testing
 *   - Calibration of receiving devices
 *
 * WARNING: In fixed current mode, the analog output no longer
 * represents the process variable. Safety applications should be
 * bypassed before entering this mode.
 * ========================================================================= */

hart_error_t hart_enter_fixed_current_mode(smart_instrument_t *inst,
                                           double fixed_ma) {
    if (inst == NULL) { return HART_ERR_UNDEFINED; }
    if (fixed_ma < 3.5 || fixed_ma > 23.0) {
        return HART_ERR_INVALID_COMMAND;  /* Out of range */
    }

    inst->loop_current_ma = fixed_ma;
    inst->status.bits.analog_output_fixed = 1;
    inst->status.bits.analog_output_saturated = 0;

    return HART_ERR_NONE;
}

hart_error_t hart_exit_fixed_current_mode(smart_instrument_t *inst) {
    if (inst == NULL) { return HART_ERR_UNDEFINED; }

    /* Restore loop current from PV */
    inst->loop_current_ma = percent_to_ma(inst->percent_of_range,
                                           &inst->alarm_config);
    inst->status.bits.analog_output_fixed = 0;

    return HART_ERR_NONE;
}

/* =========================================================================
 * L6 -- Write PV Range (Command 35)
 *
 * Changes the PV upper and lower range values and the engineering unit.
 * The span must be >= sensor_minimum_span, and the range values must
 * be within the sensor limits.
 *
 * Request data format:
 *   Byte 0:     PV upper range value units code
 *   Bytes 1-4:  PV upper range value (IEEE 754 float)
 *   Bytes 5-8:  PV lower range value (IEEE 754 float)
 *   Bytes 9-12: PV damping value in seconds (IEEE 754 float)
 * ========================================================================= */

hart_error_t hart_write_pv_range(smart_instrument_t *inst,
                                 const uint8_t *request_data) {
    if (inst == NULL || request_data == NULL) {
        return HART_ERR_UNDEFINED;
    }

    if (inst->write_protect != WRITE_PROTECT_OFF) {
        return HART_ERR_WRITE_PROTECTED;
    }

    hart_unit_code_t new_unit = (hart_unit_code_t)request_data[0];
    float new_urv = hart_parse_float(&request_data[1]);
    float new_lrv = hart_parse_float(&request_data[5]);
    float new_damping = hart_parse_float(&request_data[9]);

    /* Validate: span >= minimum span */
    double new_span = (double)new_urv - (double)new_lrv;
    if (new_span < 0.0) new_span = -new_span;
    if (new_span < inst->range_config.sensor_minimum_span) {
        return HART_ERR_UNDEFINED;
    }

    /* Validate: within sensor limits */
    if (new_urv > inst->range_config.sensor_upper_limit ||
        new_lrv < inst->range_config.sensor_lower_limit) {
        return HART_ERR_UNDEFINED;
    }

    inst->range_config.upper_range_value = (double)new_urv;
    inst->range_config.lower_range_value = (double)new_lrv;
    inst->range_config.unit = new_unit;
    inst->pv.damping_value_seconds = (double)new_damping;

    inst->status.bits.configuration_changed = 1;

    return HART_ERR_NONE;
}

/* =========================================================================
 * L6 -- Trim Loop Current (Command 45/46)
 *
 * Command 45: Trim DAC Zero (adjust 4 mA point)
 * Command 46: Trim DAC Gain (adjust 20 mA point)
 *
 * These calibrate the digital-to-analog converter (DAC) output
 * against an external reference ammeter. The field device is
 * connected to a precision mA meter.
 *
 * Procedure (Command 45):
 *   1. Host commands device to output 4 mA
 *   2. Host reads external ammeter: say 3.95 mA
 *   3. Host writes the measured value via command 45
 *   4. Device adjusts DAC to correct the error
 *
 * In a full implementation, trim constants would be stored in
 * NVRAM. Here we simulate by storing in the instrument struct.
 * ========================================================================= */

hart_error_t hart_trim_dac_zero(smart_instrument_t *inst,
                                double measured_ma) {
    if (inst == NULL) { return HART_ERR_UNDEFINED; }
    if (inst->write_protect != WRITE_PROTECT_OFF) {
        return HART_ERR_WRITE_PROTECTED;
    }
    if (measured_ma < 3.0 || measured_ma > 5.0) {
        return HART_ERR_UNDEFINED;  /* Out of plausible range */
    }

    /* Simulate trim: adjust intercept to correct zero error */
    double error = measured_ma - 4.0;
    inst->xfer.intercept -= (error / inst->xfer.slope);

    inst->status.bits.configuration_changed = 1;
    return HART_ERR_NONE;
}

hart_error_t hart_trim_dac_gain(smart_instrument_t *inst,
                                double measured_ma) {
    if (inst == NULL) { return HART_ERR_UNDEFINED; }
    if (inst->write_protect != WRITE_PROTECT_OFF) {
        return HART_ERR_WRITE_PROTECTED;
    }
    if (measured_ma < 19.0 || measured_ma > 21.0) {
        return HART_ERR_UNDEFINED;  /* Out of plausible range */
    }

    /* Simulate trim: adjust slope to correct gain error */
    double expected = 20.0;
    if (fabs(measured_ma - expected) < 0.001) { return HART_ERR_NONE; }
    double ratio = expected / measured_ma;
    inst->xfer.slope *= ratio;

    inst->status.bits.configuration_changed = 1;
    return HART_ERR_NONE;
}

/* =========================================================================
 * L3 -- Burst Mode Configuration
 *
 * Burst mode allows a field device to autonomously transmit data
 * without being polled. The device continuously sends pre-defined
 * responses at regular intervals. Typical burst rates:
 *   - Command 1 (PV): 3-4 updates/second @ 1200 bps
 *   - Command 3 (Dynamic Vars): ~1 update/second
 *
 * Burst mode is used when real-time response is critical (safety
 * systems, fast loops). Only one master can be active on the bus
 * during burst mode (typically the primary master drops to
 * secondary, and the device becomes the de-facto master).
 * ========================================================================= */

hart_error_t hart_set_burst_mode(smart_instrument_t *inst,
                                 hart_burst_mode_t mode) {
    if (inst == NULL) { return HART_ERR_UNDEFINED; }

    /* Simplified: just record the burst mode selection */
    switch (mode) {
        case HART_BURST_OFF:
            break;
        case HART_BURST_PV:
            break;
        case HART_BURST_PV_PCT_MA:
            break;
        case HART_BURST_DYNAMIC_VARS:
            break;
        default:
            return HART_ERR_UNDEFINED;
    }

    /* In a full implementation, the device would start/stop
       autonomous frame transmission here. */

    return HART_ERR_NONE;
}
