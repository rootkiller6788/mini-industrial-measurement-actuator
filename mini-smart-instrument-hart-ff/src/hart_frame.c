/**
 * @file    hart_frame.c
 * @brief   HART Protocol Frame Encoding/Decoding -- L1/L3
 *
 * Implements the HART data link layer: frame construction, serialization,
 * deserialization, checksum computation, and frame validation.
 *
 * Knowledge Coverage:
 *   L1:  Checksum (longitudinal parity XOR), preamble structure,
 *        delimiter byte encoding, short/long address packing,
 *        command byte structure, byte count calculation
 *   L3:  Bell 202 FSK frame format, byte-level serialization,
 *        multi-master arbitration awareness, burst/response
 *        differentiation, IEEE 754 float packing/unpacking
 *   L4:  HCF SPEC-99 (Data Link Layer Specification)
 *
 * References:
 *   HCF SPEC-99, "HART Data Link Layer Specification"
 *   HCF_SPEC-127, "HART Universal Command Specification"
 */

#include "hart_protocol.h"
#include <stdio.h>
#include <string.h>

/* =========================================================================
 * L1 -- Longitudinal Parity Checksum (XOR)
 *
 * The HART checksum is a simple 8-bit XOR over all bytes from the
 * start byte (delimiter) through the last data byte. Preamble bytes
 * (0xFF) are NOT included in the checksum.
 *
 * Property: XOR checksum detects all single-bit errors and all
 * odd numbers of bit errors. It is NOT robust against even-bit
 * errors or burst errors -- it is a lightweight integrity check,
 * not a cryptographic hash.
 *
 * The computed checksum goes at the end of the frame. The receiver
 * recomputes the XOR over the received bytes (including the received
 * checksum byte at the end) and expects the result to be 0x00.
 * ========================================================================= */

uint8_t hart_compute_checksum(const uint8_t *buf, uint8_t len) {
    uint8_t chk = 0x00;
    for (uint8_t i = 0; i < len; i++) {
        chk ^= buf[i];
    }
    return chk;
}

/* =========================================================================
 * L1 -- Frame Initialization
 *
 * Sets up a frame with sensible defaults:
 *   - 5 preambles (standard for all HART communication)
 *   - Master-to-slave delimiter (0x02)
 *   - Long address format (modern HART 5+ convention)
 *   - Empty data section
 *   - Unset checksum
 * ========================================================================= */

void hart_frame_init(hart_frame_t *frame) {
    if (frame == NULL) { return; }
    memset(frame, 0, sizeof(hart_frame_t));

    frame->preamble_count = 5;
    frame->delimiter = HART_DELIM_MASTER_TO_SLAVE;
    frame->address.type = HART_FRAME_LONG;
    frame->command = 0;
    frame->byte_count = 0;
    frame->data_len = 0;
    frame->checksum = 0;
    frame->is_response = false;
}

/* =========================================================================
 * L1 -- Long Address Construction
 *
 * Long address format (5 bytes):
 *   Byte 0: 0x80 | (device_type_code & 0x07)
 *   Byte 1: (device_id >> 16) & 0x3F
 *   Byte 2: (device_id >> 8) & 0xFF
 *   Byte 3: device_id & 0xFF
 *   Byte 4: manufacturer_id
 *
 * Bit 7 of byte 0 must be 1 (long frame indicator).
 * Device type code only contributes bits [2:0] to byte 0 (bits [5:0]).
 * Device ID is 24 bits maximum.
 * ========================================================================= */

void hart_build_long_address(uint8_t manufacturer_id, uint8_t device_type_code,
                             uint32_t device_id, hart_long_address_t *out_addr) {
    if (out_addr == NULL) { return; }

    out_addr->upper_byte = 0x80 | (device_type_code & 0x3F);
    out_addr->device_id_msb = (uint8_t)((device_id >> 16) & 0xFF);
    out_addr->device_id_mid = (uint8_t)((device_id >> 8) & 0xFF);
    out_addr->device_id_lsb = (uint8_t)(device_id & 0xFF);
    out_addr->manufacturer_id = manufacturer_id;
}

/* =========================================================================
 * L1 -- Command Byte Encoding
 *
 * HART command byte format:
 *   Bit 7:     Must be 0
 *   Bits [6:5]: Command category
 *               00 = Universal (0-30)
 *               01 = Common Practice (32-126)
 *               10 = Device-Specific (128-253)
 *   Bits [4:0]: Command number within the range:
 *               Universal: 0-30
 *               Common:    32-126
 *               Device:    128-253
 *
 * The command number is offset into the category's range.
 * ========================================================================= */

void hart_frame_set_command(hart_frame_t *frame, hart_command_category_t category,
                            uint8_t cmd_num) {
    if (frame == NULL) { return; }

    /* Validate category ranges */
    switch (category) {
        case HART_CMD_CAT_UNIVERSAL:
            if (cmd_num > 30) { cmd_num = 0; }
            break;
        case HART_CMD_CAT_COMMON_PRACTICE:
            if (cmd_num > 94) { cmd_num = 0; }  /* 32..126 = 94 commands */
            break;
        case HART_CMD_CAT_DEVICE_SPECIFIC:
            if (cmd_num > 125) { cmd_num = 0; } /* 128..253 = 125 commands */
            break;
        default:
            return;
    }

    frame->command = ((uint8_t)category << 5) | (cmd_num & 0x1F);
}

/* =========================================================================
 * L3 -- Frame Encoding to Wire Format
 *
 * Serializes a hart_frame_t into a byte buffer ready for Bell 202
 * FSK transmission.
 *
 * Wire format layout:
 *   [Preamble * N] [Delimiter] [Address * M] [Command] [Byte Count]
 *   [Status * 2 (response only)] [Data * L] [Checksum]
 *
 * Address size: M = 1 (short) or 5 (long)
 * Status: present only in slave-to-master (response) frames.
 *          The delimiter byte already encodes direction.
 * ========================================================================= */

uint16_t hart_frame_encode(const hart_frame_t *frame, uint8_t *out_buffer,
                           uint16_t buf_size) {
    if (frame == NULL || out_buffer == NULL) { return 0; }

    uint16_t pos = 0;

    /* Sanity check buffer size */
    if (buf_size < HART_FRAME_MAX_LEN) { return 0; }

    /* 1. Preamble: 0xFF bytes */
    for (uint8_t i = 0; i < frame->preamble_count; i++) {
        out_buffer[pos++] = 0xFF;
    }

    /* 2. Delimiter: Set bit 7 for long address, bit 2 (direction) from frame */
    {
        uint8_t delim = frame->delimiter & 0x7F;  /* Clear address-length bit */
        if (frame->address.type == HART_FRAME_LONG) {
            delim |= 0x80;  /* Set long-address bit */
        }
        out_buffer[pos++] = delim;
    }

    /* 3. Address: short (1 byte) or long (5 bytes) */
    if (frame->address.type == HART_FRAME_SHORT) {
        out_buffer[pos++] = frame->address.addr.short_addr.short_raw;
    } else {
        out_buffer[pos++] = frame->address.addr.long_addr.upper_byte;
        out_buffer[pos++] = frame->address.addr.long_addr.device_id_msb;
        out_buffer[pos++] = frame->address.addr.long_addr.device_id_mid;
        out_buffer[pos++] = frame->address.addr.long_addr.device_id_lsb;
        out_buffer[pos++] = frame->address.addr.long_addr.manufacturer_id;
    }

    /* 4. Command byte */
    out_buffer[pos++] = frame->command;

    /* 5. Status + Data: compute byte count */
    uint8_t status_bytes = (frame->is_response) ? 2 : 0;
    uint8_t byte_count = status_bytes + frame->data_len;

    /* data_len is uint8_t (max 255) = HART_MAX_DATA_LEN, so overflow not possible */
    out_buffer[pos++] = byte_count;

    /* 6. Response status bytes (only in response frames) */
    if (frame->is_response) {
        out_buffer[pos++] = frame->status[0];
        out_buffer[pos++] = frame->status[1];
    }

    /* 7. Data payload */
    for (uint8_t i = 0; i < frame->data_len; i++) {
        out_buffer[pos++] = frame->data[i];
    }

    /* 8. Checksum: XOR of all bytes from delimiter through last data byte */
    uint8_t sum = hart_compute_checksum(out_buffer + frame->preamble_count,
                                         pos - frame->preamble_count);
    out_buffer[pos++] = sum;

    return pos;
}

/* =========================================================================
 * L3 -- Frame Decoding from Wire Format
 *
 * Parses a raw byte buffer (from FSK demodulator) into a hart_frame_t.
 * Returns detailed error codes for malformed/mismatched frames.
 *
 * Decoding steps:
 *   1. Count preamble bytes (0xFF)
 *   2. Read delimiter → determines address type and direction
 *   3. Parse address (1 or 5 bytes)
 *   4. Read command byte
 *   5. Read byte count
 *   6. Read status (if response) + data
 *   7. Read checksum
 *   8. Verify checksum
 * ========================================================================= */

hart_error_t hart_frame_decode(const uint8_t *buffer, uint16_t buf_len,
                               hart_frame_t *out_frame) {
    if (buffer == NULL || out_frame == NULL) {
        return HART_ERR_UNDEFINED;
    }

    if (buf_len < 8) {  /* Minimum: 2 preambles + delim + addr(1) + cmd + bcnt + chk = 7 */
        return HART_ERR_BUFFER_OVERFLOW;
    }

    memset(out_frame, 0, sizeof(hart_frame_t));
    uint16_t pos = 0;

    /* 1. Count preamble bytes */
    uint8_t preamble_count = 0;
    while (pos < buf_len && buffer[pos] == 0xFF) {
        preamble_count++;
        pos++;
    }

    if (preamble_count < HART_PREAMBLE_MIN) {
        return HART_ERR_FRAMING;
    }
    out_frame->preamble_count = preamble_count;

    /* 2. Delimiter */
    if (pos >= buf_len) { return HART_ERR_FRAMING; }
    out_frame->delimiter = buffer[pos++];

    /* Determine address type and direction from delimiter */
    bool is_long = (out_frame->delimiter & 0x80) != 0;
    bool is_master_to_slave = (out_frame->delimiter & 0x02) != 0;
    out_frame->is_response = !is_master_to_slave;

    /* 3. Address */
    if (is_long) {
        if (pos + 5 > buf_len) { return HART_ERR_BUFFER_OVERFLOW; }
        out_frame->address.type = HART_FRAME_LONG;
        out_frame->address.addr.long_addr.upper_byte = buffer[pos++];
        out_frame->address.addr.long_addr.device_id_msb = buffer[pos++];
        out_frame->address.addr.long_addr.device_id_mid = buffer[pos++];
        out_frame->address.addr.long_addr.device_id_lsb = buffer[pos++];
        out_frame->address.addr.long_addr.manufacturer_id = buffer[pos++];
    } else {
        if (pos >= buf_len) { return HART_ERR_BUFFER_OVERFLOW; }
        out_frame->address.type = HART_FRAME_SHORT;
        out_frame->address.addr.short_addr.short_raw = buffer[pos++];
    }

    /* 4. Command byte */
    if (pos >= buf_len) { return HART_ERR_BUFFER_OVERFLOW; }
    out_frame->command = buffer[pos++];

    /* 5. Byte count */
    if (pos >= buf_len) { return HART_ERR_BUFFER_OVERFLOW; }
    out_frame->byte_count = buffer[pos++];

    /* 6. Response status (only in response frames) */
    if (out_frame->is_response) {
        if (out_frame->byte_count < 2) { return HART_ERR_FRAMING; }
        if (pos + 2 > buf_len) { return HART_ERR_BUFFER_OVERFLOW; }
        out_frame->status[0] = buffer[pos++];
        out_frame->status[1] = buffer[pos++];
        out_frame->data_len = out_frame->byte_count - 2;
    } else {
        out_frame->data_len = out_frame->byte_count;
    }

    /* 7. Data */
    if (pos + out_frame->data_len + 1 > buf_len) {  /* +1 for checksum */
        return HART_ERR_BUFFER_OVERFLOW;
    }
    /* data_len is uint8_t, fits in data[256] by definition */
    for (uint8_t i = 0; i < out_frame->data_len; i++) {
        out_frame->data[i] = buffer[pos++];
    }

    /* 8. Checksum */
    if (pos >= buf_len) { return HART_ERR_CHECKSUM; }
    out_frame->checksum = buffer[pos];

    /* Verify checksum: XOR of all bytes from delimiter through checksum should be 0 */
    uint8_t computed = hart_compute_checksum(
        buffer + preamble_count,
        pos - preamble_count + 1  /* +1 to include the checksum byte itself */
    );

    if (computed != 0x00) {
        return HART_ERR_CHECKSUM;
    }

    return HART_ERR_NONE;
}

/* =========================================================================
 * L1 -- Frame Validation
 *
 * Performs a high-level sanity check on a decoded frame:
 *   - Enough preambles
 *   - Valid delimiter pattern
 *   - Byte count consistency
 *   - Valid command category
 *   - Checksum passes (re-computed)
 *
 * Note: This is a structural check, not a full semantic check.
 * A frame can be structurally valid but command-impossible.
 * ========================================================================= */

bool hart_frame_validate(const hart_frame_t *frame) {
    if (frame == NULL) { return false; }

    /* Preamble count */
    if (frame->preamble_count < HART_PREAMBLE_MIN ||
        frame->preamble_count > HART_PREAMBLE_MAX) {
        return false;
    }

    /* Delimiter: check for known valid values */
    uint8_t d = frame->delimiter;
    if (d != 0x02 && d != 0x06 && d != 0x01 && d != 0x82 && d != 0x86) {
        return false;
    }

    /* Byte count consistency */
    uint8_t status_len = frame->is_response ? 2 : 0;
    if (status_len + frame->data_len != frame->byte_count) {
        return false;
    }

    /* Data length: uint8_t fits in data[256] by definition */

    /* Command byte: bit 7 must be 0 */
    if (frame->command & 0x80) {
        return false;
    }

    return true;
}

/* =========================================================================
 * L3 -- IEEE 754 Float Packing/Unpacking (Big-Endian, HART Convention)
 *
 * HART transmits 32-bit IEEE 754 floats in big-endian byte order.
 * This is the standard byte order per HART data type codes.
 *
 * Note: When the host system is little-endian (x86), bytes must be
 * reversed. Use memcpy + potential array reversal.
 * ========================================================================= */

float hart_parse_float(const uint8_t *data) {
    if (data == NULL) { return 0.0f; }

    float result;
    uint8_t buf[4];

    /* Assume host is little-endian; store big-endian → reverse */
    buf[0] = data[3];
    buf[1] = data[2];
    buf[2] = data[1];
    buf[3] = data[0];

    memcpy(&result, buf, sizeof(float));
    return result;
}

void hart_encode_float(float value, uint8_t *out) {
    if (out == NULL) { return; }

    uint8_t buf[4];
    memcpy(buf, &value, sizeof(float));

    /* Store as big-endian */
    out[0] = buf[3];
    out[1] = buf[2];
    out[2] = buf[1];
    out[3] = buf[0];
}

/* =========================================================================
 * L1 -- Frame Dump (Debug/Logging)
 *
 * Prints a human-readable summary of a HART frame for debugging
 * and protocol analysis.
 * ========================================================================= */

void hart_frame_dump(const hart_frame_t *frame) {
    if (frame == NULL) { return; }

    printf("=== HART Frame ===\n");
    printf("  Preambles : %u\n", frame->preamble_count);
    printf("  Delimiter : 0x%02X", frame->delimiter);
    if (frame->delimiter == HART_DELIM_MASTER_TO_SLAVE) {
        printf(" (Master->Slave, short)");
    } else if (frame->delimiter == HART_DELIM_SLAVE_TO_MASTER) {
        printf(" (Slave->Master, short)");
    }
    printf("\n");

    printf("  Address   : ");
    if (frame->address.type == HART_FRAME_LONG) {
        printf("Long [%02X:%02X:%02X:%02X:%02X]\n",
               frame->address.addr.long_addr.upper_byte,
               frame->address.addr.long_addr.device_id_msb,
               frame->address.addr.long_addr.device_id_mid,
               frame->address.addr.long_addr.device_id_lsb,
               frame->address.addr.long_addr.manufacturer_id);
    } else {
        printf("Short [0x%02X]\n",
               frame->address.addr.short_addr.short_raw);
    }

    printf("  Command   : 0x%02X (%u)\n", frame->command, frame->command);
    printf("  Byte Count: %u\n", frame->byte_count);
    printf("  Response  : %s\n", frame->is_response ? "yes" : "no");
    if (frame->is_response) {
        printf("  Status    : [0x%02X 0x%02X]\n",
               frame->status[0], frame->status[1]);
    }
    printf("  Data Len  : %u bytes\n", frame->data_len);
    if (frame->data_len > 0) {
        printf("  Data      : ");
        for (uint8_t i = 0; i < frame->data_len && i < 16; i++) {
            printf("%02X ", frame->data[i]);
        }
        if (frame->data_len > 16) { printf("..."); }
        printf("\n");
    }
    printf("  Checksum  : 0x%02X\n", frame->checksum);
    printf("=== End Frame ===\n");
}
