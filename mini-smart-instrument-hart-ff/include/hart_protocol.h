#ifndef HART_PROTOCOL_H
#define HART_PROTOCOL_H

/**
 * @file    hart_protocol.h
 * @brief   HART Protocol Frame/Command Structures -- L1/L3/L4
 *
 * Implements HART (Highway Addressable Remote Transducer) protocol layers:
 *   - Physical layer: Bell 202 FSK (1200/2200 Hz)
 *   - Data link layer: Frame structure, address formats, checksum
 *   - Application layer: Universal, Common Practice, Device-Specific commands
 *
 * Knowledge Mapping:
 *   L1:  HART frame, preamble, delimiter, address, command byte, data,
 *        checksum, long/short address, master/slave, burst mode
 *   L3:  FSK modulation, message structure, command/response pair,
 *        multi-drop addressing (addresses 1-15)
 *   L4:  HCF SPEC-99 (Data Link Layer), HCF SPEC-127 (Universal Commands),
 *        HCF SPEC-151 (Common Practice Commands)
 *
 * References:
 *   HART Communication Foundation, "HART Physical Layer Specification", HCF_SPEC-54
 *   Romilly Bowden, "HART Field Communications Protocol -- A Technical Overview", 2018
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- HART Physical Layer Constants
 * ========================================================================= */

/** Bell 202 FSK modulation frequencies */
#define HART_FREQ_MARK    1200   /**< Logic 1 -- "Mark" tone */
#define HART_FREQ_SPACE   2200   /**< Logic 0 -- "Space" tone */
#define HART_BAUD_RATE    1200   /**< 1200 bits per second */

/** HART frame constants */
#define HART_PREAMBLE_MIN       5    /**< Minimum preamble characters (0xFF) */
#define HART_PREAMBLE_MAX       20   /**< Maximum preamble characters */
#define HART_FRAME_DELIMITER_LEN 1   /**< 1 byte delimiter */
#define HART_ADDR_LONG_LEN      5    /**< Long address = 5 bytes */
#define HART_ADDR_SHORT_LEN     1    /**< Short address = 1 byte (poll addr) */
#define HART_CMD_LEN            1    /**< Command byte = 1 byte */
#define HART_BYTE_COUNT_LEN     1    /**< Byte count = 1 byte */
#define HART_STATUS_LEN         2    /**< Response status = 2 bytes */
#define HART_CHECKSUM_LEN       1    /**< XOR checksum = 1 byte */
#define HART_MAX_DATA_LEN       255  /**< Max data in one frame (HART 5-7) */
#define HART_FRAME_MAX_LEN      288  /**< Worst-case frame size */

/** HART address types */
#define HART_ADDR_POLLING       0    /**< Short frame, polling addr 0 */
#define HART_ADDR_BURST         1    /**< Short frame, burst mode */

/** HART 5 master types */
#define HART_MASTER_PRIMARY     1    /**< Primary master (DCS/PLC/host) */
#define HART_MASTER_SECONDARY   2    /**< Secondary master (handheld config) */

/** Delimiter byte values */
#define HART_DELIM_MASTER_TO_SLAVE  0x02  /**< Master-to-slave, short frame */
#define HART_DELIM_SLAVE_TO_MASTER  0x06  /**< Slave-to-master, short frame */
#define HART_DELIM_BURST_SHORT      0x01  /**< Burst mode, short frame */

/* =========================================================================
 * L1 -- HART Address Formats
 *
 * Short Address (1 byte):
 *   Bits 7-4: unused (0)
 *   Bits 3-1: polling address (0-15, 0 = point-to-point)
 *   Bit 0:    master bit (0=primary, 1=secondary in request)
 *
 * Long Address (5 bytes):
 *   Byte 0: 0x80 | (device type code bits 2-0)
 *   Bytes 1-3: Device ID (24 bits)
 *   Byte 4: Manufacturer ID
 * ========================================================================= */

typedef union {
    struct {
        uint8_t polling_address  : 4;
        uint8_t _unused          : 3;
        uint8_t burst_mode_bit   : 1;
    } short_fields;
    uint8_t short_raw;
} hart_short_address_t;

typedef struct {
    uint8_t  upper_byte;       /**< Byte 0: 0x80 | device type extension */
    uint8_t  device_id_msb;    /**< Byte 1: Device ID [23:16] */
    uint8_t  device_id_mid;    /**< Byte 2: Device ID [15:8] */
    uint8_t  device_id_lsb;    /**< Byte 3: Device ID [7:0] */
    uint8_t  manufacturer_id;  /**< Byte 4: Manufacturer ID */
} hart_long_address_t;

/** Unified HART address */
typedef enum {
    HART_FRAME_SHORT = 0,
    HART_FRAME_LONG  = 1
} hart_address_type_t;

typedef struct {
    hart_address_type_t type;
    union {
        hart_short_address_t short_addr;
        hart_long_address_t  long_addr;
    } addr;
} hart_address_t;

/* =========================================================================
 * L1 -- HART Command Structure
 *
 * Command byte format:
 *   Bit 7:    Reserved (0)
 *   Bits 6-5: Command type
 *              00 = Universal (0-30)
 *              01 = Common Practice (32-126)
 *              10 = Device-Specific (128-253)
 *   Bits 4-0: Command number [0-30]
 * ========================================================================= */

/** HART command categories */
typedef enum {
    HART_CMD_CAT_UNIVERSAL       = 0,  /**< Commands 0-30 -- all devices */
    HART_CMD_CAT_COMMON_PRACTICE = 1,  /**< Commands 32-126 -- most devices */
    HART_CMD_CAT_DEVICE_SPECIFIC = 2   /**< Commands 128-253 -- one device */
} hart_command_category_t;

/** Universal Commands (subset) */
typedef enum {
    HART_CMD_READ_UNIQUE_ID          = 0,   /**< Read unique identifier */
    HART_CMD_READ_PV                 = 1,   /**< Read primary variable */
    HART_CMD_READ_CURRENT_AND_PCT    = 2,   /**< Read loop current and % range */
    HART_CMD_READ_DYNAMIC_VARS       = 3,   /**< Read all dynamic variables */
    HART_CMD_READ_PV_SV_TV_FV        = 9,   /**< Read PV, SV, TV, FV + unit codes */
    HART_CMD_READ_MESSAGE            = 12,  /**< Read message */
    HART_CMD_READ_TAG_DESC_DATE      = 13,  /**< Read tag, descriptor, date */
    HART_CMD_READ_PV_SENSOR_INFO     = 14,  /**< Read PV sensor info */
    HART_CMD_READ_OUTPUT_INFO        = 15,  /**< Read output information */
    HART_CMD_READ_FINAL_ASSEMBLY     = 16,  /**< Read final assembly number */
    HART_CMD_WRITE_MESSAGE           = 17,  /**< Write message */
    HART_CMD_WRITE_TAG_DESC_DATE     = 18,  /**< Write tag, descriptor, date */
    HART_CMD_WRITE_FINAL_ASSEMBLY    = 19,  /**< Write final assembly number */
    HART_CMD_READ_ADDITIONAL_STATUS  = 48,  /**< Read additional device status */
    HART_CMD_READ_DYNAMIC_VAR_CLASS  = 50   /**< Read dynamic variable classif. */
} hart_universal_cmd_t;

/** Common Practice Commands (subset) */
typedef enum {
    HART_CMD_READ_TRANSMITTER_VARS  = 33,  /**< Read transmitter variables */
    HART_CMD_WRITE_PV_RANGE         = 35,  /**< Write PV range values */
    HART_CMD_SET_PV_UPPER           = 37,  /**< Set upper range value */
    HART_CMD_SET_PV_LOWER           = 38,  /**< Set lower range value */
    HART_CMD_RESET_CONFIG_CHANGED   = 39,  /**< Reset "configuration changed" */
    HART_CMD_ENTER_FIXED_CURRENT    = 40,  /**< Enter fixed current mode */
    HART_CMD_EXIT_FIXED_CURRENT     = 41,  /**< Exit fixed current mode */
    HART_CMD_PERFORM_SELF_TEST      = 41,  /**< Perform device self-test */
    HART_CMD_WRITE_PV_DAMPING       = 34,  /**< Write PV damping value */
    HART_CMD_TRIM_LOOP_CURRENT_ZERO = 45,  /**< Trim DAC zero */
    HART_CMD_TRIM_LOOP_CURRENT_GAIN = 46,  /**< Trim DAC gain */
    HART_CMD_WRITE_PV_XFER_FUNCTION = 49,  /**< Write PV transfer function */
    HART_CMD_READ_DEVICE_VAR_INFO   = 54,  /**< Read device variable info */
    HART_CMD_WRITE_DEVICE_VAR_UNIT  = 56   /**< Write device variable unit */
} hart_common_practice_cmd_t;

/* =========================================================================
 * L1 -- HART Frame Buffer
 *
 * Frame Layout (request):
 *   [PREAMBLE] [DELIM] [ADDR] [CMD] [BCNT] [DATA...] [CHK]
 *
 * Frame Layout (response):
 *   [PREAMBLE] [DELIM] [ADDR] [CMD] [BCNT] [STATUS] [DATA...] [CHK]
 * ========================================================================= */

/** HART communication error codes */
typedef enum {
    HART_ERR_NONE              = 0,
    HART_ERR_PARITY            = 1,
    HART_ERR_OVERRUN           = 2,
    HART_ERR_FRAMING           = 3,
    HART_ERR_CHECKSUM          = 4,
    HART_ERR_RX_OVERFLOW       = 5,
    HART_ERR_LONGITUDINAL      = 8,
    HART_ERR_BUFFER_OVERFLOW   = 16,
    HART_ERR_UNDEFINED         = 32,
    HART_ERR_INVALID_ADDRESS   = 33,
    HART_ERR_INVALID_COMMAND   = 64,
    HART_ERR_WRITE_PROTECTED   = 65,
    HART_ERR_BUSY              = 66,
    HART_ERR_COLD_START        = 67,
    HART_ERR_FIELD_DEVICE_FAULT = 68
} hart_error_t;

/** Response code bytes */
#define HART_RESP_SUCCESS          0x0000

/** First byte response codes (command-specific errors) */
#define HART_RESP1_INVALID_SELECTION   0x02
#define HART_RESP1_PASSED_PARAM_TOO_LARGE  0x03
#define HART_RESP1_PASSED_PARAM_TOO_SMALL  0x04
#define HART_RESP1_TOO_FEW_DATA_BYTES     0x05
#define HART_RESP1_IN_APPLIED_PROCESS     0x08
#define HART_RESP1_ACCESS_RESTRICTED      0x0C
#define HART_RESP1_DEVICE_BUSY            0x20

/** The HART frame structure -- complete frame ready for transmission */
typedef struct {
    uint8_t    preamble_count;        /**< Number of preamble FF bytes */
    uint8_t    delimiter;             /**< Delimiter byte */
    hart_address_t address;           /**< Short or long address */
    uint8_t    command;               /**< Command byte */
    uint8_t    byte_count;            /**< Number of status+data bytes */
    uint8_t    status[2];             /**< Response status (response only) */
    uint8_t    data[HART_MAX_DATA_LEN]; /**< Command data */
    uint8_t    data_len;              /**< Actual data length used */
    uint8_t    checksum;              /**< XOR checksum */
    bool       is_response;           /**< true = response, false = request */
} hart_frame_t;

/** HART device variable code */
typedef struct {
    uint8_t   variable_code;         /**< 0=PV, 1=SV, 2=TV, 3=FV */
    uint8_t   unit_code;             /**< Engineering unit code */
    uint8_t   classification;        /**< Variable classification */
    uint8_t   device_family;         /**< Device family */
    float     value;                 /**< IEEE 754 float */
} hart_device_variable_t;

/** Burst mode configuration */
typedef enum {
    HART_BURST_OFF             = 0,
    HART_BURST_PV              = 1,
    HART_BURST_PV_PCT_MA       = 2,
    HART_BURST_DYNAMIC_VARS    = 3
} hart_burst_mode_t;

/* =========================================================================
 * L1/L3 -- HART Protocol API Functions
 * ========================================================================= */

/**
 * Compute the longitudinal parity (XOR) checksum over frame bytes.
 * Checksum = XOR of all bytes from start byte (after preamble) up to
 * but not including the checksum byte itself.
 *
 * @param  buf   Frame buffer starting at delimiter
 * @param  len   Number of bytes to XOR
 * @return 8-bit XOR checksum
 */
uint8_t hart_compute_checksum(const uint8_t *buf, uint8_t len);

/**
 * Initialize a HART frame with default values.
 * Sets 5 preambles, master-to-slave delimiter, long address format.
 *
 * @param  frame  Pointer to frame to initialize
 */
void hart_frame_init(hart_frame_t *frame);

/**
 * Build a long address from device identity fields.
 *
 * @param  manufacturer_id  HCF manufacturer ID
 * @param  device_type_code  Device type code
 * @param  device_id         Full 24-bit device ID
 * @param  out_addr          Output long address
 */
void hart_build_long_address(uint8_t manufacturer_id, uint8_t device_type_code,
                             uint32_t device_id, hart_long_address_t *out_addr);

/**
 * Set the command byte for a frame, encoding the category and number.
 *
 * @param  frame     Target frame
 * @param  category  Universal / Common Practice / Device-Specific
 * @param  cmd_num   Command number within category
 */
void hart_frame_set_command(hart_frame_t *frame, hart_command_category_t category,
                            uint8_t cmd_num);

/**
 * Encode a HART frame into a wire-format byte buffer.
 * Returns the total number of bytes written (preamble+delim+addr+...+checksum).
 *
 * @param  frame       Input frame structure
 * @param  out_buffer   Output buffer (at least HART_FRAME_MAX_LEN bytes)
 * @param  buf_size     Size of output buffer
 * @return Number of bytes written, or 0 on error
 */
uint16_t hart_frame_encode(const hart_frame_t *frame, uint8_t *out_buffer,
                           uint16_t buf_size);

/**
 * Decode a wire-format byte buffer into a HART frame structure.
 *
 * @param  buffer      Input raw bytes
 * @param  buf_len     Number of bytes in buffer
 * @param  out_frame   Output decoded frame
 * @return HART_ERR_NONE on success, error code otherwise
 */
hart_error_t hart_frame_decode(const uint8_t *buffer, uint16_t buf_len,
                               hart_frame_t *out_frame);

/**
 * Check if a received frame is valid: correct preambles, valid delimiter,
 * proper byte counting, correct checksum.
 *
 * @param  frame  Decoded frame to validate
 * @return true if frame is well-formed
 */
bool hart_frame_validate(const hart_frame_t *frame);

/**
 * Parse a float from HART's 4-byte IEEE 754 big-endian representation.
 *
 * @param  data  Pointer to 4 bytes of big-endian float data
 * @return Decoded float value
 */
float hart_parse_float(const uint8_t *data);

/**
 * Encode a float into HART's 4-byte IEEE 754 big-endian representation.
 *
 * @param  value  Float to encode
 * @param  out    4-byte output buffer
 */
void hart_encode_float(float value, uint8_t *out);

/**
 * Debug helper: print a human-readable frame summary.
 *
 * @param  frame  Frame to describe
 */
void hart_frame_dump(const hart_frame_t *frame);

/* Use smart_instrument_t from smart_instrument.h */
#include "smart_instrument.h"

/**
 * Process a HART command and generate the response frame.
 * Dispatches universal commands (0, 1, 2, 3, 9, 12, 13, 48).
 *
 * @param  cmd_byte   HART command byte
 * @param  inst       Instrument state (read-only)
 * @param  response   Output response frame
 * @return HART_ERR_NONE on success, error code otherwise
 */
hart_error_t hart_process_command(uint8_t cmd_byte,
                                  const smart_instrument_t *inst,
                                  hart_frame_t *response);

/**
 * Enter fixed current mode (Command 40).
 * Sets analog output to a fixed mA value for loop testing.
 *
 * @param  inst      Instrument (modified)
 * @param  fixed_ma  Desired fixed current (3.5-23.0 mA)
 * @return Error code
 */
hart_error_t hart_enter_fixed_current_mode(smart_instrument_t *inst,
                                           double fixed_ma);

/**
 * Exit fixed current mode (Command 41).
 * Restores normal PV-driven analog output.
 *
 * @param  inst  Instrument (modified)
 * @return Error code
 */
hart_error_t hart_exit_fixed_current_mode(smart_instrument_t *inst);

/**
 * Write PV range values (Command 35).
 * Changes URV, LRV, unit, and damping.
 *
 * @param  inst          Instrument (modified)
 * @param  request_data  10-byte request payload
 * @return Error code
 */
hart_error_t hart_write_pv_range(smart_instrument_t *inst,
                                 const uint8_t *request_data);

/**
 * Trim DAC zero (Command 45).
 *
 * @param  inst         Instrument (modified)
 * @param  measured_ma  Actual measured loop current
 * @return Error code
 */
hart_error_t hart_trim_dac_zero(smart_instrument_t *inst, double measured_ma);

/**
 * Trim DAC gain (Command 46).
 *
 * @param  inst         Instrument (modified)
 * @param  measured_ma  Actual measured loop current
 * @return Error code
 */
hart_error_t hart_trim_dac_gain(smart_instrument_t *inst, double measured_ma);

/**
 * Set burst mode configuration.
 *
 * @param  inst  Instrument (modified)
 * @param  mode  Burst mode
 * @return Error code
 */
hart_error_t hart_set_burst_mode(smart_instrument_t *inst,
                                 hart_burst_mode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* HART_PROTOCOL_H */
