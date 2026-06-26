#ifndef DEVICE_DESCRIPTION_H
#define DEVICE_DESCRIPTION_H

/**
 * @file    device_description.h
 * @brief   Electronic Device Description (EDD/DDL) -- L1/L2/L4
 *
 * Implements core structures for parsing and interpreting Electronic Device
 * Description Language (EDDL) files as standardized in IEC 61804-3.
 *
 * EDDL is the international standard (IEC 61804-3) method for describing
 * the capabilities, parameters, and operation of intelligent field devices.
 * Used by HART, Foundation Fieldbus, and PROFIBUS PA.
 *
 * Knowledge Mapping:
 *   L1:  EDD/DDL definition, Device Description (DD), CFF file,
 *        capability file, parameter definitions, menu structure,
 *        method definitions
 *   L2:  FDT/DTM (Field Device Tool / Device Type Manager),
 *        P&ID tag-to-device mapping, commissioning workflow
 *   L4:  IEC 61804-3 (Function blocks for process control -- EDDL),
 *        HCF SPEC-500 (EDDL specification for HART devices),
 *        NAMUR NE 105 (Specifications for integrating fieldbus devices)
 */

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * L1 -- EDDL Token Types
 *
 * EDDL is a structured text language similar to a declarative markup.
 * The parser identifies these token types during lexical analysis.
 * ========================================================================= */

typedef enum {
    DD_TOKEN_KEYWORD  = 0,    /**< VARIABLE, MENU, METHOD, LABEL, etc. */
    DD_TOKEN_IDENTIFIER = 1,  /**< User-defined names */
    DD_TOKEN_NUMBER   = 2,    /**< Integer or float literal */
    DD_TOKEN_STRING   = 3,    /**< Quoted string literal */
    DD_TOKEN_OPERATOR = 4,    /**< = { } ; , ( ) */
    DD_TOKEN_TYPE     = 5,    /**< float, int, bit_enumerated, ASCII, etc. */
    DD_TOKEN_EOF      = 6     /**< End of file */
} dd_token_type_t;

/** EDDL variable type -- the data types used in DD files */
typedef enum {
    DD_VAR_DOUBLE          = 0,  /**< IEEE 754 double precision */
    DD_VAR_FLOAT           = 1,  /**< IEEE 754 single precision */
    DD_VAR_INTEGER         = 2,  /**< 32-bit signed integer */
    DD_VAR_UNSIGNED_INTEGER = 3, /**< 32-bit unsigned integer */
    DD_VAR_BIT_ENUMERATED   = 4, /**< Bit-mapped enumeration */
    DD_VAR_ASCII            = 5, /**< Packed ASCII string */
    DD_VAR_VISIBLE_STRING   = 6, /**< ISO Latin-1 string */
    DD_VAR_OCTET_STRING     = 7, /**< Raw bytes */
    DD_VAR_DATE             = 8, /**< Date: day/month/year */
    DD_VAR_TIME             = 9, /**< Time: hours/min/sec/millisec */
    DD_VAR_TIME_VALUE       = 10,/**< Absolute time */
    DD_VAR_DURATION         = 11,/**< Duration in milliseconds */
    DD_VAR_BIT_STRING       = 12,/**< Arbitrary-length bit string */
    DD_VAR_PASSWORD         = 13,/**< Password field */
    DD_VAR_REFERENCE_ARRAY  = 14 /**< Array of indices */
} dd_variable_type_t;

/** EDDL label -- used for operator display */
typedef struct {
    char      text[64];           /**< Display label */
    char      help[256];          /**< Help string */
    uint16_t  language_code;      /**< Language (ISO 639) */
} dd_label_t;

/** EDDL variable definition -- the fundamental unit of DD */
typedef struct {
    uint16_t   variable_index;        /**< OD index */
    char       variable_name[32];     /**< EDDL variable name */
    dd_variable_type_t var_type;     /**< Data type */
    uint8_t    size_bytes;            /**< Memory size */
    uint8_t    array_size;            /**< 1 = scalar, >1 = array */
    uint8_t    num_labels;            /**< Number of labels */
    dd_label_t labels[4];             /**< Up to 4 language labels */
    bool       is_handling_read;      /**< Read handling defined */
    bool       is_handling_write;     /**< Write handling defined */
    double     default_value;         /**< Factory default (if numeric) */
    double     min_value;             /**< Minimum valid value */
    double     max_value;             /**< Maximum valid value */
    char       unit_string[16];       /**< Engineering unit string */
    uint16_t   handling_method_ref;   /**< Index of handling method */
    bool       is_writable;           /**< Host-writable? */
    bool       is_alarming;           /**< Alarming variable? */
} dd_variable_t;

/** EDDL method -- a sequence of operations (like a script) */
typedef struct {
    uint16_t   method_index;
    char       method_name[32];
    char       method_label[64];
    char       method_help[256];
    uint16_t   num_steps;
    bool       is_interactive;     /**< Requires operator interaction */
    bool       is_deferred;        /**< Runs in background */
    uint16_t   precondition_ref;   /**< Method that must run first */
} dd_method_t;

/** EDDL menu -- for navigating parameters on a handheld */
typedef struct {
    uint16_t   menu_index;
    char       menu_name[32];
    char       menu_label[64];
    uint16_t   num_items;           /**< Number of child items */
    uint16_t   parent_menu_index;   /**< 0 = root */
} dd_menu_t;

/** EDDL relation -- linked parameters */
typedef struct {
    uint16_t   relation_index;
    char       source_var[32];
    char       target_var[32];
    double     refresh_threshold;   /**< % change that triggers refresh */
} dd_relation_t;

/* =========================================================================
 * L1 -- Complete Device Description (DD)
 * ========================================================================= */

typedef struct {
    char       manufacturer_name[32];
    char       device_type_name[32];
    char       dd_revision[8];
    uint8_t    hart_major_rev;
    uint16_t   num_variables;
    uint16_t   num_methods;
    uint16_t   num_menus;
    uint16_t   num_relations;
    dd_variable_t *variables;   /**< Dynamic array */
    dd_method_t   *methods;     /**< Dynamic array */
    dd_menu_t     *menus;       /**< Dynamic array */
    dd_relation_t *relations;   /**< Dynamic array */
} device_description_t;

/* =========================================================================
 * L2 -- FDT/DTM Configuration
 *
 * FDT (Field Device Tool) / DTM (Device Type Manager) is the modern
 * framework for device integration in process automation -- IEC 62453.
 * ========================================================================= */

typedef enum {
    FDT_CHANNEL_SERIAL     = 0, /**< RS-232/485 direct */
    FDT_CHANNEL_HART_MODEM = 1, /**< HART modem */
    FDT_CHANNEL_FF_HSE     = 2, /**< FF HSE */
    FDT_CHANNEL_PROFIBUS   = 3, /**< PROFIBUS DP/PA */
    FDT_CHANNEL_ETHERNET   = 4  /**< Generic TCP/IP */
} fdt_channel_type_t;

/** DTM instance -- an instantiated device configuration session */
typedef struct {
    char       tag_name[32];
    fdt_channel_type_t channel;
    uint8_t    device_address;
    bool       is_online;           /**< Connected to physical device */
    bool       is_uploaded;         /**< Parameters loaded from device */
    device_description_t *dd;      /**< Associated DD */
    uint32_t   last_upload_ms;      /**< Last parameter upload timestamp */
    uint32_t   session_timeout_ms;  /**< Session timeout */
    uint16_t   error_count;         /**< Communication errors */
} dtm_instance_t;

/* =========================================================================
 * L1/L2 -- DD/EDD API Functions
 * ========================================================================= */

/**
 * Initialize a device description structure to empty/default values.
 *
 * @param  dd  Device description to initialize
 */
void device_description_init(device_description_t *dd);

/**
 * Free all dynamically allocated arrays within a device description.
 *
 * @param  dd  Device description to free
 */
void device_description_free(device_description_t *dd);

/**
 * Count the number of writable parameters in a device description.
 *
 * @param  dd  Device description
 * @return Count of writable parameters
 */
uint16_t dd_count_writable(const device_description_t *dd);

/**
 * Count the number of alarming variables.
 *
 * @param  dd  Device description
 * @return Count of alarming variables
 */
uint16_t dd_count_alarming(const device_description_t *dd);

/**
 * Find a variable by name in the device description.
 *
 * @param  dd    Device description
 * @param  name  Variable name to search
 * @return Pointer to variable, or NULL if not found
 */
const dd_variable_t* dd_find_variable(const device_description_t *dd,
                                      const char *name);

/**
 * Find a variable by OD index.
 *
 * @param  dd     Device description
 * @param  index  OD index
 * @return Pointer to variable, or NULL if not found
 */
const dd_variable_t* dd_find_variable_by_index(const device_description_t *dd,
                                                uint16_t index);

/**
 * Check if a value is within the valid range for a variable.
 *
 * @param  var    Variable definition
 * @param  value  Value to check
 * @return true if value is within [min_value, max_value]
 */
bool dd_check_range(const dd_variable_t *var, double value);

/**
 * Initialize a DTM instance.
 *
 * @param  dtm     DTM instance to initialize
 * @param  tag     Device tag name
 * @param  channel Communication channel type
 * @param  addr    Device address on channel
 */
void dtm_init(dtm_instance_t *dtm, const char *tag,
              fdt_channel_type_t channel, uint8_t addr);

/**
 * Simulate uploading parameters from the field device.
 * Reads the DD variables and populates default values.
 *
 * @param  dtm  DTM instance (must have dd assigned)
 * @return true if upload completed without error
 */
bool dtm_simulate_upload(dtm_instance_t *dtm);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_DESCRIPTION_H */
