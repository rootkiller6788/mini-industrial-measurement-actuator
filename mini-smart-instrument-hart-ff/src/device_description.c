/**
 * @file    device_description.c
 * @brief   Electronic Device Description (EDD/EDDL) -- L1/L2
 *
 * Implements basic parsing and data structures for EDDL as used
 * in HART and Foundation Fieldbus device descriptions.
 *
 * Knowledge Coverage:
 *   L1:  DD variable management, indexing, searching by name/OD index,
 *        range checking, writable/alarming variable counting
 *   L2:  FDT/DTM instance lifecycle, session management,
 *        online/offline state tracking
 *
 * References:
 *   IEC 61804-3, "Function blocks (FB) for process control -- Part 3:
 *     Electronic Device Description Language (EDDL)"
 */

#include "device_description.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* =========================================================================
 * L1 -- Device Description Management
 * ========================================================================= */

void device_description_init(device_description_t *dd) {
    if (dd == NULL) { return; }
    memset(dd, 0, sizeof(device_description_t));

    strncpy(dd->manufacturer_name, "Unknown", 31);
    strncpy(dd->device_type_name, "Unspecified", 31);
    strncpy(dd->dd_revision, "1", 7);
    dd->hart_major_rev = 7;

    /* Variables, methods, menus, relations arrays are allocated separately */
}

void device_description_free(device_description_t *dd) {
    if (dd == NULL) { return; }

    if (dd->variables != NULL) {
        free(dd->variables);
        dd->variables = NULL;
    }
    if (dd->methods != NULL) {
        free(dd->methods);
        dd->methods = NULL;
    }
    if (dd->menus != NULL) {
        free(dd->menus);
        dd->menus = NULL;
    }
    if (dd->relations != NULL) {
        free(dd->relations);
        dd->relations = NULL;
    }

    dd->num_variables = 0;
    dd->num_methods = 0;
    dd->num_menus = 0;
    dd->num_relations = 0;
}

uint16_t dd_count_writable(const device_description_t *dd) {
    if (dd == NULL || dd->variables == NULL) { return 0; }

    uint16_t count = 0;
    for (uint16_t i = 0; i < dd->num_variables; i++) {
        if (dd->variables[i].is_writable) {
            count++;
        }
    }
    return count;
}

uint16_t dd_count_alarming(const device_description_t *dd) {
    if (dd == NULL || dd->variables == NULL) { return 0; }

    uint16_t count = 0;
    for (uint16_t i = 0; i < dd->num_variables; i++) {
        if (dd->variables[i].is_alarming) {
            count++;
        }
    }
    return count;
}

const dd_variable_t* dd_find_variable(const device_description_t *dd,
                                      const char *name) {
    if (dd == NULL || dd->variables == NULL || name == NULL) {
        return NULL;
    }

    for (uint16_t i = 0; i < dd->num_variables; i++) {
        if (strcmp(dd->variables[i].variable_name, name) == 0) {
            return &dd->variables[i];
        }
    }
    return NULL;
}

const dd_variable_t* dd_find_variable_by_index(const device_description_t *dd,
                                                uint16_t index) {
    if (dd == NULL || dd->variables == NULL) {
        return NULL;
    }

    for (uint16_t i = 0; i < dd->num_variables; i++) {
        if (dd->variables[i].variable_index == index) {
            return &dd->variables[i];
        }
    }
    return NULL;
}

bool dd_check_range(const dd_variable_t *var, double value) {
    if (var == NULL) { return false; }
    return (value >= var->min_value && value <= var->max_value);
}

/* =========================================================================
 * L2 -- DTM Instance Management
 * ========================================================================= */

void dtm_init(dtm_instance_t *dtm, const char *tag,
              fdt_channel_type_t channel, uint8_t addr) {
    if (dtm == NULL) { return; }
    memset(dtm, 0, sizeof(dtm_instance_t));

    if (tag) {
        strncpy(dtm->tag_name, tag, 31);
        dtm->tag_name[31] = '\0';
    }
    dtm->channel = channel;
    dtm->device_address = addr;
    dtm->is_online = false;
    dtm->is_uploaded = false;
    dtm->session_timeout_ms = 30000;  /* 30 second default timeout */
}

bool dtm_simulate_upload(dtm_instance_t *dtm) {
    if (dtm == NULL || dtm->dd == NULL) { return false; }

    /* In a real implementation, this would read parameters
       from the physical field device via HART/FF commands.
       Here we simply mark the session as uploaded. */

    dtm->is_uploaded = true;
    dtm->is_online = true;
    dtm->last_upload_ms = 0;  /* Would be system uptime */
    dtm->error_count = 0;

    return true;
}
