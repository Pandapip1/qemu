/* SPDX-License-Identifier: MIT */
#ifndef RV_DIE_H
#define RV_DIE_H

#include <stdint.h>
#include <stddef.h>

typedef enum {
    RV_FAMILY_R300, RV_FAMILY_R350, RV_FAMILY_RV350, RV_FAMILY_RV370,
    RV_FAMILY_RV380, RV_FAMILY_R420, RV_FAMILY_R423, RV_FAMILY_R430,
    RV_FAMILY_R480, RV_FAMILY_R481, RV_FAMILY_RV410, RV_FAMILY_RS400,
    RV_FAMILY_RC410, RV_FAMILY_RS480, RV_FAMILY_RS600, RV_FAMILY_RS690,
    RV_FAMILY_RS740, RV_FAMILY_RV515, RV_FAMILY_R520, RV_FAMILY_RV530,
    RV_FAMILY_R580, RV_FAMILY_RV560, RV_FAMILY_RV570, RV_FAMILY_COUNT
} RVFamily;

typedef enum { RV_GEN_R300, RV_GEN_R400, RV_GEN_R500 } RVGeneration;
typedef enum { RV_MC_R300, RV_MC_R520 } RVMemoryController;
typedef enum { RV_BIOS_COMBIOS, RV_BIOS_ATOM } RVBiosKind;

typedef struct {
    const char *name;
    RVGeneration gen;
    RVMemoryController mc;
    RVBiosKind bios;
    uint8_t gb_pipes;
    uint8_t z_pipes;
    uint8_t vert_fpus;
    uint8_t crtcs;
    uint8_t fb_granularity_shift;
    uint16_t hiz_pipe_dwords;
    uint16_t zmask_pipe_dwords;
    uint16_t cmask_dwords;
} RVDie;

typedef struct {
    uint16_t device_id;
    RVFamily family;
    const char *family_name;
} RVPciId;

extern const RVDie rv_dies[RV_FAMILY_COUNT];
extern const RVPciId rv_pci_ids[];
extern const size_t rv_pci_id_count;

const RVPciId *rv_pci_id_lookup(uint16_t device_id);

#endif
