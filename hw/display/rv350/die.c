/* SPDX-License-Identifier: MIT */
#include "die.h"

#define RV_RV530_HIZ_DWORDS 15360
#define RV_PIPE_ZMASK_DWORDS 4096
#define RV_RV3XX_ZMASK_DWORDS 5120
#define RV_SINGLE_PIPE_CMASK_DWORDS 5120

const RVDie rv_dies[RV_FAMILY_COUNT] = {
    [RV_FAMILY_RV350] = {
        .name = "RV350",
        .gen = RV_GEN_R300,
        .mc = RV_MC_R300,
        .bios = RV_BIOS_COMBIOS,
        .gb_pipes = 1,
        .z_pipes = 1,
        .vert_fpus = 2,
        .crtcs = 2,
        .fb_granularity_shift = 16,
        .zmask_pipe_dwords = RV_RV3XX_ZMASK_DWORDS,
    },
    [RV_FAMILY_RV530] = {
        .name = "RV530",
        .gen = RV_GEN_R500,
        .mc = RV_MC_R520,
        .bios = RV_BIOS_ATOM,
        .gb_pipes = 1,
        .z_pipes = 2,
        .vert_fpus = 5,
        .crtcs = 2,
        .fb_granularity_shift = 24,
        .hiz_pipe_dwords = RV_RV530_HIZ_DWORDS,
        .zmask_pipe_dwords = RV_PIPE_ZMASK_DWORDS,
        .cmask_dwords = RV_SINGLE_PIPE_CMASK_DWORDS,
    },
};

const RVPciId rv_pci_ids[] = {
#define CHIPSET(id, name, family) { id, RV_FAMILY_##family, #family },
#include "r300-pci-ids.h"
#undef CHIPSET
};

const size_t rv_pci_id_count = sizeof(rv_pci_ids) / sizeof(rv_pci_ids[0]);

const RVPciId *rv_pci_id_lookup(uint16_t device_id)
{
    for (size_t i = 0; i < rv_pci_id_count; i++) {
        if (rv_pci_ids[i].device_id == device_id) {
            return &rv_pci_ids[i];
        }
    }
    return NULL;
}
