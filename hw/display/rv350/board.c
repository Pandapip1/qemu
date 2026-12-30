/* SPDX-License-Identifier: MIT */
#include "board.h"

const RVBoard rv_boards[] = {
    {
        .name = "Hercules 9600",
        .device_id = 0x4150,
        .subsystem_vendor_id = 0x1681,
        .subsystem_id = 0x0012,
        .bus = RV_BUS_AGP,
        .vram_mb = 256,
        .mem_bus_bits = 128,
        .sclk = 32500,
        .mclk = 20300,
        .reference_freq = 2700,
        .ppll = {
            .reference_div = 12,
            .in_min = 40,
            .in_max = 3000,
            .out_min = 20000,
            .out_max = 40000,
        },
        .spll = {
            .reference_div = 4,
            .out_min = 25000,
            .out_max = 80000,
        },
        .mpll = {
            .reference_div = 4,
            .out_min = 25000,
            .out_max = 80000,
        },
        .connector_count = 2,
        .connectors = {
            {
                .kind = RV_CONNECTOR_CRT,
                .ddc = RV_DDC_VGA,
                .tmds = RV_TMDS_INTERNAL,
                .dac = RV_DAC_PRIMARY,
            },
            {
                .kind = RV_CONNECTOR_DVI_I,
                .ddc = RV_DDC_DVI,
                .tmds = RV_TMDS_INTERNAL,
                .dac = RV_DAC_TV,
            },
        },
    },
    {
        .name = "Sapphire X1600 XT",
        .device_id = 0x71c0,
        .subsystem_vendor_id = 0x174b,
        .subsystem_id = 0x0880,
        .bus = RV_BUS_PCIE,
        .vram_mb = 256,
        .mem_bus_bits = 128,
        .sclk = 58390,
        .mclk = 68900,
        .reference_freq = 2700,
        .ppll = {
            .in_min = 100,
            .in_max = 1350,
            .out_min = 90000,
            .out_max = 110000,
        },
        .spll = {
            .in_min = 675,
            .in_max = 900,
            .out_min = 50000,
            .out_max = 250000,
        },
        .mpll = {
            .in_min = 675,
            .in_max = 900,
            .out_min = 50000,
            .out_max = 250000,
        },
        .max_pixel_clock = 40000,
        .firmware_capability = RV_ATOM_DUAL_CRTC_SUPPORT |
                               RV_ATOM_EXTENDED_DESKTOP_SUPPORT,
    },
};

const size_t rv_board_count = sizeof(rv_boards) / sizeof(rv_boards[0]);

const RVBoard *rv_board_lookup(uint16_t device_id)
{
    for (size_t i = 0; i < rv_board_count; i++) {
        if (rv_boards[i].device_id == device_id) {
            return &rv_boards[i];
        }
    }
    return NULL;
}
