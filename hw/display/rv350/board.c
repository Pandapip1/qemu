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
            .in_max = 500,
            .out_min = 12500,
            .out_max = 35000,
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
        .sclk = 58300,
        .mclk = 68800,
        .reference_freq = 2700,
        .ppll = {
            .in_min = 100,
            .in_max = 1350,
            .out_min = 20000,
            .out_max = 50000,
        },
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
