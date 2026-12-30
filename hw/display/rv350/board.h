/* SPDX-License-Identifier: MIT */
#ifndef RV_BOARD_H
#define RV_BOARD_H

#include <stdint.h>
#include <stddef.h>

typedef enum { RV_BUS_PCI, RV_BUS_AGP, RV_BUS_PCIE } RVBusKind;

typedef struct {
    uint16_t reference_div;
    uint16_t in_min;
    uint16_t in_max;
    uint32_t out_min;
    uint32_t out_max;
} RVPixelPll;

typedef struct {
    const char *name;
    uint16_t device_id;
    uint16_t subsystem_vendor_id;
    uint16_t subsystem_id;
    RVBusKind bus;
    uint32_t vram_mb;
    uint16_t mem_bus_bits;
    uint32_t sclk;
    uint32_t mclk;
    uint16_t reference_freq;
    RVPixelPll ppll;
} RVBoard;

extern const RVBoard rv_boards[];
extern const size_t rv_board_count;

const RVBoard *rv_board_lookup(uint16_t device_id);

#endif
