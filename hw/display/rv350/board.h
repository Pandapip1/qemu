/* SPDX-License-Identifier: MIT */
#ifndef RV_BOARD_H
#define RV_BOARD_H

#include <stdint.h>
#include <stddef.h>

typedef enum { RV_BUS_PCI, RV_BUS_AGP, RV_BUS_PCIE } RVBusKind;

typedef enum {
    RV_CONNECTOR_NONE,
    RV_CONNECTOR_PROPRIETARY,
    RV_CONNECTOR_CRT,
    RV_CONNECTOR_DVI_I,
    RV_CONNECTOR_DVI_D,
    RV_CONNECTOR_CTV,
    RV_CONNECTOR_STV,
} RVConnectorKind;

typedef enum {
    RV_DDC_NONE,
    RV_DDC_MONID,
    RV_DDC_DVI,
    RV_DDC_VGA,
    RV_DDC_CRT2,
    RV_DDC_LCD,
    RV_DDC_GPIO,
} RVDdcLine;

typedef enum { RV_DAC_PRIMARY, RV_DAC_TV } RVDac;
typedef enum { RV_TMDS_INTERNAL, RV_TMDS_EXTERNAL } RVTmds;

typedef struct {
    RVConnectorKind kind;
    RVDdcLine ddc;
    RVTmds tmds;
    RVDac dac;
} RVConnector;

#define RV_BOARD_MAX_CONNECTORS 4
#define RV_ATOM_FIRMWARE_POSTED 0x0001u
#define RV_ATOM_DUAL_CRTC_SUPPORT 0x0002u
#define RV_ATOM_EXTENDED_DESKTOP_SUPPORT 0x0004u

typedef struct {
    uint16_t reference_div;
    uint16_t in_min;
    uint16_t in_max;
    uint32_t out_min;
    uint32_t out_max;
} RVPll;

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
    RVPll ppll;
    RVPll spll;
    RVPll mpll;
    uint16_t max_pixel_clock;
    uint16_t firmware_capability;
    unsigned connector_count;
    RVConnector connectors[RV_BOARD_MAX_CONNECTORS];
} RVBoard;

extern const RVBoard rv_boards[];
extern const size_t rv_board_count;

const RVBoard *rv_board_lookup(uint16_t device_id);

#endif
