/* Copyright (c) 2026 legacy Radeon prototype contributors */
/* SPDX-License-Identifier: MIT */
#ifndef RV_H
#define RV_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "die.h"
#include "board.h"

enum {
    RV_MM_INDEX = 0x0000,
    RV_MM_DATA = 0x0004,
    RV_CLOCK_CNTL_INDEX = 0x0008,
    RV_CLOCK_CNTL_DATA = 0x000c,
    RV_BUS_CNTL = 0x0030,
    RV_PCIE_INDEX = 0x0030,
    RV_PCIE_DATA = 0x0034,
    RV_GEN_INT_CNTL = 0x0040,
    RV_GEN_INT_STATUS = 0x0044,
    RV_DAC_CNTL = 0x0058,
    RV_GPIO_VGA_DDC = 0x0060,
    RV_GPIO_DVI_DDC = 0x0064,
    RV_GPIO_MONID = 0x0068,
    RV_GPIO_CRT2_DDC = 0x006c,
    RV_MC_IND_INDEX = 0x0070,
    RV_MC_IND_DATA = 0x0074,
    RV_SOFT_RESET = 0x00f0,
    RV_MEMSIZE = 0x00f8,
    RV_APER_SIZE = 0x0108,
    RV_MEM_CNTL = 0x0140,
    RV_MC_FB_LOCATION = 0x0148,
    RV_MC_STATUS = 0x0150,
    RV_MSI_REARM_EN = 0x0160,
    RV_AIC_CNTL = 0x01d0,
    RV_AIC_PT_BASE = 0x01d8,
    RV_AIC_LO_ADDR = 0x01dc,
    RV_AIC_HI_ADDR = 0x01e0,
    RV_CP_RB_BASE = 0x0700,
    RV_CP_RB_CNTL = 0x0704,
    RV_CP_RB_RPTR_ADDR = 0x070c,
    RV_CP_RB_RPTR = 0x0710,
    RV_CP_RB_WPTR = 0x0714,
    RV_CP_RB_RPTR_WR = 0x071c,
    RV_CP_IB_BASE = 0x0738,
    RV_CP_IB_BUFSZ = 0x073c,
    RV_CP_CSQ_CNTL = 0x0740,
    RV_SCRATCH_UMSK = 0x0770,
    RV_SCRATCH_ADDR = 0x0774,
    RV_CP_STAT = 0x07c0,
    RV_CP_ME_RAM_ADDR = 0x07d4,
    RV_CP_ME_RAM_RADDR = 0x07d8,
    RV_CP_ME_RAM_DATAH = 0x07dc,
    RV_CP_ME_RAM_DATAL = 0x07e0,
    RV_RBBM_STATUS = 0x0e40,
    RV_CP_CSQ_APER_PRIMARY = 0x1000,
    RV_CP_CSQ_APER_INDIRECT = 0x1300,
    RV_SRC_PITCH_OFFSET = 0x1428,
    RV_DST_PITCH_OFFSET = 0x142c,
    RV_SRC_Y_X = 0x1434,
    RV_DST_Y_X = 0x1438,
    RV_DST_HEIGHT_WIDTH = 0x143c,
    RV_DP_GUI_MASTER_CNTL = 0x146c,
    RV_DP_BRUSH_FRGD_CLR = 0x147c,
    RV_CLR_CMP_CNTL = 0x15c0,
    RV_CLR_CMP_CLR_SRC = 0x15c4,
    RV_CLR_CMP_MASK = 0x15cc,
    RV_GUI_SCRATCH_REG0 = 0x15e0,
    RV_DP_CNTL = 0x16c0,
    RV_DP_WRITE_MASK = 0x16cc,
    RV_WAIT_UNTIL = 0x1720,
    RV_PVS_INDEX = 0x2200,
    RV_PVS_DATA = 0x2208,
    RV_PVS_CODE_CNTL_0 = 0x22d0,
    RV_PVS_CONST_CNTL = 0x22d4,
    RV_PVS_CODE_CNTL_1 = 0x22d8,
    RV_RB2D_DSTCACHE_CTLSTAT = 0x342c,
    RV_GB_PIPE_SELECT = 0x402c,
    RV_GB_PIPE_SELECT2 = 0x4124,
};

enum {
    RV_PCIE_TX_GART_CNTL = 0x10,
    RV_PCIE_TX_GART_BASE = 0x13,
    RV_PCIE_TX_GART_START_LO = 0x14,
    RV_PCIE_TX_GART_START_HI = 0x15,
    RV_PCIE_TX_GART_END_LO = 0x16,
    RV_PCIE_TX_GART_END_HI = 0x17,
    RV_R400_PCIE_REGS = 256,
    RV_R500_PCIE_REGS = 2048,
};

enum {
    RV_R520_MC_STATUS = 0x00,
    RV_R520_MC_FB_LOCATION = 0x04,
    RV_R520_MC_CNTL0 = 0x08,
    RV_MC_IND_REGS = 65536,
};

#define RV_PLL_REGS 64u
#define RV_PLL_INDEX_MASK (RV_PLL_REGS - 1)
#define RV_PLL_WR_EN (1u << 7)
#define RV_BUS_MASTER_DIS (1u << 6)
#define RV_SW_INT_ENABLE (1u << 25)
#define RV_SW_INT_TEST (1u << 25)
#define RV_SW_INT_FIRE (1u << 26)
#define RV_DAC_CMP_OUTPUT (1u << 7)
#define RV_GPIO_A_0 (1u << 0)
#define RV_GPIO_Y_0 (1u << 8)
#define RV_GPIO_EN_0 (1u << 16)
#define RV_GPIO_LINES 2u
#define RV_MEM_NUM_CHANNELS_MASK 3u
#define RV_MC_IDLE (1u << 4)
#define RV_R520_MC_STATUS_IDLE (1u << 1)
#define RV_R520_MEM_NUM_CHANNELS_SHIFT 24
#define RV_MC_IND_ADDR_MASK 0xffffu
#define RV_MC_IND_WR_EN (1u << 23)
#define RV_MC_LOCATION_SHIFT 16
#define RV_MC_LOCATION_MASK 0xffffu
#define RV_MEMSIZE_MAX UINT32_MAX
#define RV_PCIGART_TRANSLATE_EN (1u << 0)
#define RV_PCIGART_ENTRY_BYTES 4u
#define RV_PCIE_TX_GART_EN (1u << 0)
#define RV_PCIE_TX_GART_CHK_RW_VALID_EN (1u << 5)
#define RV_PTE_WRITEABLE (1u << 2)
#define RV_PTE_READABLE (1u << 3)
#define RV_PTE_ADDR_SHIFT 8
#define RV_PTE_ADDR_LO_MASK 0x00fffff0u
#define RV_PTE_ADDR_HI_SHIFT 24
#define RV_MSI_REARM (1u << 0)
#define RV_GB_PIPE_COUNT_SHIFT 12
#define RV_GB_PIPE_MASK_SHIFT 8
#define RV_RB_BUFSZ_MASK 0x3fu
#define RV_RB_NO_UPDATE (1u << 27)
#define RV_RB_RPTR_WR_ENA (1u << 31)
#define RV_IB_BUFSZ_MASK 0x7fffffu
#define RV_CSQ_MODE_SHIFT 28
enum {
    RV_CSQ_PRIDIS_INDDIS = 0,
    RV_CSQ_PRIPIO_INDDIS = 1,
    RV_CSQ_PRIBM_INDDIS = 2,
    RV_CSQ_PRIPIO_INDBM = 3,
    RV_CSQ_PRIBM_INDBM = 4,
    RV_CSQ_PRIPIO_INDPIO = 15,
};
#define RV_CP_PACKET_TYPE_SHIFT 30
#define RV_CP_PACKET_COUNT_SHIFT 16
#define RV_CP_PACKET_COUNT_MASK 0x3fffu
#define RV_CP_PACKET0_REG_MASK 0x7fffu
#define RV_CP_PACKET0_ONE_REG_WR (1u << 15)
#define RV_CP_PACKET3_OPCODE_SHIFT 8
#define RV_CP_PACKET3_OPCODE_MASK 0xffu
#define RV_CP_PACKET3_RESERVED_MASK 0xffu
#define RV_PACKET3_MAX_DWORDS 64u
enum {
    RV_CP_PACKET0 = 0,
    RV_CP_PACKET1 = 1,
    RV_CP_PACKET2 = 2,
    RV_CP_PACKET3 = 3,
};
#define RV_SCRATCH_REGS 8u
#define RV_MM_APER (1u << 31)
#define RV_RBBM_FIFOCNT 64u
#define RV_RBBM_ACTIVE (1u << 31)
#define RV_SOFT_RESET_CP (1u << 0)
#define RV_GPU_PAGE_SHIFT 12
#define RV_GPU_PAGE_SIZE (1u << RV_GPU_PAGE_SHIFT)
#define RV_ME_RAM_ENTRIES 256u
#define RV_VEC4_DWORDS 4u
#define RV_PVS_VECTORS 2048u
#define RV_US_INSTRUCTIONS 512u
#define RV_US_INSTRUCTION_DWORDS 6u
#define RV_US_CONSTANTS 256u
#define RV_US_VECTOR_INDEX_MASK (RV_US_INSTRUCTIONS - 1)
#define RV_US_VECTOR_INDEX_TYPE_CONST (1u << 16)
#define RV_ZPASS_PIPE0 1u
#define RV_MMIO_BYTES 65536u
#define RV_DWORD_BYTES 4u
#define RV_PCI_VENDOR 0x1002u
#define RV350_ID 0x4150u
#define RV_PACKET0(reg,n) ((((uint32_t)(n)-1)<<16)|((reg)>>2))
#define RV_PACKET0_ONE(reg,n) (RV_PACKET0(reg,n)|(1u<<15))
#define RV_PACKET2 0x80000000u
#define RV_ROP_S 0xccu
#define RV_ROP_P 0xf0u
#define RV_ROP_S_AND_D 0x88u
#define RV_ROP_S_OR_D 0xeeu
#define RV_ROP_S_XOR_D 0x66u
#define RV_ROP_NOT_D 0x55u
#define RV_ROP_ZERO 0x00u
#define RV_ROP_ONE 0xffu
#define RV_ROP_NOT_S 0x33u
#define RV_CMP_SKIP_EQ (4u|(1u<<24))
#define RV_CMP_SKIP_NEQ (5u|(1u<<24))

typedef struct {
    void *opaque;
    bool (*dma_read)(void *opaque, uint64_t addr, void *buf, size_t len);
    bool (*dma_write)(void *opaque, uint64_t addr, const void *buf,
                      size_t len);
    void (*irq)(void *opaque, bool level);
    void (*msi_rearm)(void *opaque);
} RVHost;

typedef struct {
    uint32_t reg;
    uint32_t left;
    uint32_t pkt3[RV_PACKET3_MAX_DWORDS];
    uint32_t pkt3_count;
    uint32_t pkt3_op;
    uint32_t pkt3_index;
    bool one;
} RVStream;

typedef struct {
    uint32_t regs[RV_MMIO_BYTES / RV_DWORD_BYTES];
    uint32_t pvs[RV_PVS_VECTORS][RV_VEC4_DWORDS];
    uint32_t pll[RV_PLL_REGS];
    uint32_t me_ram[RV_ME_RAM_ENTRIES][2];
    uint32_t pcie[RV_R500_PCIE_REGS];
    uint32_t mc_ind[RV_MC_IND_REGS];
    uint32_t pvs_word;
    RVStream ring;
    RVStream ib;
    uint32_t us[RV_US_INSTRUCTIONS][RV_US_INSTRUCTION_DWORDS];
    uint32_t us_word;
    uint32_t us_const[RV_US_CONSTANTS][RV_VEC4_DWORDS];
    bool us_upload_const;
    struct {
        uint32_t addr;
        uint8_t size, stride;
    } vb[16];
    unsigned vb_count;
    uint32_t pending_index_draw;
    bool fault;
    bool vram_dirty;
    bool in_ib;
    const RVDie *die;
    const RVBoard *board;
    RVHost host;
    uint8_t *vram;
    size_t vram_size;
} RVModel;

static inline bool rv_r500(const RVModel *m)
{
    return m->die->gen == RV_GEN_R500;
}

void rv_init(RVModel *m, const RVDie *die, const RVBoard *board,
             const RVHost *host, uint8_t *vram, size_t bytes);
uint32_t rv_read(RVModel *m, uint32_t addr, unsigned size);
void rv_write(RVModel *m, uint32_t addr, uint32_t value, unsigned size);
bool rv_irq_level(const RVModel *m);

#endif
