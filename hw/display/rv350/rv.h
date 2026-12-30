/* Copyright (c) 2026 legacy Radeon prototype contributors */
/* SPDX-License-Identifier: MIT */
#ifndef RV_H
#define RV_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
/* Radeon R3xx/R5xx shared legacy GUI/CP register subset. */
enum {
 RV_MM_INDEX=0x0000, RV_MM_DATA=0x0004, RV_MEMSIZE=0x00f8,
 RV_APER_SIZE=0x0108, RV_MC_FB_LOCATION=0x0148, RV_SOFT_RESET=0x00f0,
 RV_CP_RB_BASE=0x0700, RV_CP_RB_CNTL=0x0704, RV_CP_RB_RPTR_ADDR=0x070c,
 RV_CP_RB_RPTR=0x0710, RV_CP_RB_WPTR=0x0714, RV_CP_RB_RPTR_WR=0x071c,
 RV_CP_CSQ_CNTL=0x0740, RV_CP_CSQ_APER_PRIMARY=0x1000,
 RV_RBBM_STATUS=0x0e40, RV_SRC_PITCH_OFFSET=0x1428,
 RV_DST_PITCH_OFFSET=0x142c, RV_SRC_Y_X=0x1434, RV_DST_Y_X=0x1438,
 RV_DST_HEIGHT_WIDTH=0x143c, RV_DP_GUI_MASTER_CNTL=0x146c,
 RV_DP_BRUSH_FRGD_CLR=0x147c, RV_DP_CNTL=0x16c0, RV_DP_WRITE_MASK=0x16cc,
 RV_CLR_CMP_CNTL=0x15c0, RV_CLR_CMP_CLR_SRC=0x15c4, RV_CLR_CMP_MASK=0x15cc,
 RV_WAIT_UNTIL=0x1720, RV_GUI_SCRATCH_REG0=0x15e0,
 RV_RB2D_DSTCACHE_CTLSTAT=0x342c,
 RV_PVS_INDEX=0x2200, RV_PVS_DATA=0x2208, RV_PVS_CODE_CNTL_0=0x22d0,
 RV_PVS_CONST_CNTL=0x22d4, RV_PVS_CODE_CNTL_1=0x22d8
};
#define RV_MMIO_BYTES 65536u
#define RV_PCI_VENDOR 0x1002u
#define RV350_ID 0x4150u
#define RV530_ID 0x71c0u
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
 uint32_t regs[RV_MMIO_BYTES/4], pvs[2048][4];
 uint32_t pvs_word, pkt_reg, pkt_left;
 /* R500 fragment instruction upload (six dwords per instruction).
  * Packet3 state, vertex arrays and packet payload are independent of
  * the Vulkan/compute driver; they only describe native hardware state. */
 uint32_t us[512][6],us_word,us_const[256][4];
 bool us_upload_const;
 uint32_t pkt3[64],pkt3_count,pkt3_op,pkt3_index;
 struct {uint32_t addr;uint8_t size,stride;} vb[16];
 unsigned vb_count;uint32_t pending_index_draw;
 bool pkt_one, fault;
 uint16_t chip;
 uint8_t *vram;
 size_t vram_size;
} RVModel;
void rv_init(RVModel *m,uint16_t chip,uint8_t *vram,size_t bytes);
uint32_t rv_read(RVModel *m,uint32_t reg);
void rv_write(RVModel *m,uint32_t reg,uint32_t value);
void rv_cp_word(RVModel *m,uint32_t word);
#endif
