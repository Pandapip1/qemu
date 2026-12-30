/* Copyright (c) 2026 legacy Radeon prototype contributors */
/* SPDX-License-Identifier: MIT */
#ifndef RV_PVS_H
#define RV_PVS_H
#include "rv.h"
typedef struct {float v[4];} RVVec;
enum {PVS_DP=1,PVS_MUL=2,PVS_ADD=3,PVS_MAD=4,PVS_FRC=6,PVS_MAX=7,PVS_MIN=8,PVS_SGE=9,PVS_SLT=10,PVS_MUX_GTE=25};
/* PVS_DST_MATH_INST and common R3xx/R5xx ME_* scalar opcodes,
 * as documented by r300_reg.h and r3xx_vertprog.c's ei_math1. */
enum {PVS_MATH=1u<<6,PVS_ME_RECIP_DX=6,PVS_ME_RECIP_SQRT_DX=8,
      PVS_ME_EXP_BASE2_FULL_DX=11,PVS_ME_LOG_BASE2_FULL_DX=12};
enum {
    RV_R300_PVS_INSTRUCTIONS = 256,
    RV_R500_PVS_INSTRUCTIONS = 1024,
    RV_R300_PVS_CONST_BASE = 512,
    RV_R500_PVS_CONST_BASE = 1024,
};
enum {PVS_TEMP=0,PVS_INPUT=1,PVS_CONST=2,PVS_OUTPUT=2};
#define PVS_SWZ(x,y,z,w) ((x)|((y)<<3)|((z)<<6)|((w)<<9))
#define PVS_ID PVS_SWZ(0,1,2,3)
#define PVS_SPLAT(x) PVS_SWZ(x,x,x,x)
#define PVS_ZERO PVS_SPLAT(4)
uint32_t pvs_src(unsigned type,unsigned index,unsigned swz,unsigned neg);
uint32_t pvs_dst(unsigned op,unsigned type,unsigned index,unsigned mask);
int rv_pvs_execute(const RVModel*m,const RVVec input[16],RVVec output[16]);
/* Produce the original standalone limb program (unscaled output). */
unsigned pvs_mul32_program(uint32_t words[128][4]);
typedef enum {PVS_IADD,PVS_ISUB,PVS_IMUL,PVS_ICMP_EQ,PVS_ICMP_LT,PVS_ICMP_SLT,
              PVS_ISHL,PVS_ISHR,PVS_IASR,PVS_ISHL_VAR,PVS_ISHR_VAR,PVS_IASR_VAR} PVSIntegerOp;
/* PVS program accepting native BYTE vertex attributes A/B and position
 * (input 2), emitting normalized four-byte result as color0. Constant
 * vector returned separately. No interpreter is linked into the ICD. */
unsigned pvs_raster_integer(PVSIntegerOp op,unsigned imm,bool invert,
                            uint32_t words[128][4],float constants[4]);
unsigned pvs_raster_shift_var(PVSIntegerOp op,uint32_t words[128][4],float constants[4][4]);
#endif
