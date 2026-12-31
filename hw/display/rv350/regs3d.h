/* Copyright (c) 2026 legacy Radeon prototype contributors */
/* SPDX-License-Identifier: MIT
 * Register/field numbers from AMD R3xx 3D Register Reference and R5xx
 * Acceleration, cross-checked against Mesa's r300_reg.h and r300_emit.c.
 * Shared between independent command encoder and register-level model.
 */
#ifndef RV_REGS3D_H
#define RV_REGS3D_H
#include <stdint.h>
#include <stdbool.h>
enum {
 RV_VAP_CNTL=0x2080,RV_VF_CNTL=0x2084,RV_OUT_FMT0=0x2090,RV_OUT_FMT1=0x2094,
 RV_XSCALE=0x2098,RV_XOFFSET=0x209c,RV_YSCALE=0x20a0,RV_YOFFSET=0x20a4,
 RV_ZSCALE=0x20a8,RV_ZOFFSET=0x20ac,RV_VTE_CNTL=0x20b0,RV_VTX_SIZE=0x20b4,
 RV_VF_MAX=0x2134,RV_VF_MIN=0x2138,RV_VAP_STATUS=0x2140,RV_PSC0=0x2150,
 RV_VTX_STATE=0x2180,RV_VSM_ASSM=0x2184,RV_PSC_EXT0=0x21e0,
 RV_CLIP_CNTL=0x221c,RV_PVS_FLUSH=0x2284,RV_PVS_FLOW=0x22dc,
 RV_GB_ENABLE=0x4008,RV_GB_MSPOS0=0x4010,RV_GB_MSPOS1=0x4014,RV_GB_TILE_CONFIG=0x4018,RV_GB_AA_CONFIG=0x4020,RV_GB_Z_PEQ_CONFIG=0x4028,RV_TX_INVALTAGS=0x4100,RV_TX_ENABLE=0x4104,RV_POINT_SIZE=0x421c,RV_POINT_MINMAX=0x4230,RV_GA_LINE_CNTL=0x4234,
 RV_US_VECTOR_INDEX=0x4250,RV_US_VECTOR_DATA=0x4254,RV_GA_ENHANCE=0x4274,
 RV_GA_COLOR=0x4278,RV_SU_CULL=0x42b8,RV_SU_POLYOFFSET=0x42b4,RV_SU_POLY_FRONT_SCALE=0x42a4,RV_SU_POLY_FRONT_OFFSET=0x42a8,
 RV_SU_POLY_BACK_SCALE=0x42ac,RV_SU_POLY_BACK_OFFSET=0x42b0,
 RV_RS_COUNT=0x4300,RV_RS_INST_COUNT=0x4304,RV_R300_RS_IP=0x4310,RV_R300_RS_INST=0x4330,
 RV_R500_RS_IP=0x4074,RV_R500_RS_INST=0x4320,
 RV_SC_CLIP_RULE=0x43d0,RV_SC_TL=0x43e0,RV_SC_BR=0x43e4,RV_SC_SCREENDOOR=0x43e8,
 RV_TX_FILTER0=0x4400,RV_TX_FILTER1=0x4440,RV_TX_FORMAT0=0x4480,RV_TX_FORMAT1=0x44c0,RV_TX_FORMAT2=0x4500,RV_TX_OFFSET=0x4540,RV_TX_BORDER_COLOR=0x45c0,
 RV_US_CONFIG=0x4600,RV_US_PIXSIZE=0x4604,RV_R300_US_CODE_OFFSET=0x4608,
 RV_R300_US_CODE_ADDR0=0x4610,RV_R300_US_TEX_INST0=0x4620,RV_R500_US_CODE_ADDR=0x4630,RV_R500_US_CODE_RANGE=0x4634,
 RV_R500_US_CODE_OFFSET=0x4638,RV_R500_US_FC_CTRL=0x4624,
 RV_US_OUT_FMT0=0x46a4,RV_R300_RGB_ADDR0=0x46c0,RV_R300_ALPHA_ADDR0=0x47c0,
 RV_R300_RGB_INST0=0x48c0,RV_R300_ALPHA_INST0=0x49c0,
 RV_FG_ALPHA=0x4bd4,RV_R300_FS_CONST0=0x4c00,RV_RB3D_CCTL=0x4e00,RV_RB3D_CBLEND=0x4e04,RV_RB3D_ABLEND=0x4e08,
 RV_RB3D_MASK=0x4e0c,RV_R300_BLEND_COLOR=0x4e10,RV_R500_BLEND_AR=0x4ef8,RV_R500_BLEND_GB=0x4efc,RV_RB3D_ROP=0x4e18,RV_RB3D_OFFSET=0x4e28,RV_RB3D_PITCH=0x4e38,
 RV_RB3D_CACHE=0x4e4c,RV_RB3D_DITHER=0x4e50,RV_RB3D_AARESOLVE_OFFSET=0x4e80,RV_RB3D_AARESOLVE_PITCH=0x4e84,RV_RB3D_AARESOLVE_CTL=0x4e88,RV_ZB_CNTL=0x4f00,RV_ZB_ZSTENCILCNTL=0x4f04,
 RV_ZB_STENCILREFMASK=0x4f08,RV_ZB_FORMAT=0x4f10,RV_ZB_ZTOP=0x4f14,
 RV_ZB_ZCACHE=0x4f18,RV_ZB_BW_CNTL=0x4f1c,RV_ZB_DEPTHOFFSET=0x4f20,RV_ZB_DEPTHPITCH=0x4f24,
 RV_R500_ZB_STENCILREFMASK_BF=0x4fd4,RV_SU_REG_DEST=0x42c8,RV530_FG_ZBREG_DEST=0x4be8,RV_ZB_ZPASS_DATA=0x4f58,RV_ZB_ZPASS_ADDR=0x4f5c
};
/* Native multiwrite targets (four outputs). OFFSET/PITCH/US_OUT_FMT
 * are consecutive register words; target ID is in each native US OUT
 * instruction (R300 RGB/alpha address and R500 RGB/alpha op words). */
#define RV_MAX_RTS 4u
#define RV_RB_NUM_WRITES(n) (((n)-1u)<<5)
#define RV_RB_INDEPENDENT_MASK (1u<<12)
#define RV_RB_NO_WRITE_COMPRESSION (1u<<13)
#define RV_RB_INDEPENDENT_FORMAT (1u<<14)
#define RV_R300_RGB_TARGET(n) ((n)<<29)
#define RV_R300_ALPHA_TARGET(n) ((n)<<25)
#define RV_R500_RGB_TARGET(n) ((n)<<29)
#define RV_R500_ALPHA_TARGET(n) ((n)<<29)
/* R5xx Acceleration rev1.5 §§10.4.6,10.8.1–10.8.5.
 * 4x AA uses the native fixed sample-block storage, not a linear surface. */
#define RV_AA_4X (1u|(2u<<1))
#define RV_AA_RESOLVE (1u<<0)
#define RV_AA_ALPHA_AVERAGE (1u<<2)
#define RV_AA_Z_TILE (3u<<16)
#define RV_AA_MS0_CENTER 0x66666666u
#define RV_AA_MS1_CENTER 0x06666666u
/* Known 1/12-subpixel pattern from Mesa r300_emit_fb_state_pipelined.
 * (4,4),(8,8),(2,10),(10,2), with unused positions duplicated. */
#define RV_AA_MS0_4X 0x22a28844u
#define RV_AA_MS1_4X 0x022a2a2au
#define RV_AA_MASK(m) ((m)|((m)<<6)|((m)<<12)|((m)<<18))
/* RS generic interpolator routing, Mesa r300_reg.h/r300_state_derived.c.
 * Each generic output is a four-component TEX coordinate. */
#define RV_RS_MAX_TEX 8u
/* Eight perspective TEX routes plus two independent flat COLOR routes. */
#define RV_RS_MAX_VARYINGS 10u
#define RV_RS_TEX_COUNT(n) ((n)*4u)
#define RV_RS_HIRES (1u<<18)
#define RV_RS_R300_TEX_IP(i) ((4u*(i))|(1u<<16)|(2u<<19)|(3u<<22))
#define RV_RS_R500_TEX_IP(i) ((4u*(i))|((4u*(i)+1u)<<6)|((4u*(i)+2u)<<12)|((4u*(i)+3u)<<18))
#define RV_RS_R300_TEX_ROUTE(i,d) ((i)|(1u<<3)|((d)<<6))
#define RV_RS_R500_TEX_ROUTE(i,d) ((i)|(1u<<4)|((d)<<5))
/* r300g rX00_rs_col[_write]: native COLOR interpolators and flat
 * GA mode, independent of perspective-correct texture slots. */
#define RV_RS_COLOR_COUNT(n) ((n)<<7)
#define RV_RS_R300_COLOR_IP(i) ((i)<<6)
#define RV_RS_R500_COLOR_IP(i) ((i)<<24)
#define RV_RS_R300_COLOR_ROUTE(i,d) (((i)<<11)|(1u<<14)|((d)<<17))
#define RV_RS_R500_COLOR_ROUTE(i,d) (((i)<<12)|(1u<<16)|((d)<<18))
#define RV_GA_FLAT_COLOR(n) ((n)==1?5u:0x55u)
#define RV_GA_PROVOKE_SECOND (1u<<16)

#define RV_3D_DRAW_VBUF 0x28u
#define RV_3D_DRAW_IMMD 0x29u
#define RV_3D_DRAW_INDX 0x2au
#define RV_3D_LOAD_VBPNTR 0x2fu
#define RV_3D_CLEAR_ZMASK 0x32u
#define RV_3D_DRAW_VBUF_2 0x34u
#define RV_3D_DRAW_IMMD_2 0x35u
#define RV_3D_DRAW_INDX_2 0x36u
#define RV_3D_CLEAR_HIZ 0x37u
#define RV_3D_CLEAR_CMASK 0x38u
#define RV_INDX_BUFFER 0x33u
#define RV_VAP_PORT_IDX0 0x2040u
#define RV_INDX_BUFFER_ONE_REG_WR (1u << 31)
#define RV_INDEX_PORT (RV_INDX_BUFFER_ONE_REG_WR | (RV_VAP_PORT_IDX0 >> 2))
#define RV_INDX_BUFFER_SKIP_SHIFT 16
#define RV_INDX_BUFFER_SKIP_MASK 7u
#define RV_INDX_BUFFER_DEST_MASK 0x1fffu
#define RV_INDX_BUFFER_SIZE_MASK 0x7fffffu
#define RV_INDX_BUFFER_DWORDS 3u
#define RV_INDEX_32 (1u<<11)
#define RV_INDEX16_BITS 16u
#define RV_INDEX16_MASK 0xffffu
#define RV_INDICES16_PER_DWORD 2u
#define RV_VTX_FMT_DWORDS 1u
#define RV_CLEAR_PACKET_DWORDS 3u
#define RV_CLEAR_COUNT_MASK 0x3fffu
#define RV_PACKET3(op,n) (0xc0000000u|(((uint32_t)(n)-1)<<16)|((op)<<8))
#define RV_PRIM_POINTS 1u
#define RV_PRIM_LINES 2u
#define RV_PRIM_LINE_STRIP 3u
#define RV_LINE_WIDTH_1 (6u|(2u<<16))
/* GA_LINE_CNTL.WIDTH is in sixths of a pixel, SQR ends. */
#define RV_LINE_MAX_UNITS 48u
#define RV_LINE_WIDTH(units) ((units)|(2u<<16))
#define RV_PRIM_TRIANGLES 4u
#define RV_PRIM_TRIANGLE_FAN 5u
#define RV_PRIM_TRIANGLE_STRIP 6u
#define RV_DX_CLIP (1u<<22)
#define RV_PRIM_LIST (2u<<4)
#define RV_PRIM_INDICES (1u<<4)
#define RV_PRIM_EMBEDDED (3u << 4)
#define RV_MAX_INDEX 0xffffffu
/* Common R300/R500 TMU encoding (Mesa r300_reg.h). */
#define RV_TX_REPEAT 0u
#define RV_TX_MIRROR_REPEAT 1u
#define RV_TX_CLAMP_EDGE 2u
#define RV_TX_CLAMP_BORDER 6u
#define RV_TX_NEAREST 1u
#define RV_TX_LINEAR 2u
#define RV_TX_FILTER(f) (RV_TX_CLAMP_EDGE|(RV_TX_CLAMP_EDGE<<3)|(RV_TX_CLAMP_EDGE<<6)|((f)<<9)|((f)<<11))
#define RV_TX_PITCH_EN (1u<<31)
#define RV_R300_TX_PITCH_MASK 2047u
#define RV_R500_TX_PITCH_MASK 8191u
#define RV_R300_SCISSORS_OFFSET 1440u
/* R500 extends texture dimensions into FORMAT2, as in Mesa
 * r300_texture_setup_format_state. US_FORMAT is R520-only. */
#define RV_R500_TXFORMAT_MSB (1u<<14)
#define RV_R500_TXWIDTH_BIT11 (1u<<15)
#define RV_R500_TXHEIGHT_BIT11 (1u<<16)
static inline unsigned rv_tex_width(uint32_t f0,uint32_t f2){
 return ((f0&2047)|((f2&RV_R500_TXWIDTH_BIT11)?2048:0))+1;
}
static inline unsigned rv_tex_height(uint32_t f0,uint32_t f2){
 return (((f0>>11)&2047)|((f2&RV_R500_TXHEIGHT_BIT11)?2048:0))+1;
}


#define RV_TX_MIP_NEAREST (1u<<13)
#define RV_TX_MIP_LINEAR (2u<<13)
#define RV_TX_MIP_FIRST(x) ((x)<<17)
#define RV_TX_MIP_LAST(x) ((x)<<26)
#define RV_TX_LOD_BIAS_MASK (0x3ffu<<3)
#define RV_TX_LOD_BIAS_SHIFT 3
#define RV_TX_LOD_BIAS_BITS 10
#define RV_TX_LOD_BIAS_SIGN (1u << (RV_TX_LOD_BIAS_BITS - 1))
#define RV_TX_LOD_BIAS_FRAC_BITS 5
#define RV_TX_X8 0u
#define RV_TX_X16 1u
#define RV_TX_RG8 3u
#define RV_TX_RG16 4u
#define RV_TX_RGB565 0x6u
#define RV_TX_RGBA4444 0xau
#define RV_TX_ARGB1555 0xbu
#define RV_TX_RGBA8 0xcu
#define RV_TX_RGBA16 0xeu
#define RV_TX_ATI1N 0x5u /* R500, TX_FORMAT2.MSB=1 */
#define RV_TX_ATI2N 0x1fu /* R400/R500 */
#define RV_TX_DXT1 0xfu
#define RV_TX_DXT3 0x10u
#define RV_TX_DXT5 0x11u
#define RV_TX_GAMMA (1u<<21)
/* R300_TX_FORMAT_TEX_COORD_TYPE_MASK, R300_TX_DEPTH in Mesa r300_reg.h. */
#define RV_TX_COORD_TYPE_MASK (3u<<25)
#define RV_TX_COORD_3D (1u<<25)
#define RV_TX_COORD_CUBE (2u<<25)
#define RV_TX_DEPTH(x) ((x)<<22)
#define RV_TX_DXTC_SWIZZLE (1u<<21)
static inline unsigned rv_dxt_block_bytes(unsigned format) {
 switch (format & 31u) {case RV_TX_DXT1:case RV_TX_ATI1N:return 8;case RV_TX_DXT3:case RV_TX_DXT5:case RV_TX_ATI2N:return 16;default:return 0;}
}
static inline bool rv_tx_rgtc(unsigned format) {return (format&31u)==RV_TX_ATI1N||(format&31u)==RV_TX_ATI2N;}
static inline bool rv_tx_s3tc(unsigned format) {return (format&31u)>=RV_TX_DXT1&&(format&31u)<=RV_TX_DXT5;}
#define RV_TX_X16F 0x18u
#define RV_TX_RG16F 0x19u
#define RV_TX_RGBA16F 0x1au
#define RV_TX_X32F 0x1bu
#define RV_TX_RG32F 0x1cu
#define RV_TX_RGB10A2 0xdu
#define RV_TX_RGBA32F 0x1du
#define RV_TX_SIGNED_X (1u<<8)
#define RV_TX_SIGNED_Y (1u<<7)
#define RV_TX_SIGNED_Z (1u<<6)
#define RV_TX_SIGNED_W (1u<<5)
#define RV_TX_SWIZZLE(r,g,b,a) (((r)<<12)|((g)<<15)|((b)<<18)|((a)<<9))
#define RV_TX_R300_LD(src,dst,unit) ((src)|((dst)<<6)|((unit)<<11)|(1u<<15))
#define RV_TX_R500_LD(unit) (((unit)<<16)|(1u<<22)|(1u<<25))
#define RV_TX_R500_ADDR(src,dst) ((src)|(0xe4u<<8)|((dst)<<16)|(0xe4u<<24))
#define RV_PSC_FLOAT1 0u
#define RV_PSC_FLOAT2 1u
#define RV_PSC_FLOAT3 2u
#define RV_PSC_FLOAT4 3u
#define RV_PSC_BYTE 4u
#define RV_PSC_D3DCOLOR 5u
#define RV_PSC_SHORT2 6u
#define RV_PSC_SHORT4 7u
#define RV_PSC_HALF2 11u
#define RV_PSC_HALF4 12u
#define RV_PSC_DST(n) ((n)<<8)
#define RV_PSC_LAST (1u<<13)
#define RV_PSC_SIGNED (1u<<14)
#define RV_PSC_NORMALIZE (1u<<15)
#define RV_PSC_SWIZZLE(x,y,z,w) ((x)|((y)<<3)|((z)<<6)|((w)<<9)|(15u<<12))
#define RV_VTE_X_SCALE 1u
#define RV_VTE_X_OFFSET 2u
#define RV_VTE_Y_SCALE 4u
#define RV_VTE_Y_OFFSET 8u
#define RV_VTE_Z_SCALE 16u
#define RV_VTE_Z_OFFSET 32u
#define RV_VTE_XY_PRETRANSFORMED (1u<<8)
#define RV_VTE_Z_PRETRANSFORMED (1u<<9)
#define RV_VTE_W0 (1u<<10)
#define RV_OUT_POS 1u
#define RV_OUT_POINT_SIZE (1u<<16)
#define RV_OUT_COLOR0 2u
#define RV_COLOR_ARGB1555 (3u<<21)
#define RV_COLOR_RGB565 (4u<<21)
#define RV_COLOR_ARGB2101010 (5u<<21)
#define RV_COLOR_ARGB32323232 (7u<<21)
#define RV_COLOR_ARGB16161616 (10u<<21)
#define RV_OUT_C4_10 1u
#define RV_OUT_C16F 16u
#define RV_OUT_C216F 17u
#define RV_OUT_C416F 18u
#define RV_OUT_C32F 19u
#define RV_OUT_C232F 20u
#define RV_OUT_C432F 21u
#define RV_COLOR_ARGB8888 (6u<<21)
#define RV_COLOR_I8 (9u<<21)
#define RV_COLOR_UV88 (13u<<21)
#define RV_CSEL(a,b,c,d) (((a)<<8)|((b)<<10)|((c)<<12)|((d)<<14))
#define RV_CSEL_A 0u
#define RV_CSEL_R 1u
#define RV_CSEL_G 2u
#define RV_CSEL_B 3u
#define RV_SC_XY(x,y) ((x)|((y)<<13))
/* R300 ZB-format S8_UINT_Z24_UNORM: S in low eight bits. */
#define RV_BLEND_ENABLE 1u
#define RV_BLEND_SEPARATE_ALPHA 2u
#define RV_BLEND_READ 4u
#define RV_ZB_STENCIL_ENABLE 1u
#define RV_ZB_DEPTH_ENABLE 2u
#define RV_ZB_DEPTH_WRITE 4u
#define RV_ZB_FRONT_BACK 16u
#define RV_ZB_REFMASK_BF 64u
#define RV_ZB_FORMAT_D16 0u
#define RV_ZB_FORMAT_D24S8 2u
#define RV_CULL_FRONT 1u
#define RV_CULL_BACK 2u
#define RV_FRONT_CW 4u
#define RV_WAIT_2D_3D_IDLECLEAN ((1u<<16)|(1u<<17))
#endif
