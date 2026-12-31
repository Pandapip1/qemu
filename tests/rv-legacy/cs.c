/* SPDX-License-Identifier: MIT */
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <drm/radeon_drm.h>

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

#define RENDER_NODE "/dev/dri/renderD128"
#define SURFACE_W 64u
#define SURFACE_H 64u
#define PIXEL_BYTES 4u
#define SURFACE_PITCH (SURFACE_W * PIXEL_BYTES)
#define SURFACE_BYTES (SURFACE_PITCH * SURFACE_H)
#define FILL_X (SURFACE_W / 2)
#define VERTICES 3u
#define VERTEX_DWORDS 8u
#define ATTRIBUTE_DWORDS 4u
#define VERTEX_BYTES (VERTICES * VERTEX_DWORDS * sizeof(float))
#define PAGE_BYTES 4096u
#define IB_MAX_DWORDS 4096u
#define RELOC_DWORDS (sizeof(struct drm_radeon_cs_reloc) / sizeof(uint32_t))
#define RASTER_EDGE_BAND 2

#define PACKET_TYPE_SHIFT 30
#define PACKET_COUNT_SHIFT 16
#define PACKET3_OPCODE_SHIFT 8
#define PACKET0_ONE_REG_WR (1u << 15)
#define PACKET0(reg, n) \
    ((((uint32_t)(n) - 1) << PACKET_COUNT_SHIFT) | ((reg) >> 2))
#define PACKET3(op, n) \
    ((3u << PACKET_TYPE_SHIFT) | (((uint32_t)(n) - 1) << PACKET_COUNT_SHIFT) | \
     ((op) << PACKET3_OPCODE_SHIFT))
#define PACKET3_NOP 0x10u
#define PACKET3_3D_LOAD_VBPNTR 0x2fu
#define PACKET3_3D_DRAW_VBUF_2 0x34u

#define WAIT_UNTIL 0x1720u
#define WAIT_2D_IDLECLEAN (1u << 16)
#define WAIT_3D_IDLECLEAN (1u << 17)
#define DST_PITCH_OFFSET 0x142cu
#define DST_Y_X 0x1438u
#define DST_HEIGHT_WIDTH 0x143cu
#define DP_GUI_MASTER_CNTL 0x146cu
#define DP_BRUSH_FRGD_CLR 0x147cu
#define DP_CNTL 0x16c0u
#define SC_TOP_LEFT 0x16ecu
#define SC_BOTTOM_RIGHT 0x16f0u
#define DSTCACHE_CTLSTAT 0x1714u
#define RB2D_DC_FLUSH_ALL 0xfu
#define DST_X_LEFT_TO_RIGHT (1u << 0)
#define DST_Y_TOP_TO_BOTTOM (1u << 1)
#define GMC_DST_PITCH_OFFSET_CNTL (1u << 1)
#define GMC_DST_CLIPPING (1u << 3)
#define GMC_BRUSH_SOLID_COLOR (13u << 4)
#define GMC_DST_32BPP (6u << 8)
#define GMC_SRC_DATATYPE_COLOR (3u << 12)
#define GMC_ROP3_SHIFT 16
#define ROP3_P 0xf0u
#define GMC_CLR_CMP_CNTL_DIS (1u << 28)
#define GMC_WR_MSK_DIS (1u << 30)
#define PITCH_OFFSET_PITCH_SHIFT 22
#define PITCH_OFFSET_PITCH_UNIT 64u
#define HI_SHIFT 16

#define VAP_CNTL 0x2080u
#define PVS_NUM_SLOTS 10u
#define PVS_NUM_CNTLRS 5u
#define VF_MAX_VTX_NUM 12u
#define PVS_NUM_SLOTS_SHIFT 0
#define PVS_NUM_CNTLRS_SHIFT 4
#define PVS_NUM_FPUS_SHIFT 8
#define VF_MAX_VTX_NUM_SHIFT 18
#define R500_TCL_STATE_OPTIMIZATION (1u << 23)
#define VAP_OUTPUT_VTX_FMT_0 0x2090u
#define VAP_OUTPUT_VTX_FMT_1 0x2094u
#define OUT_FMT_POS_PRESENT (1u << 0)
#define OUT_FMT_COLOR_0_PRESENT (1u << 1)
#define SE_VPORT_XSCALE 0x2098u
#define SE_VPORT_XOFFSET 0x209cu
#define SE_VPORT_YSCALE 0x20a0u
#define SE_VPORT_YOFFSET 0x20a4u
#define SE_VPORT_ZSCALE 0x20a8u
#define SE_VPORT_ZOFFSET 0x20acu
#define VAP_VTE_CNTL 0x20b0u
#define VTE_XYZ_SCALE_OFFSET_ENA 0x3fu
#define VTE_VTX_W0_FMT (1u << 10)
#define VAP_VTX_SIZE 0x20b4u
#define VAP_VF_MAX_VTX_INDX 0x2134u
#define VAP_VF_MIN_VTX_INDX 0x2138u
#define VAP_PROG_STREAM_CNTL_0 0x2150u
#define VAP_VTX_STATE_CNTL 0x2180u
#define VAP_VSM_VTX_ASSM 0x2184u
#define VAP_PROG_STREAM_CNTL_EXT_0 0x21e0u
#define VAP_CLIP_CNTL 0x221cu
#define VAP_PVS_STATE_FLUSH_REG 0x2284u
#define VAP_PVS_FLOW_CNTL_OPC 0x22dcu
#define VAP_PVS_VECTOR_INDX_REG 0x2200u
#define VAP_PVS_VECTOR_DATA_REG 0x2208u
#define VAP_PVS_CODE_CNTL_0 0x22d0u
#define VAP_PVS_CONST_CNTL 0x22d4u
#define VAP_PVS_CODE_CNTL_1 0x22d8u
#define PVS_LAST_INST_SHIFT 20
#define PVS_XYZW_VALID_INST_SHIFT 10
#define PSC_DATA_TYPE_FLOAT_4 3u
#define PSC_DST_VEC_LOC_SHIFT 8
#define PSC_LAST_VEC (1u << 13)
#define PSC_STREAM_SHIFT 16
#define PSC_SWIZZLE_XYZW ((0u << 0) | (1u << 3) | (2u << 6) | (3u << 9))
#define PSC_WRITE_ENA_XYZW (15u << 12)
#define PVS_OP_VE_ADD 3u
#define PVS_DST_REG_OUT 2u
#define PVS_DST_REG_TYPE_SHIFT 8
#define PVS_DST_OFFSET_SHIFT 13
#define PVS_DST_WE_XYZW (15u << 20)
#define PVS_SRC_REG_TEMPORARY 0u
#define PVS_SRC_REG_INPUT 1u
#define PVS_SRC_OFFSET_SHIFT 5
#define PVS_SRC_SWIZZLE_SHIFT 13
#define PVS_SRC_SWIZZLE_BITS 3
#define PVS_SRC_SELECT_FORCE_0 4u
#define PVS_INSTRUCTION_DWORDS 4u
#define POSITION_INPUT 0u
#define COLOR_INPUT 1u
#define PVS_INSTRUCTIONS 2u

#define GB_ENABLE 0x4008u
#define GB_MSPOS0 0x4010u
#define GB_MSPOS1 0x4014u
#define MSPOS0_CENTER 0x66666666u
#define MSPOS1_CENTER 0x06666666u
#define GB_AA_CONFIG 0x4020u
#define GB_Z_PEQ_CONFIG 0x4028u
#define TX_ENABLE 0x4104u
#define GA_POINT_SIZE 0x421cu
#define GA_POINT_MINMAX 0x4230u
#define GA_LINE_CNTL 0x4234u
#define GA_ONE_PIXEL 6u
#define GA_LINE_END_SQR (2u << 16)
#define GA_COLOR_CONTROL 0x4278u
#define GA_RGB0_ALPHA0_GOURAUD ((2u << 0) | (2u << 2))
#define SU_POLY_OFFSET_ENABLE 0x42b4u
#define SU_CULL_MODE 0x42b8u
#define RS_COUNT 0x4300u
#define RS_INST_COUNT 0x4304u
#define RS_COUNT_HIRES_EN (1u << 18)
#define RS_IC_COUNT_SHIFT 7
#define R300_RS_IP_0 0x4310u
#define R300_RS_INST_0 0x4330u
#define R300_RS_INST_COL_CN_WRITE (1u << 14)
#define R500_RS_IP_0 0x4074u
#define R500_RS_INST_0 0x4320u
#define R500_RS_INST_COL_CN_WRITE (1u << 16)
#define SC_CLIP_RULE 0x43d0u
#define SC_CLIP_RULE_ALL 0xffffu
#define SC_SCISSOR0 0x43e0u
#define SC_SCISSOR1 0x43e4u
#define SC_Y_SHIFT 13
#define R300_SCISSORS_OFFSET 1440u
#define SC_SCREENDOOR 0x43e8u
#define SC_SCREENDOOR_ALL 0xffffffu
#define US_CONFIG 0x4600u
#define US_PIXSIZE 0x4604u
#define R300_US_CODE_OFFSET 0x4608u
#define R300_US_CODE_ADDR_0 0x4610u
#define R300_US_CODE_ADDRS 4u
#define R300_US_ALU_RGB_ADDR_0 0x46c0u
#define R300_US_ALU_ALPHA_ADDR_0 0x47c0u
#define R300_US_ALU_RGB_INST_0 0x48c0u
#define R300_US_ALU_ALPHA_INST_0 0x49c0u
#define R300_LAST_NODE (1u << 22)
#define R300_ALU_DSTC_OUTPUT_XYZ (7u << 26)
#define R300_ALU_DSTA_OUTPUT (1u << 24)
#define R300_ALU_ARG0_SHIFT 0
#define R300_ALU_ARG1_SHIFT 7
#define R300_ALU_ARG2_SHIFT 14
#define R300_ALU_ARGC_SRC0C_XYZ 0u
#define R300_ALU_ARGC_ZERO 20u
#define R300_ALU_ARGC_ONE 21u
#define R300_ALU_ARGA_SRC0A 9u
#define R300_ALU_ARGA_ZERO 16u
#define R300_ALU_ARGA_ONE 17u
#define R500_US_CODE_ADDR 0x4630u
#define R500_US_CODE_RANGE 0x4634u
#define R500_US_CODE_OFFSET 0x4638u
#define R500_US_FC_CTRL 0x4624u
#define R500_GA_US_VECTOR_INDEX 0x4250u
#define R500_GA_US_VECTOR_DATA 0x4254u
#define R500_INST_TYPE_OUT (1u << 0)
#define R500_INST_LAST (1u << 8)
#define R500_INST_OMASK_RGBA (15u << 15)
#define R500_ALU_RGB_G_SWIZ_A_G (1u << 5)
#define R500_ALU_RGB_B_SWIZ_A_B (2u << 8)
#define R500_ALU_RGB_SWIZ_B_1 ((6u << 15) | (6u << 18) | (6u << 21))
#define R500_ALPHA_SWIZ_A_A (3u << 14)
#define R500_ALPHA_SWIZ_B_1 (6u << 21)
#define R500_ALU_RGBA_SWIZ_C_0 ((4u << 14) | (4u << 17) | (4u << 20) | \
                                (4u << 27))
#define R500_INSTRUCTION_DWORDS 6u
#define US_OUT_FMT_0 0x46a4u
#define US_OUT_FMTS 4u
#define US_OUT_FMT_UNUSED 15u
#define US_OUT_C0_SEL_R (1u << 8)
#define US_OUT_C1_SEL_G (2u << 10)
#define US_OUT_C2_SEL_B (3u << 12)
#define US_OUT_C3_SEL_A (0u << 14)
#define FG_ALPHA_FUNC 0x4bd4u
#define RB3D_CCTL 0x4e00u
#define RB3D_CCTL_NO_WRITE_COMPRESSION (1u << 13)
#define RB3D_BLENDCNTL 0x4e04u
#define RB3D_ABLENDCNTL 0x4e08u
#define RB3D_COLOR_CHANNEL_MASK 0x4e0cu
#define RB3D_COLOR_CHANNEL_MASK_ALL 15u
#define RB3D_ROPCNTL 0x4e18u
#define RB3D_COLOROFFSET0 0x4e28u
#define RB3D_COLORPITCH0 0x4e38u
#define RB3D_COLORFORMAT_ARGB8888 (6u << 21)
#define RB3D_DSTCACHE_CTLSTAT 0x4e4cu
#define RB3D_DC_FLUSH_ALL 0xau
#define RB3D_DITHER_CTL 0x4e50u
#define RB3D_DITHER_ROUND 5u
#define RB3D_AARESOLVE_CTL 0x4e88u
#define ZB_CNTL 0x4f00u
#define ZB_ZSTENCILCNTL 0x4f04u
#define ZB_STENCILREFMASK 0x4f08u
#define ZB_ZTOP 0x4f14u
#define ZB_ZCACHE_CTLSTAT 0x4f18u
#define ZB_ZC_FLUSH_FREE 3u
#define ZB_BW_CNTL 0x4f1cu
#define R500_ZB_STENCILREFMASK_BF 0x4fd4u
#define VF_PRIM_TRIANGLES 4u
#define VF_PRIM_WALK_LIST (2u << 4)
#define VF_NUM_VERTICES_SHIFT 16
#define VBPNTR_FORCE_PREFETCH (1u << 5)
#define VBPNTR_ARRAYS 2u
#define VBPNTR_STRIDE_SHIFT 8
#define VBPNTR_SECOND_SHIFT 16

typedef struct {
    const char *name;
    uint32_t domain;
    uint32_t used_domain;
    uint32_t fill;
} SurfaceSpec;

typedef struct {
    uint32_t handle;
    uint32_t *map;
    unsigned reloc;
} Bo;

typedef struct {
    uint32_t ib[IB_MAX_DWORDS];
    unsigned n;
    struct drm_radeon_cs_reloc relocs[8];
    unsigned nrelocs;
    bool r500;
    unsigned vert_fpus;
} Cs;

static const struct {
    const char *family;
    bool r500;
    unsigned vert_fpus;
} chips[] = {
    { "RV350", false, 2 },
    { "RV530", true, 5 },
};

static const SurfaceSpec specs[] = {
    { "vram", RADEON_GEM_DOMAIN_VRAM, RADEON_GEM_DOMAIN_VRAM, 0xff00ff00u },
    { "gtt", RADEON_GEM_DOMAIN_GTT, RADEON_GEM_DOMAIN_GTT, 0xff00ffffu },
    { "gtt-to-vram", RADEON_GEM_DOMAIN_GTT, RADEON_GEM_DOMAIN_VRAM,
      0xffffff00u },
    { "vram-to-gtt", RADEON_GEM_DOMAIN_VRAM, RADEON_GEM_DOMAIN_GTT,
      0xff808080u },
};

static const float vertices[VERTICES][VERTEX_DWORDS] = {
    { -1.0f, -1.0f, 0.5f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f },
    { 1.0f, -1.0f, 0.5f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f },
    { -1.0f, 1.0f, 0.5f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f },
};

#define TRIANGLE_COLOR 0xff0000ffu

static uint32_t initial(unsigned x, unsigned y)
{
    return 0xa5000000u | (y << 8) | x;
}

static uint32_t fbits(float f)
{
    uint32_t v;

    memcpy(&v, &f, sizeof(v));
    return v;
}

static void emit(Cs *c, uint32_t w)
{
    if (c->n == IB_MAX_DWORDS) {
        fprintf(stderr, "rv-legacy cs: IB overflow\n");
        exit(1);
    }
    c->ib[c->n++] = w;
}

static void reg(Cs *c, uint32_t r, uint32_t v)
{
    emit(c, PACKET0(r, 1));
    emit(c, v);
}

static void reloc(Cs *c, const Bo *bo)
{
    emit(c, PACKET3(PACKET3_NOP, 1));
    emit(c, bo->reloc * RELOC_DWORDS);
}

static void reg_reloc(Cs *c, uint32_t r, uint32_t v, const Bo *bo)
{
    reg(c, r, v);
    reloc(c, bo);
}

static void upload(Cs *c, uint32_t r, const uint32_t *w, unsigned n)
{
    emit(c, PACKET0(r, n) | PACKET0_ONE_REG_WR);
    for (unsigned i = 0; i < n; i++) {
        emit(c, w[i]);
    }
}

static unsigned add_reloc(Cs *c, uint32_t handle, uint32_t domain,
                          bool write)
{
    struct drm_radeon_cs_reloc *r = &c->relocs[c->nrelocs];

    r->handle = handle;
    r->read_domains = domain;
    r->write_domain = write ? domain : 0;
    r->flags = 0;
    return c->nrelocs++;
}

static int create(int fd, uint32_t size, uint32_t domain, Bo *bo)
{
    struct drm_radeon_gem_create gc = {
        .size = size,
        .alignment = PAGE_BYTES,
        .initial_domain = domain,
    };
    struct drm_radeon_gem_mmap gm = { 0 };
    void *p;

    if (ioctl(fd, DRM_IOCTL_RADEON_GEM_CREATE, &gc)) {
        perror("rv-legacy cs: GEM_CREATE");
        return -1;
    }
    gm.handle = gc.handle;
    gm.size = size;
    if (ioctl(fd, DRM_IOCTL_RADEON_GEM_MMAP, &gm)) {
        perror("rv-legacy cs: GEM_MMAP");
        return -1;
    }
    p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
             gm.addr_ptr);
    if (p == MAP_FAILED) {
        perror("rv-legacy cs: mmap");
        return -1;
    }
    bo->handle = gc.handle;
    bo->map = p;
    return 0;
}

static uint32_t pvs_dst_out(unsigned index)
{
    return PVS_OP_VE_ADD | (PVS_DST_REG_OUT << PVS_DST_REG_TYPE_SHIFT) |
           (index << PVS_DST_OFFSET_SHIFT) | PVS_DST_WE_XYZW;
}

static uint32_t pvs_src(unsigned type, unsigned index, const unsigned swz[4])
{
    uint32_t v = type | (index << PVS_SRC_OFFSET_SHIFT);

    for (unsigned i = 0; i < 4; i++) {
        v |= swz[i] << (PVS_SRC_SWIZZLE_SHIFT + PVS_SRC_SWIZZLE_BITS * i);
    }
    return v;
}

static void emit_2d_fill(Cs *c, const Bo *bo, uint32_t color)
{
    reg(c, DP_GUI_MASTER_CNTL,
        GMC_DST_PITCH_OFFSET_CNTL | GMC_DST_CLIPPING | GMC_BRUSH_SOLID_COLOR |
        GMC_DST_32BPP | GMC_SRC_DATATYPE_COLOR |
        (ROP3_P << GMC_ROP3_SHIFT) | GMC_CLR_CMP_CNTL_DIS | GMC_WR_MSK_DIS);
    reg(c, DP_CNTL, DST_X_LEFT_TO_RIGHT | DST_Y_TOP_TO_BOTTOM);
    reg(c, SC_TOP_LEFT, 0);
    reg(c, SC_BOTTOM_RIGHT, (SURFACE_H << HI_SHIFT) | SURFACE_W);
    reg(c, DP_BRUSH_FRGD_CLR, color);
    reg_reloc(c, DST_PITCH_OFFSET,
              (SURFACE_PITCH / PITCH_OFFSET_PITCH_UNIT) <<
              PITCH_OFFSET_PITCH_SHIFT, bo);
    reg(c, DST_Y_X, FILL_X);
    reg(c, DST_HEIGHT_WIDTH, (SURFACE_H << HI_SHIFT) | (SURFACE_W - FILL_X));
    reg(c, DSTCACHE_CTLSTAT, RB2D_DC_FLUSH_ALL);
    reg(c, WAIT_UNTIL, WAIT_2D_IDLECLEAN | WAIT_3D_IDLECLEAN);
}

static void emit_fragment(Cs *c)
{
    if (!c->r500) {
        reg(c, R300_RS_IP_0, 0);
        reg(c, R300_RS_INST_0, R300_RS_INST_COL_CN_WRITE);
        reg(c, US_CONFIG, 0);
        reg(c, R300_US_CODE_OFFSET, 0);
        for (unsigned k = 0; k < R300_US_CODE_ADDRS; k++) {
            reg(c, R300_US_CODE_ADDR_0 + 4 * k,
                k + 1 == R300_US_CODE_ADDRS ? R300_LAST_NODE : 0);
        }
        reg(c, R300_US_ALU_RGB_ADDR_0, R300_ALU_DSTC_OUTPUT_XYZ);
        reg(c, R300_US_ALU_ALPHA_ADDR_0, R300_ALU_DSTA_OUTPUT);
        reg(c, R300_US_ALU_RGB_INST_0,
            (R300_ALU_ARGC_SRC0C_XYZ << R300_ALU_ARG0_SHIFT) |
            (R300_ALU_ARGC_ONE << R300_ALU_ARG1_SHIFT) |
            (R300_ALU_ARGC_ZERO << R300_ALU_ARG2_SHIFT));
        reg(c, R300_US_ALU_ALPHA_INST_0,
            (R300_ALU_ARGA_SRC0A << R300_ALU_ARG0_SHIFT) |
            (R300_ALU_ARGA_ONE << R300_ALU_ARG1_SHIFT) |
            (R300_ALU_ARGA_ZERO << R300_ALU_ARG2_SHIFT));
        return;
    }
    static const uint32_t out[R500_INSTRUCTION_DWORDS] = {
        R500_INST_TYPE_OUT | R500_INST_LAST | R500_INST_OMASK_RGBA,
        0,
        0,
        R500_ALU_RGB_G_SWIZ_A_G | R500_ALU_RGB_B_SWIZ_A_B |
        R500_ALU_RGB_SWIZ_B_1,
        R500_ALPHA_SWIZ_A_A | R500_ALPHA_SWIZ_B_1,
        R500_ALU_RGBA_SWIZ_C_0,
    };
    reg(c, R500_RS_IP_0, 0);
    reg(c, R500_RS_INST_0, R500_RS_INST_COL_CN_WRITE);
    reg(c, US_CONFIG, 0);
    reg(c, R500_US_CODE_ADDR, 0);
    reg(c, R500_US_CODE_RANGE, 0);
    reg(c, R500_US_CODE_OFFSET, 0);
    reg(c, R500_US_FC_CTRL, 0);
    reg(c, R500_GA_US_VECTOR_INDEX, 0);
    upload(c, R500_GA_US_VECTOR_DATA, out, ARRAY_SIZE(out));
}

static void emit_3d_state(Cs *c)
{
    static const unsigned id[4] = { 0, 1, 2, 3 };
    static const unsigned zero[4] = {
        PVS_SRC_SELECT_FORCE_0, PVS_SRC_SELECT_FORCE_0,
        PVS_SRC_SELECT_FORCE_0, PVS_SRC_SELECT_FORCE_0,
    };
    uint32_t pvs[PVS_INSTRUCTIONS * PVS_INSTRUCTION_DWORDS];
    unsigned off = c->r500 ? 0 : R300_SCISSORS_OFFSET;
    uint32_t psc = PSC_DATA_TYPE_FLOAT_4 |
                   (POSITION_INPUT << PSC_DST_VEC_LOC_SHIFT);
    uint32_t psc1 = PSC_DATA_TYPE_FLOAT_4 |
                    (COLOR_INPUT << PSC_DST_VEC_LOC_SHIFT) | PSC_LAST_VEC;
    uint32_t swz = PSC_SWIZZLE_XYZW | PSC_WRITE_ENA_XYZW;

    for (unsigned i = 0; i < PVS_INSTRUCTIONS; i++) {
        pvs[PVS_INSTRUCTION_DWORDS * i] = pvs_dst_out(i);
        pvs[PVS_INSTRUCTION_DWORDS * i + 1] =
            pvs_src(PVS_SRC_REG_INPUT, i, id);
        pvs[PVS_INSTRUCTION_DWORDS * i + 2] =
            pvs_src(PVS_SRC_REG_TEMPORARY, 0, zero);
        pvs[PVS_INSTRUCTION_DWORDS * i + 3] =
            pvs_src(PVS_SRC_REG_TEMPORARY, 0, zero);
    }
    reg(c, WAIT_UNTIL, WAIT_2D_IDLECLEAN | WAIT_3D_IDLECLEAN);
    reg(c, VAP_CNTL, (PVS_NUM_SLOTS << PVS_NUM_SLOTS_SHIFT) |
        (PVS_NUM_CNTLRS << PVS_NUM_CNTLRS_SHIFT) |
        (c->vert_fpus << PVS_NUM_FPUS_SHIFT) |
        (VF_MAX_VTX_NUM << VF_MAX_VTX_NUM_SHIFT) |
        (c->r500 ? R500_TCL_STATE_OPTIMIZATION : 0));
    reg(c, VAP_OUTPUT_VTX_FMT_0, OUT_FMT_POS_PRESENT | OUT_FMT_COLOR_0_PRESENT);
    reg(c, VAP_OUTPUT_VTX_FMT_1, 0);
    reg(c, SE_VPORT_XSCALE, fbits(SURFACE_W / 2.0f));
    reg(c, SE_VPORT_XOFFSET, fbits(SURFACE_W / 2.0f));
    reg(c, SE_VPORT_YSCALE, fbits(SURFACE_H / 2.0f));
    reg(c, SE_VPORT_YOFFSET, fbits(SURFACE_H / 2.0f));
    reg(c, SE_VPORT_ZSCALE, fbits(0.5f));
    reg(c, SE_VPORT_ZOFFSET, fbits(0.5f));
    reg(c, VAP_VTE_CNTL, VTE_VTX_W0_FMT | VTE_XYZ_SCALE_OFFSET_ENA);
    reg(c, VAP_VTX_SIZE, VERTEX_DWORDS);
    reg(c, VAP_VF_MIN_VTX_INDX, 0);
    reg(c, VAP_VF_MAX_VTX_INDX, VERTICES - 1);
    reg(c, VAP_PROG_STREAM_CNTL_0, psc | (psc1 << PSC_STREAM_SHIFT));
    reg(c, VAP_PROG_STREAM_CNTL_EXT_0, swz | (swz << PSC_STREAM_SHIFT));
    reg(c, VAP_VTX_STATE_CNTL, 0);
    reg(c, VAP_VSM_VTX_ASSM, (1u << POSITION_INPUT) | (1u << COLOR_INPUT));
    reg(c, VAP_CLIP_CNTL, 0);
    reg(c, VAP_PVS_STATE_FLUSH_REG, 0);
    reg(c, VAP_PVS_FLOW_CNTL_OPC, 0);
    reg(c, VAP_PVS_VECTOR_INDX_REG, 0);
    upload(c, VAP_PVS_VECTOR_DATA_REG, pvs, ARRAY_SIZE(pvs));
    reg(c, VAP_PVS_CODE_CNTL_0,
        ((PVS_INSTRUCTIONS - 1) << PVS_LAST_INST_SHIFT) |
        (POSITION_INPUT << PVS_XYZW_VALID_INST_SHIFT));
    reg(c, VAP_PVS_CODE_CNTL_1, PVS_INSTRUCTIONS - 1);
    reg(c, VAP_PVS_CONST_CNTL, 0);
    reg(c, GB_ENABLE, 0);
    reg(c, TX_ENABLE, 0);
    reg(c, GA_COLOR_CONTROL, GA_RGB0_ALPHA0_GOURAUD);
    reg(c, GA_POINT_SIZE, (GA_ONE_PIXEL << HI_SHIFT) | GA_ONE_PIXEL);
    reg(c, GA_POINT_MINMAX, (GA_ONE_PIXEL << HI_SHIFT) | GA_ONE_PIXEL);
    reg(c, GA_LINE_CNTL, GA_ONE_PIXEL | GA_LINE_END_SQR);
    reg(c, SU_CULL_MODE, 0);
    reg(c, SU_POLY_OFFSET_ENABLE, 0);
    reg(c, RS_COUNT, RS_COUNT_HIRES_EN | (1u << RS_IC_COUNT_SHIFT));
    reg(c, RS_INST_COUNT, 0);
    reg(c, SC_CLIP_RULE, SC_CLIP_RULE_ALL);
    reg(c, SC_SCISSOR0, off | (off << SC_Y_SHIFT));
    reg(c, SC_SCISSOR1, (off + SURFACE_W - 1) |
        ((off + SURFACE_H - 1) << SC_Y_SHIFT));
    reg(c, GB_AA_CONFIG, 0);
    reg(c, GB_MSPOS0, MSPOS0_CENTER);
    reg(c, GB_MSPOS1, MSPOS1_CENTER);
    reg(c, GB_Z_PEQ_CONFIG, 0);
    reg(c, SC_SCREENDOOR, SC_SCREENDOOR_ALL);
    reg(c, US_PIXSIZE, 0);
    emit_fragment(c);
    reg(c, US_OUT_FMT_0, US_OUT_C0_SEL_R | US_OUT_C1_SEL_G | US_OUT_C2_SEL_B |
        US_OUT_C3_SEL_A);
    for (unsigned k = 1; k < US_OUT_FMTS; k++) {
        reg(c, US_OUT_FMT_0 + 4 * k, US_OUT_FMT_UNUSED);
    }
    reg(c, FG_ALPHA_FUNC, 0);
    reg(c, ZB_CNTL, 0);
    reg(c, ZB_ZSTENCILCNTL, 0);
    reg(c, ZB_STENCILREFMASK, 0);
    if (c->r500) {
        reg(c, R500_ZB_STENCILREFMASK_BF, 0);
    }
    reg(c, ZB_ZTOP, 0);
    reg(c, ZB_BW_CNTL, 0);
    reg(c, RB3D_CCTL, RB3D_CCTL_NO_WRITE_COMPRESSION);
    reg(c, RB3D_BLENDCNTL, 0);
    reg(c, RB3D_ABLENDCNTL, 0);
    reg(c, RB3D_COLOR_CHANNEL_MASK, RB3D_COLOR_CHANNEL_MASK_ALL);
    reg(c, RB3D_ROPCNTL, 0);
    reg(c, RB3D_DITHER_CTL, RB3D_DITHER_ROUND);
    reg(c, RB3D_AARESOLVE_CTL, 0);
}

static void emit_draw(Cs *c, const Bo *target, const Bo *vb)
{
    uint32_t stride = VERTEX_DWORDS << VBPNTR_STRIDE_SHIFT;

    reg_reloc(c, RB3D_COLOROFFSET0, 0, target);
    reg_reloc(c, RB3D_COLORPITCH0, RB3D_COLORFORMAT_ARGB8888 | SURFACE_W,
              target);
    emit(c, PACKET3(PACKET3_3D_LOAD_VBPNTR, 4));
    emit(c, VBPNTR_ARRAYS | VBPNTR_FORCE_PREFETCH);
    emit(c, (ATTRIBUTE_DWORDS | stride) |
         ((ATTRIBUTE_DWORDS | stride) << VBPNTR_SECOND_SHIFT));
    emit(c, 0);
    emit(c, ATTRIBUTE_DWORDS * sizeof(float));
    reloc(c, vb);
    reloc(c, vb);
    emit(c, PACKET3(PACKET3_3D_DRAW_VBUF_2, 1));
    emit(c, VF_PRIM_TRIANGLES | VF_PRIM_WALK_LIST |
         (VERTICES << VF_NUM_VERTICES_SHIFT));
    reg(c, RB3D_DSTCACHE_CTLSTAT, RB3D_DC_FLUSH_ALL);
    reg(c, ZB_ZCACHE_CTLSTAT, ZB_ZC_FLUSH_FREE);
    reg(c, WAIT_UNTIL, WAIT_2D_IDLECLEAN | WAIT_3D_IDLECLEAN);
}

static int submit(int fd, Cs *c)
{
    struct drm_radeon_cs_chunk chunks[2] = {
        {
            .chunk_id = RADEON_CHUNK_ID_IB,
            .length_dw = c->n,
            .chunk_data = (uintptr_t)c->ib,
        },
        {
            .chunk_id = RADEON_CHUNK_ID_RELOCS,
            .length_dw = c->nrelocs * RELOC_DWORDS,
            .chunk_data = (uintptr_t)c->relocs,
        },
    };
    uint64_t ptrs[2] = { (uintptr_t)&chunks[0], (uintptr_t)&chunks[1] };
    struct drm_radeon_cs cs = {
        .num_chunks = 2,
        .chunks = (uintptr_t)ptrs,
    };

    if (ioctl(fd, DRM_IOCTL_RADEON_CS, &cs)) {
        perror("rv-legacy cs: CS");
        return -1;
    }
    return 0;
}

static unsigned check(const char *name, const uint32_t *p, uint32_t fill)
{
    unsigned bad = 0;

    for (unsigned y = 0; y < SURFACE_H; y++) {
        for (unsigned x = 0; x < SURFACE_W; x++) {
            int edge = (int)(x + y) - (int)(SURFACE_W - 1);
            uint32_t want;

            if (edge >= -RASTER_EDGE_BAND && edge <= RASTER_EDGE_BAND) {
                continue;
            }
            want = edge < 0 ? TRIANGLE_COLOR :
                   x >= FILL_X ? fill : initial(x, y);
            if (p[y * SURFACE_W + x] != want) {
                if (bad < 8) {
                    fprintf(stderr, "rv-legacy cs: %s (%u,%u) = %08x, "
                            "want %08x\n", name, x, y,
                            p[y * SURFACE_W + x], want);
                }
                bad++;
            }
        }
    }
    printf("rv-legacy cs: %s %s\n", name, bad ? "FAIL" : "ok");
    return bad;
}

int main(int argc, char **argv)
{
    static Cs c;
    Bo surface[ARRAY_SIZE(specs)], vb;
    unsigned bad = 0;
    int fd;
    size_t chip;

    for (chip = 0; chip < ARRAY_SIZE(chips); chip++) {
        if (argc == 2 && !strcmp(argv[1], chips[chip].family)) {
            break;
        }
    }
    if (chip == ARRAY_SIZE(chips)) {
        fprintf(stderr, "usage: %s RV350|RV530\n", argv[0]);
        return 2;
    }
    c.r500 = chips[chip].r500;
    c.vert_fpus = chips[chip].vert_fpus;
    fd = open(RENDER_NODE, O_RDWR);
    if (fd < 0) {
        perror("rv-legacy cs: " RENDER_NODE);
        return 1;
    }
    if (create(fd, PAGE_BYTES, RADEON_GEM_DOMAIN_GTT, &vb)) {
        return 1;
    }
    memcpy(vb.map, vertices, VERTEX_BYTES);
    vb.reloc = add_reloc(&c, vb.handle, RADEON_GEM_DOMAIN_GTT, false);
    for (size_t i = 0; i < ARRAY_SIZE(specs); i++) {
        if (create(fd, SURFACE_BYTES, specs[i].domain, &surface[i])) {
            return 1;
        }
        for (unsigned y = 0; y < SURFACE_H; y++) {
            for (unsigned x = 0; x < SURFACE_W; x++) {
                surface[i].map[y * SURFACE_W + x] = initial(x, y);
            }
        }
        surface[i].reloc = add_reloc(&c, surface[i].handle,
                                     specs[i].used_domain, true);
    }
    emit_3d_state(&c);
    for (size_t i = 0; i < ARRAY_SIZE(specs); i++) {
        emit_2d_fill(&c, &surface[i], specs[i].fill);
        emit_draw(&c, &surface[i], &vb);
    }
    if (submit(fd, &c)) {
        return 1;
    }
    for (size_t i = 0; i < ARRAY_SIZE(specs); i++) {
        struct drm_radeon_gem_wait_idle wi = { .handle = surface[i].handle };

        if (ioctl(fd, DRM_IOCTL_RADEON_GEM_WAIT_IDLE, &wi)) {
            perror("rv-legacy cs: GEM_WAIT_IDLE");
            return 1;
        }
        bad += check(specs[i].name, surface[i].map, specs[i].fill);
    }
    printf("rv-legacy cs: %s\n", bad ? "FAIL" : "PASS");
    return bad ? 1 : 0;
}
