/* SPDX-License-Identifier: MIT */
#include "gui.h"
#include "mc.h"

#define R(m, r) ((m)->regs[(r) / RV_DWORD_BYTES])

#define RV_2D_COORD_BITS 14u
#define RV_2D_COORD_MASK ((1u << RV_2D_COORD_BITS) - 1)
#define RV_2D_HI_SHIFT 16
#define RV_SC_SIGN (1u << 15)
#define RV_PITCH_OFFSET_OFFSET_MASK 0x3fffffu
#define RV_PITCH_OFFSET_OFFSET_SHIFT 10
#define RV_PITCH_OFFSET_PITCH_SHIFT 22
#define RV_PITCH_OFFSET_PITCH_MASK 0xffu
#define RV_PITCH_OFFSET_PITCH_UNIT_SHIFT 6
#define RV_PITCH_OFFSET_TILE_SHIFT 30
#define RV_CLR_CMP_FCN_SRC_SHIFT 0
#define RV_CLR_CMP_FCN_DST_SHIFT 8
#define RV_CLR_CMP_FCN_MASK 7u
#define RV_CLR_CMP_ENABLE_SHIFT 24
#define RV_CLR_CMP_ENABLE_MASK 3u
#define RV_ROP3_TERMS 8u
#define RV_ROP3_P (1u << 2)
#define RV_ROP3_S (1u << 1)
#define RV_ROP3_D (1u << 0)

enum {
    RV_SRC_DATATYPE_COLOR = 3,
};

enum {
    RV_SRC_LOAD_MEMORY = 2,
};

enum {
    RV_CMP_FALSE = 0,
    RV_CMP_TRUE = 1,
    RV_CMP_EQ = 4,
    RV_CMP_NEQ = 5,
};

enum {
    RV_CMP_ENABLE_DST = 0,
    RV_CMP_ENABLE_SRC = 1,
};

typedef struct {
    int left, top, right, bottom;
} Clip;

typedef struct {
    uint64_t base;
    unsigned pitch;
} Surface;

static uint32_t rop(uint32_t s, uint32_t d, uint32_t p, uint32_t r)
{
    uint32_t v = 0;

    for (unsigned i = 0; i < RV_ROP3_TERMS; i++) {
        if (r & (1u << i)) {
            v |= (i & RV_ROP3_P ? p : ~p) & (i & RV_ROP3_S ? s : ~s) &
                 (i & RV_ROP3_D ? d : ~d);
        }
    }
    return v;
}

static bool rop_uses(uint32_t r, unsigned term)
{
    for (unsigned i = 0; i < RV_ROP3_TERMS; i++) {
        if (!(i & term) && !!(r & (1u << i)) != !!(r & (1u << (i | term)))) {
            return true;
        }
    }
    return false;
}

static int coord(uint32_t v)
{
    int x = v & RV_2D_COORD_MASK;

    return x & (1 << (RV_2D_COORD_BITS - 1)) ? x - (1 << RV_2D_COORD_BITS) : x;
}

static int scissor(uint32_t v)
{
    int x = v & RV_2D_COORD_MASK;

    return v & RV_SC_SIGN ? -x : x;
}

unsigned rv_gui_bytes_per_pixel(uint32_t g)
{
    switch ((g >> RV_GMC_DST_DATATYPE_SHIFT) & RV_GMC_DST_DATATYPE_MASK) {
    case RV_DATATYPE_8BPP:
        return 1;
    case RV_DATATYPE_ARGB1555:
    case RV_DATATYPE_RGB565:
        return 2;
    case RV_DATATYPE_ARGB8888:
        return 4;
    default:
        return 0;
    }
}

static bool surface(uint32_t po, Surface *s)
{
    s->base = (uint64_t)(po & RV_PITCH_OFFSET_OFFSET_MASK) <<
              RV_PITCH_OFFSET_OFFSET_SHIFT;
    s->pitch = ((po >> RV_PITCH_OFFSET_PITCH_SHIFT) &
                RV_PITCH_OFFSET_PITCH_MASK) << RV_PITCH_OFFSET_PITCH_UNIT_SHIFT;
    return !(po >> RV_PITCH_OFFSET_TILE_SHIFT);
}

static bool pixel_address(const Surface *s, unsigned bpp, int x, int y,
                          uint64_t *addr)
{
    int64_t a = (int64_t)s->base + (int64_t)y * s->pitch + (int64_t)x * bpp;

    *addr = (uint64_t)a;
    return a >= 0;
}

static bool inside(const Clip *c, int x, int y)
{
    return x >= c->left && x < c->right && y >= c->top && y < c->bottom;
}

static bool compare(unsigned fcn, uint32_t v, uint32_t ref, uint32_t mask,
                    bool *blocked)
{
    switch (fcn) {
    case RV_CMP_FALSE:
        *blocked = false;
        return true;
    case RV_CMP_TRUE:
        *blocked = true;
        return true;
    case RV_CMP_EQ:
    case RV_CMP_NEQ:
        *blocked = (((v ^ ref) & mask) == 0) == (fcn == RV_CMP_EQ);
        return true;
    default:
        return false;
    }
}

void rv_gui_master_cntl(RVModel *m)
{
    uint32_t g = R(m, RV_DP_GUI_MASTER_CNTL);

    if (g & RV_GMC_CLR_CMP_FCN_DIS) {
        R(m, RV_CLR_CMP_CNTL) &=
            ~((RV_CLR_CMP_FCN_MASK << RV_CLR_CMP_FCN_SRC_SHIFT) |
              (RV_CLR_CMP_FCN_MASK << RV_CLR_CMP_FCN_DST_SHIFT));
    }
    if (g & RV_GMC_WR_MSK_DIS) {
        R(m, RV_DP_WRITE_MASK) = ~0u;
        R(m, RV_CLR_CMP_MASK) = ~0u;
    }
}

bool rv_gui_blit(RVModel *m, unsigned w, unsigned h)
{
    uint32_t g = R(m, RV_DP_GUI_MASTER_CNTL);
    uint32_t code = (g >> RV_GMC_ROP3_SHIFT) & RV_GMC_ROP3_MASK;
    uint32_t cm = R(m, RV_CLR_CMP_CNTL);
    uint32_t cmp_mask = R(m, RV_CLR_CMP_MASK);
    uint32_t mask = R(m, RV_DP_WRITE_MASK);
    uint32_t p = R(m, RV_DP_BRUSH_FRGD_CLR);
    uint32_t dyx = R(m, RV_DST_Y_X), syx = R(m, RV_SRC_Y_X);
    uint32_t def = R(m, RV_DEFAULT_SC_BOTTOM_RIGHT);
    uint32_t dir = R(m, RV_DP_CNTL);
    unsigned bpp = rv_gui_bytes_per_pixel(g);
    unsigned brush = (g >> RV_GMC_BRUSH_SHIFT) & RV_GMC_BRUSH_MASK;
    unsigned enable = (cm >> RV_CLR_CMP_ENABLE_SHIFT) & RV_CLR_CMP_ENABLE_MASK;
    unsigned fcn = (cm >> (enable == RV_CMP_ENABLE_SRC ?
                           RV_CLR_CMP_FCN_SRC_SHIFT :
                           RV_CLR_CMP_FCN_DST_SHIFT)) & RV_CLR_CMP_FCN_MASK;
    bool src_cmp = enable == RV_CMP_ENABLE_SRC && fcn != RV_CMP_FALSE;
    bool src = src_cmp || rop_uses(code, RV_ROP3_S);
    int xstep = dir & RV_DST_X_LEFT_TO_RIGHT ? 1 : -1;
    int ystep = dir & RV_DST_Y_TOP_TO_BOTTOM ? 1 : -1;
    Clip dclip = { 0, 0, def & RV_2D_COORD_MASK,
                   (def >> RV_2D_HI_SHIFT) & RV_2D_COORD_MASK };
    Clip sclip = dclip;
    Surface ds, ss;

    if (g & RV_GMC_DST_CLIPPING) {
        dclip = (Clip) {
            scissor(R(m, RV_SC_TOP_LEFT)),
            scissor(R(m, RV_SC_TOP_LEFT) >> RV_2D_HI_SHIFT),
            scissor(R(m, RV_SC_BOTTOM_RIGHT)),
            scissor(R(m, RV_SC_BOTTOM_RIGHT) >> RV_2D_HI_SHIFT),
        };
    }
    if (g & RV_GMC_SRC_CLIPPING) {
        uint32_t sbr = R(m, RV_SRC_SC_BOTTOM_RIGHT);

        sclip.right = sbr & RV_2D_COORD_MASK;
        sclip.bottom = (sbr >> RV_2D_HI_SHIFT) & RV_2D_COORD_MASK;
    }
    if (!bpp || (g & RV_GMC_3D_FCN_EN) ||
        !(g & RV_GMC_DST_PITCH_OFFSET_CNTL) ||
        !surface(R(m, RV_DST_PITCH_OFFSET), &ds) ||
        (enable != RV_CMP_ENABLE_DST && enable != RV_CMP_ENABLE_SRC) ||
        (rop_uses(code, RV_ROP3_P) && brush != RV_BRUSH_SOLID_COLOR &&
         brush != RV_BRUSH_SOLID_COLOR_ALT)) {
        return false;
    }
    if (src && (!(g & RV_GMC_SRC_PITCH_OFFSET_CNTL) ||
                !surface(R(m, RV_SRC_PITCH_OFFSET), &ss) ||
                ((g >> RV_GMC_SRC_DATATYPE_SHIFT) & RV_GMC_SRC_DATATYPE_MASK) !=
                RV_SRC_DATATYPE_COLOR ||
                ((g >> RV_GMC_SRC_LOAD_SHIFT) & RV_GMC_SRC_LOAD_MASK) !=
                RV_SRC_LOAD_MEMORY)) {
        return false;
    }
    for (unsigned j = 0; j < h; j++) {
        int dy = coord(dyx >> RV_2D_HI_SHIFT) + ystep * (int)j;
        int sy = coord(syx >> RV_2D_HI_SHIFT) + ystep * (int)j;

        for (unsigned i = 0; i < w; i++) {
            int dx = coord(dyx) + xstep * (int)i;
            int sx = coord(syx) + xstep * (int)i;
            uint8_t sb[RV_DWORD_BYTES] = { 0 }, db[RV_DWORD_BYTES];
            uint32_t s = 0, d;
            uint64_t da, sa;
            bool blocked;

            if (!inside(&dclip, dx, dy) || (src && !inside(&sclip, sx, sy))) {
                continue;
            }
            if (!pixel_address(&ds, bpp, dx, dy, &da) ||
                !rv_mc_read(m, da, db, bpp)) {
                return false;
            }
            if (src && (!pixel_address(&ss, bpp, sx, sy, &sa) ||
                        !rv_mc_read(m, sa, sb, bpp))) {
                return false;
            }
            d = rv_ld(db, bpp);
            s = rv_ld(sb, bpp);
            if (!compare(fcn, src_cmp ? s : d,
                         R(m, src_cmp ? RV_CLR_CMP_CLR_SRC :
                           RV_CLR_CMP_CLR_DST),
                         cmp_mask, &blocked)) {
                return false;
            }
            if (blocked) {
                continue;
            }
            rv_st(db, bpp, (rop(s, d, p, code) & mask) | (d & ~mask));
            if (!rv_mc_write(m, da, db, bpp)) {
                return false;
            }
        }
    }
    return true;
}
