/* SPDX-License-Identifier: MIT */
#include "rv.h"
#include "regs3d.h"
#include "draw.h"
#include "mc.h"
#include "gui.h"
#include <string.h>

#define R(m, r) ((m)->regs[(r) / RV_DWORD_BYTES])
#define RV_R300_MEM_CHANNEL_BITS 64u
#define RV_R520_MEM_CHANNEL_BITS 32u
#define RV_RB_BUFSZ_MAX (RV_MC_ADDRESS_BITS - 3u)
#define RV_2D_SIZE_MASK 0x3fffu
#define RV_2D_HI_SHIFT 16
#define RV_BLT_RECT_DWORDS 3u
#define RV_DWORD_BITS (RV_DWORD_BYTES * RV_BYTE_BITS)
#define RV_BRUSH_8X8_PIXELS (8u * 8u)
#define RV_BRUSH_32X1_PIXELS (32u * 1u)
#define RV_BRUSH_FG_COLORS 1u
#define RV_BRUSH_FG_BG_COLORS 2u

static uint32_t swap_halves(uint32_t v)
{
    return v << RV_2D_HI_SHIFT | v >> RV_2D_HI_SHIFT;
}

static uint32_t lane_mask(unsigned size)
{
    return size >= RV_DWORD_BYTES ? ~0u : (1u << (RV_BYTE_BITS * size)) - 1;
}

static uint32_t fb_hardwired(const RVModel *m, uint32_t v);

void rv_init(RVModel *m, const RVDie *die, const RVBoard *board,
             const RVHost *host, uint8_t *vram, size_t bytes)
{
    uint32_t fb = (uint32_t)((bytes - 1) >> RV_MC_LOCATION_SHIFT) <<
                  RV_MC_LOCATION_SHIFT;

    memset(m, 0, sizeof(*m));
    m->die = die;
    m->board = board;
    m->host = *host;
    m->vram = vram;
    m->vram_size = bytes;
    R(m, RV_MEMSIZE) = (uint32_t)bytes;
    R(m, RV_APER_SIZE) = (uint32_t)bytes;
    if (die->mc == RV_MC_R520) {
        m->mc_ind[RV_R520_MC_FB_LOCATION] = fb_hardwired(m, fb);
        m->mc_ind[RV_R520_MC_CNTL0] =
            (uint32_t)__builtin_ctz(board->mem_bus_bits /
                                    RV_R520_MEM_CHANNEL_BITS) <<
            RV_R520_MEM_NUM_CHANNELS_SHIFT;
    } else {
        R(m, RV_MC_FB_LOCATION) = fb;
        R(m, RV_MEM_CNTL) =
            (uint32_t)__builtin_ctz(board->mem_bus_bits /
                                    RV_R300_MEM_CHANNEL_BITS) &
            RV_MEM_NUM_CHANNELS_MASK;
    }
    R(m, RV_DP_WRITE_MASK) = ~0u;
    R(m, RV_DP_CNTL) = RV_DST_X_LEFT_TO_RIGHT | RV_DST_Y_TOP_TO_BOTTOM;
}

bool rv_irq_level(const RVModel *m)
{
    return (R(m, RV_GEN_INT_STATUS) & R(m, RV_GEN_INT_CNTL)) != 0;
}

static void irq_update(RVModel *m)
{
    m->host.irq(m->host.opaque, rv_irq_level(m));
}

static uint32_t pcie_index_mask(const RVModel *m)
{
    return (m->die->gen == RV_GEN_R500 ? RV_R500_PCIE_REGS :
            RV_R400_PCIE_REGS) - 1;
}

static uint32_t fb_hardwired(const RVModel *m, uint32_t v)
{
    uint32_t fixed = (1u << (m->die->fb_granularity_shift -
                             RV_MC_LOCATION_SHIFT)) - 1;

    return (v & ~fixed) | (fixed << RV_MC_LOCATION_SHIFT);
}

static bool mc_read32(RVModel *m, uint64_t mc, uint32_t *v)
{
    uint8_t b[RV_DWORD_BYTES];

    if (!rv_mc_read(m, mc, b, sizeof(b))) {
        return false;
    }
    *v = rv_ld(b, sizeof(b));
    return true;
}

static bool mc_write32(RVModel *m, uint64_t mc, uint32_t v)
{
    uint8_t b[RV_DWORD_BYTES];

    rv_st(b, sizeof(b), v);
    return rv_mc_write(m, mc, b, sizeof(b));
}

static unsigned csq_mode(const RVModel *m)
{
    return R(m, RV_CP_CSQ_CNTL) >> RV_CSQ_MODE_SHIFT;
}

static bool primary_pio(const RVModel *m)
{
    unsigned mode = csq_mode(m);

    return mode == RV_CSQ_PRIPIO_INDDIS || mode == RV_CSQ_PRIPIO_INDBM ||
           mode == RV_CSQ_PRIPIO_INDPIO;
}

static bool primary_bm(const RVModel *m)
{
    unsigned mode = csq_mode(m);

    return mode == RV_CSQ_PRIBM_INDDIS || mode == RV_CSQ_PRIBM_INDBM;
}

static bool indirect_bm(const RVModel *m)
{
    unsigned mode = csq_mode(m);

    return mode == RV_CSQ_PRIPIO_INDBM || mode == RV_CSQ_PRIBM_INDBM;
}

static bool known_opcode(unsigned op)
{
    switch (op) {
    case RV_PACKET3_NOP:
    case RV_PACKET3_BITBLT_MULTI:
    case RV_3D_DRAW_VBUF:
    case RV_3D_DRAW_IMMD:
    case RV_3D_DRAW_INDX:
    case RV_3D_LOAD_VBPNTR:
    case RV_3D_CLEAR_ZMASK:
    case RV_INDX_BUFFER:
    case RV_3D_DRAW_VBUF_2:
    case RV_3D_DRAW_IMMD_2:
    case RV_3D_DRAW_INDX_2:
    case RV_3D_CLEAR_HIZ:
    case RV_3D_CLEAR_CMASK:
        return true;
    default:
        return false;
    }
}

static void write_reg(RVModel *m, uint32_t r, uint32_t v, uint32_t mask,
                      bool from_cp);

static bool brush_layout(uint32_t g, unsigned *colors, unsigned *data)
{
    unsigned bpp = rv_gui_bytes_per_pixel(g);

    switch ((g >> RV_GMC_BRUSH_SHIFT) & RV_GMC_BRUSH_MASK) {
    case RV_BRUSH_8X8_MONO_FG_BG:
        *colors = RV_BRUSH_FG_BG_COLORS;
        *data = RV_BRUSH_8X8_PIXELS / RV_DWORD_BITS;
        return true;
    case RV_BRUSH_8X8_MONO_FG_LA:
        *colors = RV_BRUSH_FG_COLORS;
        *data = RV_BRUSH_8X8_PIXELS / RV_DWORD_BITS;
        return true;
    case RV_BRUSH_32X1_MONO_FG_BG:
        *colors = RV_BRUSH_FG_BG_COLORS;
        *data = RV_BRUSH_32X1_PIXELS / RV_DWORD_BITS;
        return true;
    case RV_BRUSH_32X1_MONO_FG_LA:
        *colors = RV_BRUSH_FG_COLORS;
        *data = RV_BRUSH_32X1_PIXELS / RV_DWORD_BITS;
        return true;
    case RV_BRUSH_8X8_COLOR:
        *colors = 0;
        *data = RV_BRUSH_8X8_PIXELS * bpp / RV_DWORD_BYTES;
        return bpp != 0;
    case RV_BRUSH_SOLID_COLOR:
    case RV_BRUSH_SOLID_COLOR_ALT:
        *colors = RV_BRUSH_FG_COLORS;
        *data = 0;
        return true;
    case RV_BRUSH_NONE:
        *colors = 0;
        *data = 0;
        return true;
    default:
        return false;
    }
}

static bool bitblt_multi(RVModel *m, const uint32_t *d, unsigned n)
{
    static const struct {
        uint32_t flag;
        uint32_t reg;
    } setup[] = {
        { RV_GMC_SRC_PITCH_OFFSET_CNTL, RV_SRC_PITCH_OFFSET },
        { RV_GMC_DST_PITCH_OFFSET_CNTL, RV_DST_PITCH_OFFSET },
        { RV_GMC_SRC_CLIPPING, RV_SRC_SC_BOTTOM_RIGHT },
        { RV_GMC_DST_CLIPPING, RV_SC_TOP_LEFT },
        { RV_GMC_DST_CLIPPING, RV_SC_BOTTOM_RIGHT },
    };
    static const uint32_t colors_fg_bg[] = {
        RV_DP_BRUSH_BKGD_CLR, RV_DP_BRUSH_FRGD_CLR,
    };
    uint32_t g = d[0];
    unsigned k = 1, colors, data;

    if (!brush_layout(g, &colors, &data)) {
        return false;
    }
    write_reg(m, RV_DP_GUI_MASTER_CNTL, g, ~0u, true);
    for (unsigned i = 0; i < RV_ARRAY_SIZE(setup); i++) {
        if (!(g & setup[i].flag)) {
            continue;
        }
        if (k >= n) {
            return false;
        }
        write_reg(m, setup[i].reg, d[k++], ~0u, true);
    }
    if (colors + data + !!(g & RV_GMC_BRUSH_FLAG) > n - k) {
        return false;
    }
    for (unsigned i = 0; i < colors; i++) {
        write_reg(m, colors_fg_bg[RV_ARRAY_SIZE(colors_fg_bg) - colors + i],
                  d[k++], ~0u, true);
    }
    for (unsigned i = 0; i < data; i++) {
        write_reg(m, RV_BRUSH_DATA0 + RV_DWORD_BYTES * i, d[k++], ~0u, true);
    }
    if (g & RV_GMC_BRUSH_FLAG) {
        write_reg(m, RV_BRUSH_Y_X, d[k++], ~0u, true);
    }
    if ((n - k) % RV_BLT_RECT_DWORDS) {
        return false;
    }
    for (; k < n && !m->fault; k += RV_BLT_RECT_DWORDS) {
        write_reg(m, RV_SRC_X_Y, d[k], ~0u, true);
        write_reg(m, RV_DST_X_Y, d[k + 1], ~0u, true);
        write_reg(m, RV_DST_WIDTH_HEIGHT, d[k + 2], ~0u, true);
    }
    return true;
}

static bool indx_buffer(RVModel *m, const uint32_t *d, unsigned n)
{
    uint32_t dest = (d[0] & RV_INDX_BUFFER_DEST_MASK) * RV_DWORD_BYTES;
    unsigned skip = (d[0] >> RV_INDX_BUFFER_SKIP_SHIFT) &
                    RV_INDX_BUFFER_SKIP_MASK;
    uint32_t size = d[2] & RV_INDX_BUFFER_SIZE_MASK;
    bool one = d[0] & RV_INDX_BUFFER_ONE_REG_WR;

    if (n != RV_INDX_BUFFER_DWORDS ||
        (d[0] & ~(RV_INDX_BUFFER_ONE_REG_WR | RV_INDX_BUFFER_DEST_MASK |
                  (RV_INDX_BUFFER_SKIP_MASK << RV_INDX_BUFFER_SKIP_SHIFT))) ||
        (d[1] & (RV_DWORD_BYTES - 1)) || (d[2] & ~RV_INDX_BUFFER_SIZE_MASK)) {
        return false;
    }
    for (uint32_t i = 0; i < size && !m->fault; i++) {
        uint32_t v;

        if (!mc_read32(m, d[1] + (uint64_t)RV_DWORD_BYTES * i, &v)) {
            return false;
        }
        if (i < skip) {
            continue;
        }
        write_reg(m, dest, v, ~0u, true);
        if (!one) {
            dest += RV_DWORD_BYTES;
        }
    }
    return true;
}

static void packet3(RVModel *m, unsigned op, const uint32_t *d, unsigned n)
{
    switch (op) {
    case RV_PACKET3_NOP:
        return;
    case RV_PACKET3_BITBLT_MULTI:
        if (!bitblt_multi(m, d, n)) {
            m->fault = true;
        }
        return;
    case RV_INDX_BUFFER:
        if (!indx_buffer(m, d, n)) {
            m->fault = true;
        }
        return;
    default:
        if (rv_draw_packet(m, op, d, n)) {
            m->fault = true;
        }
        return;
    }
}

static void cp_payload(RVModel *m, RVStream *s, uint32_t v)
{
    if (s->pkt3_count) {
        s->pkt3[s->pkt3_index++] = v;
        if (--s->left == 0) {
            packet3(m, s->pkt3_op, s->pkt3, s->pkt3_count);
            s->pkt3_count = 0;
        }
        return;
    }
    write_reg(m, s->reg, v, ~0u, true);
    if (!s->one) {
        s->reg += RV_DWORD_BYTES;
    }
    s->left--;
}

static void cp_word(RVModel *m, RVStream *s, uint32_t v)
{
    unsigned type = v >> RV_CP_PACKET_TYPE_SHIFT;
    unsigned count = ((v >> RV_CP_PACKET_COUNT_SHIFT) &
                      RV_CP_PACKET_COUNT_MASK) + 1;
    unsigned op = (v >> RV_CP_PACKET3_OPCODE_SHIFT) &
                  RV_CP_PACKET3_OPCODE_MASK;

    if (s->left) {
        cp_payload(m, s, v);
        return;
    }
    if (m->pending_index_draw && type == RV_CP_PACKET3 &&
        op != RV_INDX_BUFFER) {
        m->fault = true;
        return;
    }
    switch (type) {
    case RV_CP_PACKET2:
        return;
    case RV_CP_PACKET3:
        if (count > RV_PACKET3_MAX_DWORDS ||
            (v & RV_CP_PACKET3_RESERVED_MASK) || !known_opcode(op)) {
            m->fault = true;
            return;
        }
        s->pkt3_count = count;
        s->left = count;
        s->pkt3_index = 0;
        s->pkt3_op = op;
        return;
    case RV_CP_PACKET0:
        s->left = count;
        s->reg = (v & RV_CP_PACKET0_REG_MASK) * RV_DWORD_BYTES;
        s->one = (v & RV_CP_PACKET0_ONE_REG_WR) != 0;
        if (s->reg >= RV_MMIO_BYTES ||
            (!s->one && s->left > (RV_MMIO_BYTES - s->reg) / RV_DWORD_BYTES)) {
            m->fault = true;
            s->left = 0;
        }
        return;
    default:
        m->fault = true;
        return;
    }
}

static void ring(RVModel *m)
{
    unsigned exp = R(m, RV_CP_RB_CNTL) & RV_RB_BUFSZ_MASK;
    uint32_t words, mask, rp, wp;
    uint64_t base = R(m, RV_CP_RB_BASE);

    if (!primary_bm(m)) {
        return;
    }
    if (exp > RV_RB_BUFSZ_MAX) {
        m->fault = true;
        return;
    }
    words = 2u << exp;
    mask = words - 1;
    rp = R(m, RV_CP_RB_RPTR) & mask;
    wp = R(m, RV_CP_RB_WPTR);
    if (wp >= words) {
        m->fault = true;
        return;
    }
    if (rp == wp) {
        return;
    }
    while (rp != wp && !m->fault) {
        uint32_t w;

        if (!mc_read32(m, base + (uint64_t)RV_DWORD_BYTES * rp, &w)) {
            m->fault = true;
            break;
        }
        rp = (rp + 1) & mask;
        R(m, RV_CP_RB_RPTR) = rp;
        cp_word(m, &m->ring, w);
    }
    if (!(R(m, RV_CP_RB_CNTL) & RV_RB_NO_UPDATE) &&
        !mc_write32(m, R(m, RV_CP_RB_RPTR_ADDR) & ~(RV_DWORD_BYTES - 1),
                    R(m, RV_CP_RB_RPTR))) {
        m->fault = true;
    }
}

static void indirect(RVModel *m)
{
    uint64_t base = R(m, RV_CP_IB_BASE);
    uint32_t n = R(m, RV_CP_IB_BUFSZ) & RV_IB_BUFSZ_MASK;

    if (m->in_ib || !indirect_bm(m)) {
        m->fault = true;
        return;
    }
    memset(&m->ib, 0, sizeof(m->ib));
    m->in_ib = true;
    for (uint32_t i = 0; i < n && !m->fault; i++) {
        uint32_t w;

        if (!mc_read32(m, base + (uint64_t)RV_DWORD_BYTES * i, &w)) {
            m->fault = true;
            break;
        }
        cp_word(m, &m->ib, w);
    }
    if (m->ib.left) {
        m->fault = true;
    }
    m->in_ib = false;
}

static bool mm_target(RVModel *m, uint32_t *reg, uint64_t *vram)
{
    uint32_t index = R(m, RV_MM_INDEX);

    if (index & RV_MM_APER) {
        *vram = index & ~RV_MM_APER;
        return *vram <= m->vram_size - RV_DWORD_BYTES;
    }
    *reg = index & (RV_MMIO_BYTES - RV_DWORD_BYTES);
    *vram = UINT64_MAX;
    return *reg != RV_MM_INDEX && *reg != RV_MM_DATA;
}

static uint32_t gpio_read(const RVModel *m, uint32_t r)
{
    uint32_t v = R(m, r);

    for (unsigned i = 0; i < RV_GPIO_LINES; i++) {
        bool low = (v & (RV_GPIO_EN_0 << i)) && !(v & (RV_GPIO_A_0 << i));

        v = low ? v & ~(RV_GPIO_Y_0 << i) : v | (RV_GPIO_Y_0 << i);
    }
    return v;
}

static uint32_t gb_pipe_select(const RVModel *m)
{
    return ((m->die->gb_pipes - 1u) << RV_GB_PIPE_COUNT_SHIFT) |
           (((1u << m->die->gb_pipes) - 1u) << RV_GB_PIPE_MASK_SHIFT);
}

static uint32_t read_reg(RVModel *m, uint32_t r)
{
    uint32_t reg, a;
    uint64_t vram;

    if (rv_pcie_board(m) && r == RV_PCIE_DATA) {
        return m->pcie[R(m, RV_PCIE_INDEX) & pcie_index_mask(m)];
    }
    if (m->die->mc == RV_MC_R520 && r == RV_MC_IND_DATA) {
        a = R(m, RV_MC_IND_INDEX) & RV_MC_IND_ADDR_MASK;
        return a == RV_R520_MC_STATUS ? RV_R520_MC_STATUS_IDLE :
               m->mc_ind[a];
    }
    if (m->die->mc == RV_MC_R300 && r == RV_MC_STATUS) {
        return RV_MC_IDLE;
    }
    if (m->die->gen != RV_GEN_R300 && r == RV_GB_PIPE_SELECT) {
        return gb_pipe_select(m);
    }
    if (m->die->gen == RV_GEN_R500 && r == RV_GB_PIPE_SELECT2) {
        return (1u << m->die->z_pipes) - 1u;
    }
    switch (r) {
    case RV_RBBM_STATUS:
        return m->fault ? RV_RBBM_ACTIVE : RV_RBBM_FIFOCNT;
    case RV_MM_DATA:
        if (!mm_target(m, &reg, &vram)) {
            return 0;
        }
        if (vram != UINT64_MAX) {
            return rv_ld(m->vram + vram, RV_DWORD_BYTES);
        }
        return read_reg(m, reg);
    case RV_CLOCK_CNTL_DATA:
        return m->pll[R(m, RV_CLOCK_CNTL_INDEX) & RV_PLL_INDEX_MASK];
    case RV_CP_ME_RAM_DATAH:
        return m->me_ram[R(m, RV_CP_ME_RAM_RADDR) % RV_ME_RAM_ENTRIES][0];
    case RV_CP_ME_RAM_DATAL:
        return m->me_ram[R(m, RV_CP_ME_RAM_RADDR) % RV_ME_RAM_ENTRIES][1];
    case RV_DAC_CNTL:
        return R(m, r) & ~RV_DAC_CMP_OUTPUT;
    case RV_GPIO_VGA_DDC:
    case RV_GPIO_DVI_DDC:
    case RV_GPIO_MONID:
    case RV_GPIO_CRT2_DDC:
        return gpio_read(m, r);
    default:
        return R(m, r);
    }
}

static void merge(uint32_t *p, uint32_t v, uint32_t mask)
{
    *p = (*p & ~mask) | (v & mask);
}

static bool read_only(const RVModel *m, uint32_t r)
{
    switch (r) {
    case RV_RBBM_STATUS:
    case RV_MEMSIZE:
    case RV_APER_SIZE:
    case RV_CP_RB_RPTR:
    case RV_CP_STAT:
        return true;
    case RV_MC_STATUS:
        return m->die->mc == RV_MC_R300;
    case RV_GB_PIPE_SELECT:
        return m->die->gen != RV_GEN_R300;
    case RV_GB_PIPE_SELECT2:
        return m->die->gen == RV_GEN_R500;
    default:
        return false;
    }
}

static bool indirect_write(RVModel *m, uint32_t r, uint32_t v, uint32_t mask,
                           bool from_cp)
{
    uint32_t reg, index;
    uint64_t vram;

    if (rv_pcie_board(m) && r == RV_PCIE_DATA) {
        merge(&m->pcie[R(m, RV_PCIE_INDEX) & pcie_index_mask(m)], v, mask);
        return true;
    }
    if (m->die->mc == RV_MC_R520 && r == RV_MC_IND_DATA) {
        index = R(m, RV_MC_IND_INDEX);
        if ((index & RV_MC_IND_WR_EN) &&
            (index & RV_MC_IND_ADDR_MASK) != RV_R520_MC_STATUS) {
            merge(&m->mc_ind[index & RV_MC_IND_ADDR_MASK], v, mask);
        }
        if ((index & RV_MC_IND_ADDR_MASK) == RV_R520_MC_FB_LOCATION) {
            m->mc_ind[RV_R520_MC_FB_LOCATION] =
                fb_hardwired(m, m->mc_ind[RV_R520_MC_FB_LOCATION]);
        }
        return true;
    }
    if (rv_pcie_board(m) && r == RV_MSI_REARM_EN) {
        if (v & mask & RV_MSI_REARM) {
            m->host.msi_rearm(m->host.opaque);
        }
        return true;
    }
    switch (r) {
    case RV_MM_DATA:
        if (from_cp || !mm_target(m, &reg, &vram)) {
            m->fault = true;
        } else if (vram != UINT64_MAX) {
            uint32_t old = rv_ld(m->vram + vram, RV_DWORD_BYTES);

            merge(&old, v, mask);
            rv_st(m->vram + vram, RV_DWORD_BYTES, old);
            m->vram_dirty = true;
        } else {
            write_reg(m, reg, v, mask, false);
        }
        return true;
    case RV_CLOCK_CNTL_DATA:
        if (R(m, RV_CLOCK_CNTL_INDEX) & RV_PLL_WR_EN) {
            merge(&m->pll[R(m, RV_CLOCK_CNTL_INDEX) & RV_PLL_INDEX_MASK],
                  v, mask);
        }
        return true;
    case RV_GEN_INT_STATUS:
        R(m, r) &= ~(v & mask & ~RV_SW_INT_FIRE);
        if (v & mask & RV_SW_INT_FIRE) {
            R(m, r) |= RV_SW_INT_TEST;
        }
        irq_update(m);
        return true;
    case RV_CP_ME_RAM_DATAH:
        merge(&m->me_ram[R(m, RV_CP_ME_RAM_ADDR) % RV_ME_RAM_ENTRIES][0],
              v, mask);
        return true;
    case RV_CP_ME_RAM_DATAL:
        merge(&m->me_ram[R(m, RV_CP_ME_RAM_ADDR) % RV_ME_RAM_ENTRIES][1],
              v, mask);
        R(m, RV_CP_ME_RAM_ADDR) =
            (R(m, RV_CP_ME_RAM_ADDR) + 1) % RV_ME_RAM_ENTRIES;
        return true;
    default:
        return false;
    }
}

static void scratch_written(RVModel *m, uint32_t r, uint32_t v, bool from_cp)
{
    unsigned i = (r - RV_GUI_SCRATCH_REG0) / RV_DWORD_BYTES;
    uint64_t at = R(m, RV_SCRATCH_ADDR) + (uint64_t)RV_DWORD_BYTES * i;

    if (from_cp && (R(m, RV_SCRATCH_UMSK) & (1u << i)) &&
        !mc_write32(m, at, v)) {
        m->fault = true;
    }
}

static void us_vector_index(RVModel *m, uint32_t v)
{
    bool constant = v & RV_US_VECTOR_INDEX_TYPE_CONST;
    uint32_t index = v & RV_US_VECTOR_INDEX_MASK;

    if (m->die->gen != RV_GEN_R500 ||
        (v & ~(RV_US_VECTOR_INDEX_MASK | RV_US_VECTOR_INDEX_TYPE_CONST)) ||
        (constant && index >= RV_US_CONSTANTS)) {
        m->fault = true;
        return;
    }
    m->us_upload_const = constant;
    m->us_word = index * (constant ? RV_VEC4_DWORDS : RV_US_INSTRUCTION_DWORDS);
}

static void us_vector_data(RVModel *m, uint32_t v)
{
    uint32_t limit = m->us_upload_const ?
                     RV_US_CONSTANTS * RV_VEC4_DWORDS :
                     RV_US_INSTRUCTIONS * RV_US_INSTRUCTION_DWORDS;

    if (m->die->gen != RV_GEN_R500 || m->us_word >= limit) {
        m->fault = true;
        return;
    }
    if (m->us_upload_const) {
        m->us_const[m->us_word / RV_VEC4_DWORDS]
                   [m->us_word % RV_VEC4_DWORDS] = v;
    } else {
        m->us[m->us_word / RV_US_INSTRUCTION_DWORDS]
             [m->us_word % RV_US_INSTRUCTION_DWORDS] = v;
    }
    m->us_word++;
}

static void pvs_data(RVModel *m, uint32_t v)
{
    if (m->pvs_word >= RV_PVS_VECTORS * RV_VEC4_DWORDS) {
        m->fault = true;
        return;
    }
    m->pvs[m->pvs_word / RV_VEC4_DWORDS][m->pvs_word % RV_VEC4_DWORDS] = v;
    m->pvs_word++;
}

static void soft_reset(RVModel *m, uint32_t v)
{
    if (v & RV_SOFT_RESET_CP) {
        memset(&m->ring, 0, sizeof(m->ring));
        memset(&m->ib, 0, sizeof(m->ib));
        m->pending_index_draw = 0;
        m->index_count = 0;
        R(m, RV_CP_RB_RPTR) = 0;
        R(m, RV_CP_RB_WPTR) = 0;
    }
    if (v) {
        m->fault = false;
    }
}

static void zpass(RVModel *m, uint32_t v)
{
    uint32_t dest = m->die->gen == RV_GEN_R500 ? RV530_FG_ZBREG_DEST :
                    RV_SU_REG_DEST;

    if ((v & (RV_DWORD_BYTES - 1)) || R(m, dest) != RV_ZPASS_PIPE0 ||
        !mc_write32(m, v, R(m, RV_ZB_ZPASS_DATA))) {
        m->fault = true;
    }
}

static void write_reg(RVModel *m, uint32_t r, uint32_t v, uint32_t mask,
                      bool from_cp)
{
    uint32_t nv;

    if (r >= RV_MMIO_BYTES || (r & (RV_DWORD_BYTES - 1))) {
        m->fault = true;
        return;
    }
    if (r >= RV_CP_CSQ_APER_PRIMARY && r < RV_CP_CSQ_APER_INDIRECT) {
        if (from_cp || !primary_pio(m)) {
            m->fault = true;
            return;
        }
        cp_word(m, &m->ring, v);
        return;
    }
    if (read_only(m, r) || indirect_write(m, r, v, mask, from_cp)) {
        return;
    }
    if (from_cp && m->pending_index_draw && r != RV_VAP_PORT_IDX0) {
        m->fault = true;
        return;
    }
    merge(&R(m, r), v, mask);
    nv = R(m, r);
    if (r >= RV_GUI_SCRATCH_REG0 &&
        r < RV_GUI_SCRATCH_REG0 + RV_DWORD_BYTES * RV_SCRATCH_REGS) {
        scratch_written(m, r, nv, from_cp);
        return;
    }
    switch (r) {
    case RV_DP_GUI_MASTER_CNTL:
        rv_gui_master_cntl(m);
        break;
    case RV_SRC_X_Y:
    case RV_DST_X_Y:
        R(m, r == RV_SRC_X_Y ? RV_SRC_Y_X : RV_DST_Y_X) =
            swap_halves(nv);
        break;
    case RV_DST_HEIGHT_WIDTH:
    case RV_DST_WIDTH_HEIGHT:
        if (r == RV_DST_WIDTH_HEIGHT) {
            nv = swap_halves(nv);
        }
        if (!rv_gui_blit(m, nv & RV_2D_SIZE_MASK,
                         (nv >> RV_2D_HI_SHIFT) & RV_2D_SIZE_MASK)) {
            m->fault = true;
        }
        break;
    case RV_VAP_PORT_IDX0:
        if (rv_draw_index_port(m, nv)) {
            m->fault = true;
        }
        break;
    case RV_CP_RB_WPTR:
    case RV_CP_CSQ_CNTL:
        if (!from_cp) {
            ring(m);
        }
        break;
    case RV_CP_IB_BUFSZ:
        if (from_cp) {
            indirect(m);
        }
        break;
    case RV_CP_RB_RPTR_WR:
        if (R(m, RV_CP_RB_CNTL) & RV_RB_RPTR_WR_ENA) {
            R(m, RV_CP_RB_RPTR) = nv;
        }
        break;
    case RV_GEN_INT_CNTL:
        irq_update(m);
        break;
    case RV_SOFT_RESET:
        soft_reset(m, nv);
        break;
    case RV_PVS_INDEX:
        if (nv >= RV_PVS_VECTORS) {
            m->fault = true;
            m->pvs_word = RV_PVS_VECTORS * RV_VEC4_DWORDS;
        } else {
            m->pvs_word = nv * RV_VEC4_DWORDS;
        }
        break;
    case RV_PVS_DATA:
        pvs_data(m, nv);
        break;
    case RV_US_VECTOR_INDEX:
        us_vector_index(m, nv);
        break;
    case RV_US_VECTOR_DATA:
        us_vector_data(m, nv);
        break;
    case RV_ZB_ZPASS_ADDR:
        zpass(m, nv);
        break;
    case RV_RB3D_CACHE:
    case RV_ZB_ZCACHE:
    case RV_RB2D_DSTCACHE_CTLSTAT:
    case RV_DSTCACHE_CTLSTAT:
        R(m, r) = 0;
        break;
    default:
        break;
    }
}

void rv_write(RVModel *m, uint32_t addr, uint32_t value, unsigned size)
{
    unsigned shift = (addr & (RV_DWORD_BYTES - 1)) * RV_BYTE_BITS;

    write_reg(m, addr & ~(RV_DWORD_BYTES - 1), value << shift,
              lane_mask(size) << shift, false);
}

uint32_t rv_read(RVModel *m, uint32_t addr, unsigned size)
{
    unsigned shift = (addr & (RV_DWORD_BYTES - 1)) * RV_BYTE_BITS;

    if (addr >= RV_MMIO_BYTES) {
        return 0;
    }
    return (read_reg(m, addr & ~(RV_DWORD_BYTES - 1)) >> shift) &
           lane_mask(size);
}
