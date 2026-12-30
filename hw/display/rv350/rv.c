/* SPDX-License-Identifier: MIT */
#include "rv.h"
#include "regs3d.h"
#include "draw.h"
#include <string.h>

#define R(m, r) ((m)->regs[(r) / RV_DWORD_BYTES])
#define RV_R300_MEM_CHANNEL_BITS 64u
#define RV_R520_MEM_CHANNEL_BITS 32u
#define RV_MC_ADDRESS_BITS 32u
#define RV_RB_BUFSZ_MAX (RV_MC_ADDRESS_BITS - 3u)
#define RV_BYTE_BITS 8u

#define RV_2D_COORD_MASK 0x3fffu
#define RV_2D_Y_SHIFT 16
#define RV_PITCH_OFFSET_OFFSET_MASK 0x3fffffu
#define RV_PITCH_OFFSET_OFFSET_SHIFT 10
#define RV_PITCH_OFFSET_PITCH_SHIFT 22
#define RV_PITCH_OFFSET_PITCH_MASK 0xffu
#define RV_PITCH_OFFSET_PITCH_UNIT_SHIFT 6
#define RV_PITCH_OFFSET_TILE_SHIFT 30
#define RV_GMC_PITCH_OFFSET_CNTL 3u
#define RV_GMC_CLIPPING 0xcu
#define RV_GMC_DST_DATATYPE_SHIFT 8
#define RV_GMC_DST_DATATYPE_MASK 0xfu
#define RV_GMC_DST_8BPP 2u
#define RV_GMC_DST_32BPP 6u
#define RV_GMC_ROP3_SHIFT 16
#define RV_GMC_ROP3_MASK 0xffu
#define RV_GMC_3D_FCN_EN (1u << 27)
#define RV_GMC_CLR_CMP_CNTL_DIS (1u << 28)
#define RV_GMC_WR_MSK_DIS (1u << 30)
#define RV_DST_X_LEFT_TO_RIGHT_TOP_TO_BOTTOM 3u
#define RV_ROP3_TERMS 8u
#define RV_ROP3_P (1u << 2)
#define RV_ROP3_S (1u << 1)
#define RV_ROP3_D (1u << 0)

static uint32_t ld(const uint8_t *p, unsigned n)
{
    uint32_t v = 0;

    for (unsigned i = 0; i < n; i++) {
        v |= (uint32_t)p[i] << (RV_BYTE_BITS * i);
    }
    return v;
}

static void st(uint8_t *p, unsigned n, uint32_t v)
{
    for (unsigned i = 0; i < n; i++) {
        p[i] = (uint8_t)(v >> (RV_BYTE_BITS * i));
    }
}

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

static bool rop_uses_source(uint32_t r)
{
    for (unsigned i = 0; i < RV_ROP3_TERMS; i++) {
        if (!(i & RV_ROP3_S) &&
            !!(r & (1u << i)) != !!(r & (1u << (i | RV_ROP3_S)))) {
            return true;
        }
    }
    return false;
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
    R(m, RV_DP_CNTL) = RV_DST_X_LEFT_TO_RIGHT_TOP_TO_BOTTOM;
}

bool rv_irq_level(const RVModel *m)
{
    return (R(m, RV_GEN_INT_STATUS) & R(m, RV_GEN_INT_CNTL)) != 0;
}

static void irq_update(RVModel *m)
{
    m->host.irq(m->host.opaque, rv_irq_level(m));
}

static bool pcie_board(const RVModel *m)
{
    return m->board->bus == RV_BUS_PCIE;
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

static uint32_t fb_location(const RVModel *m)
{
    return m->die->mc == RV_MC_R520 ? m->mc_ind[RV_R520_MC_FB_LOCATION] :
           R(m, RV_MC_FB_LOCATION);
}

static uint64_t fb_start(const RVModel *m)
{
    return (uint64_t)(fb_location(m) & RV_MC_LOCATION_MASK) <<
           RV_MC_LOCATION_SHIFT;
}

static uint64_t fb_end(const RVModel *m)
{
    return ((uint64_t)(fb_location(m) >> RV_MC_LOCATION_SHIFT) <<
            RV_MC_LOCATION_SHIFT) | RV_MC_LOCATION_MASK;
}

static bool sys_access(RVModel *m, uint64_t bus, void *buf, size_t len,
                       bool write)
{
    if (!pcie_board(m) && (R(m, RV_BUS_CNTL) & RV_BUS_MASTER_DIS)) {
        return false;
    }
    if (write) {
        return m->host.dma_write(m->host.opaque, bus, buf, len);
    }
    return m->host.dma_read(m->host.opaque, bus, buf, len);
}

static bool vram_access(RVModel *m, uint64_t mc, uint8_t *buf, size_t len,
                        bool write)
{
    uint64_t off = mc - fb_start(m);

    if (mc < fb_start(m) || mc > fb_end(m) || off >= m->vram_size ||
        len > m->vram_size - off) {
        return false;
    }
    if (write) {
        memcpy(m->vram + off, buf, len);
        m->vram_dirty = true;
    } else {
        memcpy(buf, m->vram + off, len);
    }
    return true;
}

static uint64_t page_offset(uint64_t mc)
{
    return mc & (RV_GPU_PAGE_SIZE - 1);
}

static bool pci_gart_translate(RVModel *m, uint64_t mc, uint64_t *bus)
{
    uint64_t lo = R(m, RV_AIC_LO_ADDR);
    uint64_t hi = R(m, RV_AIC_HI_ADDR);
    uint64_t entry;
    uint8_t e[RV_PCIGART_ENTRY_BYTES];

    if (!(R(m, RV_AIC_CNTL) & RV_PCIGART_TRANSLATE_EN) || mc < lo ||
        mc > hi) {
        return false;
    }
    entry = R(m, RV_AIC_PT_BASE) +
            ((mc - lo) >> RV_GPU_PAGE_SHIFT) * RV_PCIGART_ENTRY_BYTES;
    if (!sys_access(m, entry, e, sizeof(e), false)) {
        return false;
    }
    *bus = (ld(e, sizeof(e)) & ~(uint64_t)(RV_GPU_PAGE_SIZE - 1)) |
           page_offset(mc);
    return true;
}

static bool pcie_gart_translate(RVModel *m, uint64_t mc, bool write,
                                uint64_t *bus)
{
    uint32_t cntl = m->pcie[RV_PCIE_TX_GART_CNTL];
    uint64_t start = ((uint64_t)m->pcie[RV_PCIE_TX_GART_START_HI] << 32) |
                     m->pcie[RV_PCIE_TX_GART_START_LO];
    uint64_t end = ((uint64_t)m->pcie[RV_PCIE_TX_GART_END_HI] << 32) |
                   m->pcie[RV_PCIE_TX_GART_END_LO] | (RV_GPU_PAGE_SIZE - 1);
    uint64_t entry;
    uint8_t b[RV_PCIGART_ENTRY_BYTES];
    uint32_t e;

    if (!(cntl & RV_PCIE_TX_GART_EN) || mc < start || mc > end) {
        return false;
    }
    entry = m->pcie[RV_PCIE_TX_GART_BASE] +
            ((mc - start) >> RV_GPU_PAGE_SHIFT) * RV_PCIGART_ENTRY_BYTES;
    if (!vram_access(m, entry, b, sizeof(b), false)) {
        return false;
    }
    e = ld(b, sizeof(b));
    if ((cntl & RV_PCIE_TX_GART_CHK_RW_VALID_EN) &&
        !(e & (write ? RV_PTE_WRITEABLE : RV_PTE_READABLE))) {
        return false;
    }
    *bus = ((uint64_t)(e >> RV_PTE_ADDR_HI_SHIFT) << 32) |
           ((uint64_t)(e & RV_PTE_ADDR_LO_MASK) << RV_PTE_ADDR_SHIFT) |
           page_offset(mc);
    return true;
}

static bool gart_translate(RVModel *m, uint64_t mc, bool write,
                           uint64_t *bus)
{
    if (pcie_board(m)) {
        return pcie_gart_translate(m, mc, write, bus);
    }
    return pci_gart_translate(m, mc, bus);
}

static bool mc_access(RVModel *m, uint64_t mc, uint8_t *buf, size_t len,
                      bool write)
{
    while (len) {
        size_t n = RV_GPU_PAGE_SIZE - page_offset(mc);
        uint64_t bus;

        if (n > len) {
            n = len;
        }
        if (mc >= fb_start(m) && mc <= fb_end(m)) {
            if (!vram_access(m, mc, buf, n, write)) {
                return false;
            }
        } else if (!gart_translate(m, mc, write, &bus) ||
                   !sys_access(m, bus, buf, n, write)) {
            return false;
        }
        mc += n;
        buf += n;
        len -= n;
    }
    return true;
}

static bool mc_read32(RVModel *m, uint64_t mc, uint32_t *v)
{
    uint8_t b[RV_DWORD_BYTES];

    if (!mc_access(m, mc, b, sizeof(b), false)) {
        return false;
    }
    *v = ld(b, sizeof(b));
    return true;
}

static bool mc_write32(RVModel *m, uint64_t mc, uint32_t v)
{
    uint8_t b[RV_DWORD_BYTES];

    st(b, sizeof(b), v);
    return mc_access(m, mc, b, sizeof(b), true);
}

static bool address(RVModel *m, uint32_t po, uint32_t xy, unsigned bpp,
                    unsigned x, unsigned y, uint64_t *addr)
{
    uint32_t base = (po & RV_PITCH_OFFSET_OFFSET_MASK) <<
                    RV_PITCH_OFFSET_OFFSET_SHIFT;
    unsigned pitch = ((po >> RV_PITCH_OFFSET_PITCH_SHIFT) &
                      RV_PITCH_OFFSET_PITCH_MASK) <<
                     RV_PITCH_OFFSET_PITCH_UNIT_SHIFT;
    uint64_t fb = fb_start(m);
    uint64_t xx = (xy & RV_2D_COORD_MASK) + x;
    uint64_t yy = ((xy >> RV_2D_Y_SHIFT) & RV_2D_COORD_MASK) + y;

    if ((po >> RV_PITCH_OFFSET_TILE_SHIFT) || !pitch || base < fb) {
        return false;
    }
    if ((xx + 1) * bpp > pitch) {
        return false;
    }
    *addr = (uint64_t)(base - fb) + yy * pitch + xx * bpp;
    return *addr <= m->vram_size && bpp <= m->vram_size - *addr;
}

static unsigned blit_bpp(uint32_t g)
{
    switch ((g >> RV_GMC_DST_DATATYPE_SHIFT) & RV_GMC_DST_DATATYPE_MASK) {
    case RV_GMC_DST_32BPP:
        return 4;
    case RV_GMC_DST_8BPP:
        return 1;
    default:
        return 0;
    }
}

static void blit(RVModel *m, uint32_t hw)
{
    uint32_t g = R(m, RV_DP_GUI_MASTER_CNTL);
    uint32_t code = (g >> RV_GMC_ROP3_SHIFT) & RV_GMC_ROP3_MASK;
    unsigned bpp = blit_bpp(g);
    unsigned w = hw & RV_2D_COORD_MASK;
    unsigned h = (hw >> RV_2D_Y_SHIFT) & RV_2D_COORD_MASK;
    uint32_t dp = R(m, RV_DST_PITCH_OFFSET), sp = R(m, RV_SRC_PITCH_OFFSET);
    uint32_t dx = R(m, RV_DST_Y_X), sx = R(m, RV_SRC_Y_X);
    uint32_t cm = R(m, RV_CLR_CMP_CNTL);
    uint32_t p = R(m, RV_DP_BRUSH_FRGD_CLR), mask = R(m, RV_DP_WRITE_MASK);
    bool cmp = !(g & RV_GMC_CLR_CMP_CNTL_DIS);
    bool src = cmp || rop_uses_source(code);
    uint64_t a, b;

    if (!w || !h) {
        return;
    }
    if (!bpp || (g & RV_GMC_PITCH_OFFSET_CNTL) != RV_GMC_PITCH_OFFSET_CNTL ||
        (g & RV_GMC_CLIPPING) ||
        (R(m, RV_DP_CNTL) & RV_DST_X_LEFT_TO_RIGHT_TOP_TO_BOTTOM) !=
        RV_DST_X_LEFT_TO_RIGHT_TOP_TO_BOTTOM ||
        (g & RV_GMC_3D_FCN_EN) || (uint64_t)w * h > m->vram_size / bpp) {
        m->fault = true;
        return;
    }
    if (cmp && (bpp != 4 || (cm != RV_CMP_SKIP_EQ && cm != RV_CMP_SKIP_NEQ))) {
        m->fault = true;
        return;
    }
    if (!address(m, dp, dx, bpp, w - 1, h - 1, &a) ||
        (src && !address(m, sp, sx, bpp, w - 1, h - 1, &b))) {
        m->fault = true;
        return;
    }
    if (g & RV_GMC_WR_MSK_DIS) {
        mask = ~0u;
    }
    m->vram_dirty = true;
    for (unsigned y = 0; y < h; y++) {
        for (unsigned x = 0; x < w; x++) {
            uint32_t s = 0, d;

            address(m, dp, dx, bpp, x, y, &a);
            d = ld(m->vram + a, bpp);
            if (src) {
                address(m, sp, sx, bpp, x, y, &b);
                s = ld(m->vram + b, bpp);
            }
            if (cmp) {
                bool eq = ((s ^ R(m, RV_CLR_CMP_CLR_SRC)) &
                           R(m, RV_CLR_CMP_MASK)) == 0;
                if (eq == (cm == RV_CMP_SKIP_EQ)) {
                    continue;
                }
            }
            st(m->vram + a, bpp, (rop(s, d, p, code) & mask) | (d & ~mask));
        }
    }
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

static bool draw_opcode(unsigned op)
{
    return op == RV_3D_LOAD_VBPNTR || op == RV_3D_DRAW_VBUF_2 ||
           op == RV_3D_DRAW_INDX_2 || op == RV_INDX_BUFFER;
}

static void write_reg(RVModel *m, uint32_t r, uint32_t v, uint32_t mask,
                      bool from_cp);

static void cp_payload(RVModel *m, RVStream *s, uint32_t v)
{
    if (s->pkt3_count) {
        s->pkt3[s->pkt3_index++] = v;
        if (--s->left == 0) {
            m->vram_dirty = true;
            if (rv_draw_packet(m, s->pkt3_op, s->pkt3, s->pkt3_count)) {
                m->fault = true;
            }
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
    if (m->pending_index_draw &&
        (type != RV_CP_PACKET3 || op != RV_INDX_BUFFER)) {
        m->fault = true;
        return;
    }
    switch (type) {
    case RV_CP_PACKET2:
        return;
    case RV_CP_PACKET3:
        if (count > RV_PACKET3_MAX_DWORDS ||
            (v & RV_CP_PACKET3_RESERVED_MASK) || !draw_opcode(op)) {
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

    if (pcie_board(m) && r == RV_PCIE_DATA) {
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
            return ld(m->vram + vram, RV_DWORD_BYTES);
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

    if (pcie_board(m) && r == RV_PCIE_DATA) {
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
    if (pcie_board(m) && r == RV_MSI_REARM_EN) {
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
            uint32_t old = ld(m->vram + vram, RV_DWORD_BYTES);

            merge(&old, v, mask);
            st(m->vram + vram, RV_DWORD_BYTES, old);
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
    merge(&R(m, r), v, mask);
    nv = R(m, r);
    if (r >= RV_GUI_SCRATCH_REG0 &&
        r < RV_GUI_SCRATCH_REG0 + RV_DWORD_BYTES * RV_SCRATCH_REGS) {
        scratch_written(m, r, nv, from_cp);
        return;
    }
    switch (r) {
    case RV_DST_HEIGHT_WIDTH:
        blit(m, nv);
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
