/* SPDX-License-Identifier: MIT */
#include "mc.h"
#include <string.h>

#define R(m, r) ((m)->regs[(r) / RV_DWORD_BYTES])
#define RV_MC_SPACE (UINT64_C(1) << RV_MC_ADDRESS_BITS)

typedef enum {
    RV_ROUTE_BUS,
    RV_ROUTE_DISCARD,
    RV_ROUTE_FAULT,
} RVRoute;

static uint64_t location_start(uint32_t loc)
{
    return (uint64_t)(loc & RV_MC_LOCATION_MASK) << RV_MC_LOCATION_SHIFT;
}

static uint64_t location_top(uint32_t loc)
{
    return ((uint64_t)(loc >> RV_MC_LOCATION_SHIFT) << RV_MC_LOCATION_SHIFT) |
           RV_MC_LOCATION_MASK;
}

static bool in_location(uint32_t loc, uint64_t mc)
{
    return location_start(loc) <= location_top(loc) &&
           mc >= location_start(loc) && mc <= location_top(loc);
}

static uint32_t fb_location(const RVModel *m)
{
    return m->die->mc == RV_MC_R520 ? m->mc_ind[RV_R520_MC_FB_LOCATION] :
           R(m, RV_MC_FB_LOCATION);
}

static uint32_t agp_location(const RVModel *m)
{
    return m->die->mc == RV_MC_R520 ? m->mc_ind[RV_R520_MC_AGP_LOCATION] :
           R(m, RV_MC_AGP_LOCATION);
}

static uint64_t agp_base(const RVModel *m)
{
    if (m->die->mc == RV_MC_R520) {
        return m->mc_ind[RV_R520_AGP_BASE] |
               (uint64_t)(m->mc_ind[RV_R520_AGP_BASE_2] &
                          RV_R520_AGP_BASE_2_MASK) << 32;
    }
    return R(m, RV_AGP_BASE) |
           (uint64_t)(R(m, RV_AGP_BASE_2) & RV_R300_AGP_BASE_2_MASK) << 32;
}

static bool sys_access(RVModel *m, uint64_t bus, void *buf, size_t len,
                       bool write)
{
    if (!rv_pcie_board(m) && (R(m, RV_BUS_CNTL) & RV_BUS_MASTER_DIS)) {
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
    uint64_t off = mc - location_start(fb_location(m));

    if (!in_location(fb_location(m), mc) || off >= m->vram_size ||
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

static RVRoute pci_gart_route(RVModel *m, uint64_t mc, uint64_t *bus)
{
    uint64_t lo = R(m, RV_AIC_LO_ADDR);
    uint64_t hi = R(m, RV_AIC_HI_ADDR);
    uint64_t entry;
    uint8_t e[RV_PCIGART_ENTRY_BYTES];

    *bus = mc;
    if (!(R(m, RV_AIC_CNTL) & RV_PCIGART_TRANSLATE_EN) || mc < lo ||
        mc > hi) {
        return RV_ROUTE_BUS;
    }
    entry = R(m, RV_AIC_PT_BASE) +
            ((mc - lo) >> RV_GPU_PAGE_SHIFT) * RV_PCIGART_ENTRY_BYTES;
    if (!sys_access(m, entry, e, sizeof(e), false)) {
        return RV_ROUTE_FAULT;
    }
    *bus = (rv_ld(e, sizeof(e)) & ~(uint64_t)(RV_GPU_PAGE_SIZE - 1)) |
           page_offset(mc);
    return RV_ROUTE_BUS;
}

static uint64_t pcie_pair(const RVModel *m, unsigned lo, unsigned hi)
{
    return (uint64_t)(m->pcie[hi] & RV_PCIE_TX_GART_HI_MASK) << 32 |
           m->pcie[lo];
}

static RVRoute pcie_unmapped(const RVModel *m, uint64_t mc, uint64_t *bus)
{
    uint32_t cntl = m->pcie[RV_PCIE_TX_GART_CNTL];

    switch ((cntl >> RV_PCIE_TX_GART_UNMAPPED_SHIFT) &
            RV_PCIE_TX_GART_UNMAPPED_MASK) {
    case RV_GART_UNMAPPED_PASS_THRU:
        *bus = mc;
        return RV_ROUTE_BUS;
    case RV_GART_UNMAPPED_DISCARD:
        *bus = pcie_pair(m, RV_PCIE_TX_GART_DISCARD_RD_ADDR_LO,
                         RV_PCIE_TX_GART_DISCARD_RD_ADDR_HI) |
               page_offset(mc);
        return RV_ROUTE_DISCARD;
    default:
        return RV_ROUTE_FAULT;
    }
}

static RVRoute pcie_gart_route(RVModel *m, uint64_t mc, bool write,
                               uint64_t *bus)
{
    uint32_t cntl = m->pcie[RV_PCIE_TX_GART_CNTL];
    uint64_t start = pcie_pair(m, RV_PCIE_TX_GART_START_LO,
                               RV_PCIE_TX_GART_START_HI);
    uint64_t end = pcie_pair(m, RV_PCIE_TX_GART_END_LO,
                             RV_PCIE_TX_GART_END_HI) |
                   (RV_GPU_PAGE_SIZE - 1);
    uint64_t entry = m->pcie[RV_PCIE_TX_GART_BASE];
    uint8_t b[RV_PCIGART_ENTRY_BYTES];
    uint32_t e;

    if (!(cntl & RV_PCIE_TX_GART_EN)) {
        *bus = mc;
        return RV_ROUTE_BUS;
    }
    if (mc < start || mc > end) {
        return pcie_unmapped(m, mc, bus);
    }
    if (!(cntl & RV_PCIE_TX_GART_RDREQPATH_MC)) {
        entry += location_start(fb_location(m));
    }
    entry += ((mc - start) >> RV_GPU_PAGE_SHIFT) * RV_PCIGART_ENTRY_BYTES;
    if (!vram_access(m, entry, b, sizeof(b), false)) {
        return RV_ROUTE_FAULT;
    }
    e = rv_ld(b, sizeof(b));
    if ((cntl & RV_PCIE_TX_GART_CHK_RW_VALID_EN) &&
        !(e & (write ? RV_PTE_WRITEABLE : RV_PTE_READABLE))) {
        return RV_ROUTE_FAULT;
    }
    *bus = ((uint64_t)(e >> RV_PTE_ADDR_HI_SHIFT) << 32) |
           ((uint64_t)(e & RV_PTE_ADDR_LO_MASK) << RV_PTE_ADDR_SHIFT) |
           page_offset(mc);
    return RV_ROUTE_BUS;
}

static bool bus_access(RVModel *m, uint64_t mc, uint8_t *buf, size_t len,
                       bool write)
{
    uint64_t bus;
    RVRoute route;

    if (in_location(agp_location(m), mc)) {
        bus = mc - location_start(agp_location(m)) + agp_base(m);
        route = RV_ROUTE_BUS;
    } else if (rv_pcie_board(m)) {
        route = pcie_gart_route(m, mc, write, &bus);
    } else {
        route = pci_gart_route(m, mc, &bus);
    }
    switch (route) {
    case RV_ROUTE_BUS:
        return sys_access(m, bus, buf, len, write);
    case RV_ROUTE_DISCARD:
        return write || sys_access(m, bus, buf, len, false);
    default:
        return false;
    }
}

static bool mc_access(RVModel *m, uint64_t mc, uint8_t *buf, size_t len,
                      bool write)
{
    if (mc >= RV_MC_SPACE || len > RV_MC_SPACE - mc) {
        return false;
    }
    while (len) {
        size_t n = RV_GPU_PAGE_SIZE - page_offset(mc);

        if (n > len) {
            n = len;
        }
        if (in_location(fb_location(m), mc) ?
            !vram_access(m, mc, buf, n, write) :
            !bus_access(m, mc, buf, n, write)) {
            return false;
        }
        mc += n;
        buf += n;
        len -= n;
    }
    return true;
}

bool rv_mc_read(RVModel *m, uint64_t mc, void *buf, size_t len)
{
    return mc_access(m, mc, buf, len, false);
}

bool rv_mc_write(RVModel *m, uint64_t mc, const void *buf, size_t len)
{
    return mc_access(m, mc, (uint8_t *)buf, len, true);
}
