/* SPDX-License-Identifier: MIT */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qemu/host-utils.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pcie.h"
#include "hw/pci/msi.h"
#include "hw/qdev-properties.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "rv.h"
#include "bios.h"

#define TYPE_RV_PCI "rv-legacy"
#define RV_IO_BYTES 256u
#define RV_AGP_VERSION_3_0 0x30u
#define RV_INTERRUPT_PIN_A 1u
#define RV_VRAM_BAR 0
#define RV_IO_BAR 1
#define RV_MMIO_BAR 2

OBJECT_DECLARE_TYPE(RVPCI, RVPCIClass, RV_PCI)

struct RVPCIClass {
    PCIDeviceClass parent_class;
    DeviceRealize parent_realize;
};

struct RVPCI {
    PCIDevice parent_obj;
    MemoryRegion vram;
    MemoryRegion mmio;
    MemoryRegion io;
    MemoryRegion rom;
    RVModel model;
    const RVDie *die;
    const RVBoard *board;
    uint32_t vram_mb;
    uint16_t device_id;
    bool irq_level;
    bool msi_armed;
};

static bool dma_read(void *opaque, uint64_t addr, void *buf, size_t len)
{
    return pci_dma_read(PCI_DEVICE(opaque), addr, buf, len) == MEMTX_OK;
}

static bool dma_write(void *opaque, uint64_t addr, const void *buf,
                      size_t len)
{
    return pci_dma_write(PCI_DEVICE(opaque), addr, buf, len) == MEMTX_OK;
}

static void irq(void *opaque, bool level)
{
    RVPCI *s = opaque;
    PCIDevice *d = PCI_DEVICE(s);

    s->irq_level = level;
    pci_set_irq(d, level && !msi_enabled(d));
    if (level && msi_enabled(d) && s->msi_armed) {
        s->msi_armed = false;
        msi_notify(d, 0);
    }
}

static void msi_rearm(void *opaque)
{
    RVPCI *s = opaque;

    s->msi_armed = true;
    irq(s, s->irq_level);
}

static uint64_t reg_read(void *opaque, hwaddr addr, unsigned size)
{
    RVPCI *s = opaque;

    return rv_read(&s->model, addr, size);
}

static void reg_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    RVPCI *s = opaque;
    bool fault = s->model.fault;

    rv_write(&s->model, addr, val, size);
    if (!fault && s->model.fault) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "rv-legacy: unsupported or invalid command at 0x%"
                      HWADDR_PRIx "\n", addr);
    }
    if (s->model.vram_dirty) {
        memory_region_set_dirty(&s->vram, 0, memory_region_size(&s->vram));
        s->model.vram_dirty = false;
    }
}

static const MemoryRegionOps ops = {
    .read = reg_read,
    .write = reg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static void reset(DeviceState *dev)
{
    RVPCI *s = RV_PCI(dev);
    RVHost host = {
        .opaque = s,
        .dma_read = dma_read,
        .dma_write = dma_write,
        .irq = irq,
        .msi_rearm = msi_rearm,
    };

    rv_init(&s->model, s->die, s->board, &host,
            memory_region_get_ram_ptr(&s->vram),
            memory_region_size(&s->vram));
    s->irq_level = false;
    s->msi_armed = true;
    pci_set_irq(PCI_DEVICE(s), false);
}

static void add_agp(PCIDevice *dev, Error **errp)
{
    int at = pci_add_capability(dev, PCI_CAP_ID_AGP, 0, PCI_AGP_SIZEOF, errp);

    if (at < 0) {
        return;
    }
    pci_set_byte(dev->config + at + PCI_AGP_VERSION, RV_AGP_VERSION_3_0);
    pci_set_long(dev->config + at + PCI_AGP_STATUS,
                 PCI_AGP_STATUS_SBA | PCI_AGP_STATUS_FW |
                 PCI_AGP_STATUS_RATE4 | PCI_AGP_STATUS_RATE2 |
                 PCI_AGP_STATUS_RATE1);
}

static void realize_die(DeviceState *qdev, Error **errp)
{
    RVPCI *s = RV_PCI(qdev);
    const RVPciId *id = rv_pci_id_lookup(s->device_id);

    if (!id) {
        error_setg(errp, "rv-legacy: 0x%04x is not an R300-R500 device id",
                   s->device_id);
        return;
    }
    s->die = &rv_dies[id->family];
    if (!s->die->name) {
        error_setg(errp, "rv-legacy: family %s has no die description",
                   id->family_name);
        return;
    }
    s->board = rv_board_lookup(s->device_id);
    if (!s->board) {
        error_setg(errp, "rv-legacy: device 0x%04x has no board description",
                   s->device_id);
        return;
    }
    if (s->board->bus == RV_BUS_PCIE) {
        PCI_DEVICE(s)->cap_present |= QEMU_PCI_CAP_EXPRESS;
    }
    RV_PCI_GET_CLASS(s)->parent_realize(qdev, errp);
}

static bool attach_bus(RVPCI *s, PCIDevice *dev, Error **errp)
{
    switch (s->board->bus) {
    case RV_BUS_AGP:
        add_agp(dev, errp);
        return !*errp;
    case RV_BUS_PCIE:
        if (!pci_bus_is_express(pci_get_bus(dev))) {
            error_setg(errp, "rv-legacy: %s attaches to a PCI Express bus",
                       s->board->name);
            return false;
        }
        if (pcie_endpoint_cap_v1_init(dev, 0) < 0) {
            error_setg(errp, "rv-legacy: no room for the PCIe capability");
            return false;
        }
        return msi_init(dev, 0, 1, true, false, errp) == 0;
    default:
        return true;
    }
}

static void realize(PCIDevice *dev, Error **errp)
{
    ERRP_GUARD();
    RVPCI *s = RV_PCI(dev);
    PCIDeviceClass *pc = PCI_DEVICE_GET_CLASS(dev);
    uint32_t vram_mb = s->vram_mb ? s->vram_mb : s->board->vram_mb;
    uint64_t vram = (uint64_t)vram_mb * MiB;
    uint64_t granule = 1ull << s->die->fb_granularity_shift;

    if (!is_power_of_2(vram) || vram < granule || vram > RV_MEMSIZE_MAX) {
        error_setg(errp, "rv-legacy: %s cannot map %" PRIu32 " MiB of VRAM",
                   s->die->name, vram_mb);
        return;
    }
    pci_set_word(dev->config + PCI_DEVICE_ID, s->device_id);
    pci_set_word(dev->config + PCI_SUBSYSTEM_VENDOR_ID,
                 s->board->subsystem_vendor_id);
    pci_set_word(dev->config + PCI_SUBSYSTEM_ID, s->board->subsystem_id);
    pci_config_set_interrupt_pin(dev->config, RV_INTERRUPT_PIN_A);
    if (!attach_bus(s, dev, errp)) {
        return;
    }
    memory_region_init_ram(&s->vram, OBJECT(s), "rv-legacy.vram", vram,
                           errp);
    if (*errp) {
        return;
    }
    memory_region_init_rom(&s->rom, OBJECT(s), "rv-legacy.rom", RV_ROM_BYTES,
                           errp);
    if (*errp) {
        return;
    }
    if (!rv_bios_build(s->die, s->board, pc->vendor_id,
                       ((uint32_t)pc->class_id << 8) |
                       pci_get_byte(dev->config + PCI_CLASS_PROG),
                       memory_region_get_ram_ptr(&s->rom))) {
        error_setg(errp, "rv-legacy: BIOS tables for %s do not fit",
                   s->board->name);
        return;
    }
    memory_region_init_io(&s->mmio, OBJECT(s), &ops, s, "rv-legacy.mmio",
                          RV_MMIO_BYTES);
    memory_region_init_io(&s->io, OBJECT(s), &ops, s, "rv-legacy.io",
                          RV_IO_BYTES);
    pci_register_bar(dev, RV_VRAM_BAR, PCI_BASE_ADDRESS_MEM_PREFETCH,
                     &s->vram);
    pci_register_bar(dev, RV_IO_BAR, PCI_BASE_ADDRESS_SPACE_IO, &s->io);
    pci_register_bar(dev, RV_MMIO_BAR, PCI_BASE_ADDRESS_SPACE_MEMORY,
                     &s->mmio);
    pci_register_bar(dev, PCI_ROM_SLOT, 0, &s->rom);
    reset(DEVICE(s));
}

static const VMStateDescription vmstate = {
    .name = "rv-legacy",
    .unmigratable = true,
};

static const Property props[] = {
    DEFINE_PROP_UINT16("device-id", RVPCI, device_id, RV350_ID),
    DEFINE_PROP_UINT32("vram-mb", RVPCI, vram_mb, 0),
};

static void class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *pc = PCI_DEVICE_CLASS(klass);
    RVPCIClass *rc = RV_PCI_CLASS(klass);

    pc->vendor_id = RV_PCI_VENDOR;
    pc->device_id = RV350_ID;
    pc->class_id = PCI_CLASS_DISPLAY_OTHER;
    pc->realize = realize;
    pc->revision = 0;
    dc->desc = "Experimental Radeon R300-R500 family GPU";
    dc->vmsd = &vmstate;
    device_class_set_props(dc, props);
    device_class_set_legacy_reset(dc, reset);
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
    device_class_set_parent_realize(dc, realize_die, &rc->parent_realize);
}

static const TypeInfo info = {
    .name = TYPE_RV_PCI,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(RVPCI),
    .class_size = sizeof(RVPCIClass),
    .class_init = class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { INTERFACE_PCIE_DEVICE },
        { }
    },
};

static void register_types(void)
{
    type_register_static(&info);
}

type_init(register_types)
