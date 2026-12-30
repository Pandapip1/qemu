/* SPDX-License-Identifier: MIT */
#include "qemu/osdep.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "hw/pci/pci.h"
#include "hw/pci/pci_device.h"
#include "hw/qdev-properties.h"
#include "qapi/error.h"
#include "migration/vmstate.h"
#include "rv.h"
#define TYPE_RV_PCI "rv-legacy"
OBJECT_DECLARE_SIMPLE_TYPE(RVPCI, RV_PCI)
struct RVPCI {
 PCIDevice parent_obj;
 MemoryRegion vram, mmio, io;
 RVModel model;
 uint32_t vram_mb;
 uint16_t device_id;
};
static uint64_t reg_read(void *opaque,hwaddr addr,unsigned size) {
 RVPCI *s=opaque; return rv_read(&s->model,addr);
}
static void reg_write(void *opaque,hwaddr addr,uint64_t val,unsigned size) {
 RVPCI *s=opaque; bool fault=s->model.fault;
 rv_write(&s->model,addr,val);
 if(!fault&&s->model.fault) qemu_log_mask(LOG_GUEST_ERROR,"rv-legacy: unsupported or invalid command at 0x%" HWADDR_PRIx "\n",addr);
 /* Model writes directly into the RAM backing BAR0. */
 if(addr==RV_DST_HEIGHT_WIDTH||addr==RV_CP_RB_WPTR||
    (addr>=RV_CP_CSQ_APER_PRIMARY&&addr<0x1300))
  memory_region_set_dirty(&s->vram,0,memory_region_size(&s->vram));
}
static const MemoryRegionOps ops={
 .read=reg_read,.write=reg_write,.endianness=DEVICE_LITTLE_ENDIAN,
 .valid={.min_access_size=4,.max_access_size=4},
 .impl={.min_access_size=4,.max_access_size=4},
};
static void reset(DeviceState *dev){
 RVPCI *s=RV_PCI(dev);
 rv_init(&s->model,s->device_id,memory_region_get_ram_ptr(&s->vram),memory_region_size(&s->vram));
}
static void realize(PCIDevice *dev,Error **errp){
 RVPCI *s=RV_PCI(dev);
 if((s->device_id!=RV350_ID&&s->device_id!=RV530_ID)||
   (s->vram_mb!=64&&s->vram_mb!=128&&s->vram_mb!=256)){
  error_setg(errp,"rv-legacy requires RV350/RV530 and 64/128/256 MiB");return;
 }
 pci_set_word(dev->config+PCI_DEVICE_ID,s->device_id);
 memory_region_init_ram(&s->vram,OBJECT(s),"rv-legacy.vram",(uint64_t)s->vram_mb<<20,errp);
 if(*errp)return;
 memory_region_init_io(&s->mmio,OBJECT(s),&ops,s,"rv-legacy.mmio",RV_MMIO_BYTES);
 memory_region_init_io(&s->io,OBJECT(s),&ops,s,"rv-legacy.io",256);
 pci_register_bar(dev,0,PCI_BASE_ADDRESS_MEM_PREFETCH,&s->vram);
 pci_register_bar(dev,1,PCI_BASE_ADDRESS_SPACE_IO,&s->io);
 pci_register_bar(dev,2,PCI_BASE_ADDRESS_SPACE_MEMORY,&s->mmio);
 reset(DEVICE(s));
}
static const VMStateDescription vmstate={
 .name="rv-legacy",.unmigratable=true,
};
static const Property props[]={
 DEFINE_PROP_UINT16("device-id",RVPCI,device_id,RV350_ID),
 DEFINE_PROP_UINT32("vram-mb",RVPCI,vram_mb,128),
};
static void class_init(ObjectClass *klass,const void *data){
 DeviceClass *dc=DEVICE_CLASS(klass); PCIDeviceClass *pc=PCI_DEVICE_CLASS(klass);
 pc->vendor_id=RV_PCI_VENDOR;pc->device_id=RV350_ID;pc->class_id=PCI_CLASS_DISPLAY_OTHER;
 pc->realize=realize;pc->revision=0;
 pc->subsystem_vendor_id=0x1af4;pc->subsystem_id=0x5256;
 dc->desc="Experimental Radeon RV350/RV530 legacy GUI and CP subset";
 dc->vmsd=&vmstate;device_class_set_props(dc,props);device_class_set_legacy_reset(dc,reset);
 set_bit(DEVICE_CATEGORY_DISPLAY,dc->categories);
}
static const TypeInfo info={
 .name=TYPE_RV_PCI,.parent=TYPE_PCI_DEVICE,.instance_size=sizeof(RVPCI),
 .class_init=class_init,.interfaces=(const InterfaceInfo[]){{INTERFACE_CONVENTIONAL_PCI_DEVICE},{}},
};
static void register_types(void){type_register_static(&info);}
type_init(register_types)
