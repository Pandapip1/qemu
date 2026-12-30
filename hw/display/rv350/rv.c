/* SPDX-License-Identifier: MIT */
#include "rv.h"
#include "regs3d.h"
#include "draw.h"
#include <string.h>
#define R(m,r) ((m)->regs[(r)/4])
static uint32_t ld(const uint8_t *p,unsigned n) {
 uint32_t v=0; for(unsigned i=0;i<n;i++) v|=(uint32_t)p[i]<<(8*i); return v;
}
static void st(uint8_t *p,unsigned n,uint32_t v) {
 for(unsigned i=0;i<n;i++) p[i]=(uint8_t)(v>>(8*i));
}
static uint32_t rop(uint32_t s,uint32_t d,uint32_t p,uint32_t r) {
 uint32_t v=0;
 for(unsigned i=0;i<8;i++) if(r&(1u<<i))
  v|=(i&4?p:~p)&(i&2?s:~s)&(i&1?d:~d);
 return v;
}
void rv_init(RVModel *m,uint16_t chip,uint8_t *vram,size_t bytes) {
 memset(m,0,sizeof(*m)); m->chip=chip; m->vram=vram; m->vram_size=bytes;
 R(m,RV_MEMSIZE)=R(m,RV_APER_SIZE)=(uint32_t)bytes;
 R(m,RV_MC_FB_LOCATION)=((uint32_t)(bytes/65536-1)<<16);
 R(m,RV_DP_WRITE_MASK)=~0u; R(m,RV_DP_CNTL)=3;
}
static bool address(RVModel *m,uint32_t po,uint32_t xy,unsigned bpp,
                    unsigned x,unsigned y,uint64_t *addr) {
 uint32_t base=(po&0x3fffffu)<<10;
 uint32_t fb=(R(m,RV_MC_FB_LOCATION)&0xffffu)<<16;
 unsigned pitch=(po&0x3fc00000u)>>16;
 if((po>>30)||!pitch||base<fb) return false;
 uint64_t xx=(xy&0x3fffu)+x, yy=((xy>>16)&0x3fffu)+y;
 if((xx+1)*bpp>pitch) return false;
 *addr=(uint64_t)(base-fb)+yy*pitch+xx*bpp;
 return *addr<=m->vram_size && bpp<=m->vram_size-*addr;
}
static void blit(RVModel *m,uint32_t hw) {
 uint32_t g=R(m,RV_DP_GUI_MASTER_CNTL), code=(g>>16)&255u;
 unsigned bpp=(g>>8&15)==6?4:(g>>8&15)==2?1:0;
 unsigned w=hw&0x3fff,h=hw>>16&0x3fff;
 uint32_t dp=R(m,RV_DST_PITCH_OFFSET),sp=R(m,RV_SRC_PITCH_OFFSET);
 uint32_t dx=R(m,RV_DST_Y_X),sx=R(m,RV_SRC_Y_X);
 /* Explicitly reject unsupported modes; no pretend execution. */
 if(!w||!h) return;
 if(!bpp||(g&3)!=3||(g&12)!=0||(R(m,RV_DP_CNTL)&3)!=3||
    (g&(1u<<27))||((uint64_t)w*h>m->vram_size/bpp)) {m->fault=true;return;}
 /* Source-color keying forces a source fetch even for a constant ROP.
  * Transparent-blit convention: EQ rejects matching source pixels.
  * This is a functional hypothesis for RV350/RV530, not a silicon test. */
 bool cmp=!(g&(1u<<28));
 uint32_t cm=R(m,RV_CLR_CMP_CNTL);
 if(cmp&&(bpp!=4||(cm!=RV_CMP_SKIP_EQ&&cm!=RV_CMP_SKIP_NEQ))){m->fault=true;return;}
 bool src=cmp||((code^(code>>2))&0x33u)!=0;
 uint64_t a,b;
 if(!address(m,dp,dx,bpp,w-1,h-1,&a)||
    (src&&!address(m,sp,sx,bpp,w-1,h-1,&b))) {m->fault=true;return;}
 uint32_t p=R(m,RV_DP_BRUSH_FRGD_CLR), mask=R(m,RV_DP_WRITE_MASK);
 if(g&(1u<<30)) mask=~0u;
 for(unsigned y=0;y<h;y++) for(unsigned x=0;x<w;x++){
  address(m,dp,dx,bpp,x,y,&a);
  uint32_t s=0,d=ld(m->vram+a,bpp);
  if(src){address(m,sp,sx,bpp,x,y,&b);s=ld(m->vram+b,bpp);}
  if(cmp){
   bool eq=((s^R(m,RV_CLR_CMP_CLR_SRC))&R(m,RV_CLR_CMP_MASK))==0;
   if(eq==(cm==RV_CMP_SKIP_EQ))continue;
  }
  st(m->vram+a,bpp,(rop(s,d,p,code)&mask)|(d&~mask));
 }
}
static void write_reg(RVModel *m,uint32_t r,uint32_t v,bool from_cp);
void rv_cp_word(RVModel *m,uint32_t v) {
 if(m->pkt_left) {
  if(m->pkt3_count){
   m->pkt3[m->pkt3_index++]=v;
   if(--m->pkt_left==0){
    if(rv_draw_packet(m,m->pkt3_op,m->pkt3,m->pkt3_count))m->fault=true;
    m->pkt3_count=0;
   }
   return;
  }
  write_reg(m,m->pkt_reg,v,true);
  if(!m->pkt_one) m->pkt_reg+=4;
  m->pkt_left--; return;
 }
 unsigned type=v>>30;
 if(m->pending_index_draw&&(type!=3||((v>>8)&255)!=RV_INDX_BUFFER)){m->fault=true;return;}
 if(type==2) return;
 if(type==3){
  unsigned n=((v>>16)&0x3fff)+1,op=(v>>8)&255;
  if(n>64||(v&255)||(op!=RV_3D_LOAD_VBPNTR&&op!=RV_3D_DRAW_VBUF_2&&op!=RV_3D_DRAW_INDX_2&&op!=RV_INDX_BUFFER)){m->fault=true;return;}
  m->pkt3_count=m->pkt_left=n;m->pkt3_index=0;m->pkt3_op=op;return;
 }
 if(type!=0){m->fault=true;return;}
 m->pkt_left=((v>>16)&0x3fff)+1;
 m->pkt_reg=(v&0x7fff)*4; m->pkt_one=(v&(1u<<15))!=0;
 if(m->pkt_reg>=RV_MMIO_BYTES || (!m->pkt_one &&
  m->pkt_left>(RV_MMIO_BYTES-m->pkt_reg)/4)) {m->fault=true;m->pkt_left=0;}
}
static void ring(RVModel *m,uint32_t wp) {
 unsigned exp=R(m,RV_CP_RB_CNTL)&63;
 if(exp>20){m->fault=true;return;}
 uint32_t words=2u<<exp, mask=words-1,rp=R(m,RV_CP_RB_RPTR)&mask;
 uint64_t base=R(m,RV_CP_RB_BASE), fb=(R(m,RV_MC_FB_LOCATION)&0xffffu)<<16;
 if(wp>=words||base<fb||base-fb+4ULL*words>m->vram_size){m->fault=true;return;}
 base-=fb;
 while(rp!=wp&&!m->fault){
  rv_cp_word(m,ld(m->vram+base+4ULL*rp,4));
  rp=(rp+1)&mask;
 }
 R(m,RV_CP_RB_RPTR)=rp;
 /* VRAM ring only. System-memory/GART writeback is not implemented. */
 if(!(R(m,RV_CP_RB_CNTL)&(1u<<27))) {
  uint64_t wb=R(m,RV_CP_RB_RPTR_ADDR);
  if(wb>=fb&&wb-fb+4<=m->vram_size) st(m->vram+wb-fb,4,rp);
 }
}
static void write_reg(RVModel *m,uint32_t r,uint32_t v,bool from_cp) {
 if(r>=RV_MMIO_BYTES||(r&3)){m->fault=true;return;}
 if(!from_cp&&r>=RV_CP_CSQ_APER_PRIMARY&&r<0x1300){rv_cp_word(m,v);return;}
 if(from_cp&&(r<0x1000||(r>=0x1000&&r<0x1300))){m->fault=true;return;}
 if(r==RV_RBBM_STATUS||r==RV_MEMSIZE||r==RV_APER_SIZE||r==RV_CP_RB_RPTR) return;
 if(r==RV_MM_DATA&&!from_cp){uint32_t a=R(m,RV_MM_INDEX)&0xffffu;if(a==RV_MM_DATA){m->fault=true;return;}write_reg(m,a,v,false);return;}
 R(m,r)=v;
 switch(r){
 case RV_DST_HEIGHT_WIDTH: blit(m,v);break;
 case RV_CP_RB_WPTR: if(!from_cp)ring(m,v);break;
 case RV_CP_RB_RPTR_WR: if(R(m,RV_CP_RB_CNTL)&(1u<<31)) R(m,RV_CP_RB_RPTR)=v;break;
 case RV_SOFT_RESET: if(v){m->pkt_left=m->pkt3_count=m->pending_index_draw=0;m->fault=false;R(m,RV_CP_RB_RPTR)=R(m,RV_CP_RB_WPTR)=0;}break;
 case RV_PVS_INDEX: if(v>=2048){m->fault=true;m->pvs_word=2048*4;}else m->pvs_word=v*4;break;
 case RV_PVS_DATA:
  if(m->pvs_word>=2048*4){m->fault=true;break;}
  m->pvs[m->pvs_word/4][m->pvs_word%4]=v;m->pvs_word++;break;
 case RV_US_VECTOR_INDEX:
  if(m->chip!=RV530_ID||(v&~(511u|(1u<<16)))||((v&(1u<<16))&&(v&256u))){m->fault=true;break;}
  m->us_upload_const=!!(v&(1u<<16));m->us_word=(v&511)* (m->us_upload_const?4:6);break;
 case RV_US_VECTOR_DATA:
  if(m->chip!=RV530_ID||m->us_word>=(m->us_upload_const?256*4:512*6)){m->fault=true;break;}
  if(m->us_upload_const)m->us_const[m->us_word/4][m->us_word%4]=v;
  else m->us[m->us_word/6][m->us_word%6]=v;
  m->us_word++;break;
 case RV_ZB_ZPASS_ADDR:{
  /* Fixture models one aggregate Z-pass counter on logical pipe 0.
   * The address register triggers the native counter write to VRAM. */
  uint64_t fb=(R(m,RV_MC_FB_LOCATION)&0xffffu)*65536ULL;
  uint32_t select=R(m,m->chip==RV530_ID?RV530_FG_ZBREG_DEST:RV_SU_REG_DEST);
  if((v&3)||v<fb||v-fb>m->vram_size||m->vram_size-(v-fb)<4||select!=1){m->fault=true;break;}
  st(m->vram+v-fb,4,R(m,RV_ZB_ZPASS_DATA));break;
 }
 case RV_RB3D_CACHE:
 case RV_RB2D_DSTCACHE_CTLSTAT: R(m,r)=0;break;
 default: break;
 }
}
void rv_write(RVModel *m,uint32_t r,uint32_t v){write_reg(m,r,v,false);}
uint32_t rv_read(RVModel *m,uint32_t r){
 if(r>=RV_MMIO_BYTES||(r&3))return 0;
 if(r==RV_RBBM_STATUS)return m->fault?(1u<<31):64;
 if(r==RV_MM_DATA){uint32_t a=R(m,RV_MM_INDEX)&0xffffu;return a==RV_MM_DATA?0:rv_read(m,a);}
 return R(m,r);
}
