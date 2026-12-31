/* SPDX-License-Identifier: MIT */
#ifndef RV_GUI_H
#define RV_GUI_H

#include "rv.h"

#define RV_GMC_SRC_PITCH_OFFSET_CNTL (1u << 0)
#define RV_GMC_DST_PITCH_OFFSET_CNTL (1u << 1)
#define RV_GMC_SRC_CLIPPING (1u << 2)
#define RV_GMC_DST_CLIPPING (1u << 3)
#define RV_GMC_BRUSH_SHIFT 4
#define RV_GMC_BRUSH_MASK 0xfu
#define RV_GMC_DST_DATATYPE_SHIFT 8
#define RV_GMC_DST_DATATYPE_MASK 0xfu
#define RV_GMC_SRC_DATATYPE_SHIFT 12
#define RV_GMC_SRC_DATATYPE_MASK 3u
#define RV_GMC_ROP3_SHIFT 16
#define RV_GMC_ROP3_MASK 0xffu
#define RV_GMC_SRC_LOAD_SHIFT 24
#define RV_GMC_SRC_LOAD_MASK 7u
#define RV_GMC_3D_FCN_EN (1u << 27)
#define RV_GMC_CLR_CMP_FCN_DIS (1u << 28)
#define RV_GMC_WR_MSK_DIS (1u << 30)
#define RV_GMC_BRUSH_FLAG (1u << 31)
#define RV_DST_X_LEFT_TO_RIGHT (1u << 0)
#define RV_DST_Y_TOP_TO_BOTTOM (1u << 1)

enum {
    RV_DATATYPE_8BPP = 2,
    RV_DATATYPE_ARGB1555 = 3,
    RV_DATATYPE_RGB565 = 4,
    RV_DATATYPE_ARGB8888 = 6,
};

enum {
    RV_BRUSH_8X8_MONO_FG_BG = 0,
    RV_BRUSH_8X8_MONO_FG_LA = 1,
    RV_BRUSH_32X1_MONO_FG_BG = 6,
    RV_BRUSH_32X1_MONO_FG_LA = 7,
    RV_BRUSH_8X8_COLOR = 10,
    RV_BRUSH_SOLID_COLOR = 13,
    RV_BRUSH_SOLID_COLOR_ALT = 14,
    RV_BRUSH_NONE = 15,
};

unsigned rv_gui_bytes_per_pixel(uint32_t g);
void rv_gui_master_cntl(RVModel *m);
bool rv_gui_blit(RVModel *m, unsigned w, unsigned h);

#endif
