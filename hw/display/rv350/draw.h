/* SPDX-License-Identifier: MIT */
#ifndef RV_DRAW_H
#define RV_DRAW_H
#include "rv.h"
int rv_draw_packet(RVModel *m, unsigned op, const uint32_t *data, unsigned n);
int rv_draw_index_port(RVModel *m, uint32_t v);
#endif
