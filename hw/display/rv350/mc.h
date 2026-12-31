/* SPDX-License-Identifier: MIT */
#ifndef RV_MC_H
#define RV_MC_H

#include "rv.h"

bool rv_mc_read(RVModel *m, uint64_t mc, void *buf, size_t len);
bool rv_mc_write(RVModel *m, uint64_t mc, const void *buf, size_t len);

#endif
