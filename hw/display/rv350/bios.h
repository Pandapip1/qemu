/* SPDX-License-Identifier: MIT */
#ifndef RV_BIOS_H
#define RV_BIOS_H

#include <stdbool.h>
#include <stdint.h>
#include "die.h"
#include "board.h"

#define RV_ROM_BYTES 4096u

bool rv_bios_build(const RVDie *die, const RVBoard *board, uint16_t vendor,
                   uint32_t class_code, uint8_t rom[RV_ROM_BYTES]);

#endif
