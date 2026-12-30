/* SPDX-License-Identifier: MIT */
#include "pvs.h"
#include <math.h>
#include <string.h>
static bool src(const RVModel *m, const RVVec *in, const RVVec *temp,
                uint32_t w, RVVec *out)
{
    unsigned type = w & 3, index = (w >> 5) & 255;
    if (w & ((1u << 4) | (3u << 29) | (1u << 31))) {
        return false;
    }
    RVVec v;
    switch (type) {
    case PVS_TEMP:
        if (index >= 32) {
            return false;
        }
        v = temp[index];
        break;
    case PVS_INPUT:
        if (index >= 16) {
            return false;
        }
        v = in[index];
        break;
    case PVS_CONST: {
        unsigned base =
            (rv_r500(m) ? RV_R500_PVS_CONST_BASE : RV_R300_PVS_CONST_BASE) +
            (m->regs[RV_PVS_CONST_CNTL / 4] & 255);
        if (base + index >= 2048) {
            return false;
        }
        memcpy(&v, m->pvs[base + index], 16);
        break;
    }
    default:
        return false;
    }
    for (unsigned i = 0; i < 4; i++) {
        unsigned c = (w >> (13 + i * 3)) & 7;
        if (c > 5) {
            return false;
        }
        float f = c < 4 ? v.v[c] : c == 4 ? 0.0f : 1.0f;
        if (w & 8) {
            f = fabsf(f);
        }
        if (w & (1u << (25 + i))) {
            f = -f;
        }
        out->v[i] = f;
    }
    return true;
}
int rv_pvs_execute(const RVModel *m, const RVVec input[16], RVVec output[16])
{
    uint32_t control = m->regs[RV_PVS_CODE_CNTL_0 / 4];
    unsigned first = control & 1023, last = control >> 20 & 1023;
    if (first > last || last >= (rv_r500(m) ? RV_R500_PVS_INSTRUCTIONS
                                            : RV_R300_PVS_INSTRUCTIONS)) {
        return -1;
    }
    RVVec temp[32] = {0};
    memset(output, 0, 16 * sizeof(*output));
    for (unsigned pc = first; pc <= last; pc++) {
        const uint32_t *w = m->pvs[pc];
        unsigned op = w[0] & 63, type = (w[0] >> 8) & 15,
                 i = (w[0] >> 13) & 127, mask = (w[0] >> 20) & 15;
        bool math = !!(w[0] & PVS_MATH);
        if (w[0] & ((1u << 7) | (1u << 12) | (0xfeu << 24))) {
            return -1;
        }
        RVVec a, b, c, r;
        if (!src(m, input, temp, w[1], &a) || !src(m, input, temp, w[2], &b) ||
            !src(m, input, temp, w[3], &c)) {
            return -1;
        }
        float dot = 0;
        if (!math && op == PVS_DP) {
            for (unsigned j = 0; j < 4; j++) {
                dot += a.v[j] * b.v[j];
            }
        }
        for (unsigned j = 0; j < 4; j++) {
            float x = a.v[j], y = b.v[j], z = c.v[j], v;
            if (math) {
                /*
                 * Scalar math source is replicated by the compiler. DX-mode
                 * exceptional-value precision is a functional-model
                 * approximation.
                 */
                switch (op) {
                case PVS_ME_RECIP_DX:
                    v = 1.f / a.v[0];
                    break;
                case PVS_ME_RECIP_SQRT_DX:
                    v = 1.f / sqrtf(fabsf(a.v[0]));
                    break;
                case PVS_ME_EXP_BASE2_FULL_DX:
                    v = exp2f(a.v[0]);
                    break;
                case PVS_ME_LOG_BASE2_FULL_DX:
                    v = log2f(fabsf(a.v[0]));
                    break;
                default:
                    return -1;
                }
            } else {
                switch (op) {
                case PVS_DP:
                    v = dot;
                    break;
                case PVS_MUL:
                    v = x * y;
                    break;
                case PVS_ADD:
                    v = x + y;
                    break;
                case PVS_MAD:
                    v = x * y + z;
                    break;
                case PVS_FRC:
                    v = x - floorf(x);
                    break;
                case PVS_MAX:
                    v = fmaxf(x, y);
                    break;
                case PVS_MIN:
                    v = fminf(x, y);
                    break;
                case PVS_SGE:
                    v = x >= y ? 1 : 0;
                    break;
                case PVS_SLT:
                    v = x < y ? 1 : 0;
                    break;
                case PVS_MUX_GTE:
                    v = x >= 0 ? y : z;
                    break;
                default:
                    return -1;
                }
            }
            if (w[0] & (1u << 24)) {
                v = fminf(fmaxf(v, 0), 1);
            }
            r.v[j] = v;
        }
        RVVec *d;
        if (type == PVS_TEMP && i < 32) {
            d = &temp[i];
        } else if (type == PVS_OUTPUT && i < 16) {
            d = &output[i];
        } else {
            return -1;
        }
        for (unsigned j = 0; j < 4; j++) {
            if (mask & (1u << j)) {
                d->v[j] = r.v[j];
            }
        }
    }
    return 0;
}
