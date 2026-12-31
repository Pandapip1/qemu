/* SPDX-License-Identifier: MIT */
/*
 * Native R3xx/R5xx Packet3 vertex fetch, PVS, basic point/triangle setup,
 * native color/TEX interpolator routing, scalar/vector US ALU and linear color
 * writeback. Functional not cycle-accurate. Unsupported modes fail explicitly.
 */
#include "draw.h"
#include "regs3d.h"
#include "pvs.h"
#include "mc.h"
#include <math.h>
#include <string.h>
#include <float.h>
#define R(m, r) ((m)->regs[(r) / 4])
#define RV_TEXEL_MAX_BYTES (RV_VEC4_DWORDS * RV_DWORD_BYTES)
typedef struct {
    float x, y, z, w;
    RVVec varying[RV_RS_MAX_VARYINGS];
} Vertex;
typedef struct {
    uint64_t base;
    unsigned pitch, bpp, format, mask;
} ColorTarget;
typedef struct {
    int x0, y0, x1, y1;
    uint64_t zbase;
    unsigned zpitch, samples, resolve_pitch, ncolors;
    ColorTarget color[RV_MAX_RTS];
    bool z16, resolve, fault;
    uint64_t resolve_base;
    RVModel *m;
} Target;
typedef struct {
    const uint32_t *indices;
    unsigned index_words;
    bool index32;
    const uint32_t *vertices;
    unsigned vertex_words;
} Stream;
typedef struct {
    RVVec color[RV_MAX_RTS];
    unsigned wrote[RV_MAX_RTS];
    bool killed;
} FSOutputs;
static uint32_t u32(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
           (uint32_t)p[3] << 24;
}
static float fp32(uint32_t u)
{
    float f;
    memcpy(&f, &u, 4);
    return f;
}
static int load_vb(RVModel *m, const uint32_t *d, unsigned n)
{
    if (n < 1 || (d[0] & ~63u)) {
        return -1;
    }
    unsigned count = d[0] & 31;
    if (!count || count > 16 || n != 1 + (count * 3 + 1) / 2) {
        return -1;
    }
    unsigned k = 1;
    for (unsigned i = 0; i < count;) {
        uint32_t ctl = d[k++];
        for (unsigned j = 0; j < 2 && i < count; j++, i++) {
            unsigned size = (ctl >> (16 * j)) & 255,
                     stride = (ctl >> (16 * j + 8)) & 255;
            if (!size || size > 4 || (stride && stride < size) || (d[k] & 3)) {
                return -1;
            }
            m->vb[i].addr = d[k++];
            m->vb[i].size = size;
            m->vb[i].stride = stride;
        }
    }
    m->vb_count = count;
    return 0;
}
static float half_float(unsigned v);
static unsigned psc_dwords(unsigned type)
{
    switch (type) {
    case RV_PSC_FLOAT1:
    case RV_PSC_FLOAT2:
    case RV_PSC_FLOAT3:
    case RV_PSC_FLOAT4:
        return type - RV_PSC_FLOAT1 + 1;
    case RV_PSC_BYTE:
    case RV_PSC_D3DCOLOR:
    case RV_PSC_SHORT2:
    case RV_PSC_HALF2:
        return 1;
    case RV_PSC_SHORT4:
    case RV_PSC_HALF4:
        return 2;
    default:
        return 0;
    }
}
static bool attribute(RVModel *m, const Stream *s, unsigned i, unsigned index,
                      unsigned offset, unsigned size, uint8_t *raw)
{
    if (s->vertices) {
        uint64_t at = (uint64_t)index * R(m, RV_VTX_SIZE) + offset;
        if (at > s->vertex_words || size > s->vertex_words - at) {
            return false;
        }
        for (unsigned j = 0; j < size; j++) {
            rv_st(raw + 4 * j, 4, s->vertices[at + j]);
        }
        return true;
    }
    if (i >= m->vb_count || m->vb[i].size != size) {
        return false;
    }
    return rv_mc_read(m, (uint64_t)m->vb[i].addr +
                             4ULL * m->vb[i].stride * index,
                      raw, 4 * size);
}
static int fetch(RVModel *m, const Stream *s, unsigned index, RVVec in[16])
{
    memset(in, 0, 16 * sizeof(*in));
    unsigned offset = 0;
    bool last = false;
    for (unsigned i = 0; !last; i++) {
        if (i >= 16) {
            return -1;
        }
        unsigned psc = (R(m, RV_PSC0 + 4 * (i / 2)) >> (16 * (i & 1))) & 65535u;
        unsigned swz =
            (R(m, RV_PSC_EXT0 + 4 * (i / 2)) >> (16 * (i & 1))) & 65535u;
        unsigned type = psc & 15, dest = (psc >> 8) & 31;
        last = !!(psc & RV_PSC_LAST);
        unsigned size = psc_dwords(type);
        uint8_t raw[16];
        if (dest >= 16 || (psc & (15u << 4)) || !size ||
            (!s->vertices && last != (i + 1 == m->vb_count)) ||
            !attribute(m, s, i, index, offset, size, raw)) {
            return -1;
        }
        offset += size;
        RVVec v = { { 0, 0, 0, 1 } };
        if (type <= 3) {
            if (psc & (RV_PSC_SIGNED | RV_PSC_NORMALIZE)) {
                return -1;
            }
            for (unsigned j = 0; j < size; j++) {
                v.v[j] = fp32(u32(raw + 4 * j));
            }
        } else if (type == RV_PSC_SHORT2 || type == RV_PSC_SHORT4 ||
                   type == RV_PSC_HALF2 || type == RV_PSC_HALF4) {
            bool fp = type == RV_PSC_HALF2 || type == RV_PSC_HALF4,
                 sig = !!(psc & RV_PSC_SIGNED);
            if (fp && (psc & (RV_PSC_SIGNED | RV_PSC_NORMALIZE))) {
                return -1;
            }
            for (unsigned j = 0; j < 2 * size; j++) {
                int x = raw[2 * j] | (unsigned)raw[2 * j + 1] << 8;
                if (fp) {
                    v.v[j] = half_float(x);
                } else {
                    if (sig && x >= 32768) {
                        x -= 65536;
                    }
                    v.v[j] = (float)x;
                    if (psc & RV_PSC_NORMALIZE) {
                        v.v[j] = sig ? fmaxf(-1.f, x / 32767.f) : x / 65535.f;
                    }
                }
            }
        } else {
            for (unsigned j = 0; j < 4; j++) {
                unsigned k = type == RV_PSC_D3DCOLOR ? (j == 0   ? 2
                                                        : j == 2 ? 0
                                                                 : j)
                                                     : j;
                int x = raw[k];
                bool sig = !!(psc & RV_PSC_SIGNED);
                if (sig && x >= 128) {
                    x -= 256;
                }
                v.v[j] = (float)x;
                if (psc & RV_PSC_NORMALIZE) {
                    v.v[j] = sig ? fmaxf(-1.f, x / 127.f) : x / 255.f;
                }
            }
        }
        for (unsigned j = 0; j < 4; j++) {
            unsigned sw = (swz >> (3 * j)) & 7;
            if (sw > 5) {
                return -1;
            }
            if (swz & (1u << (12 + j))) {
                in[dest].v[j] = sw < 4 ? v.v[sw] : sw == 4 ? 0.f : 1.f;
            }
        }
    }
    return 0;
}
/*
 * Native flat COLOR slots are encoded separately from TEX slots.
 * Legacy COLOR0 jobs use Gouraud, never this path.
 */
static unsigned color_slots(RVModel *m)
{
    if ((R(m, RV_GA_COLOR) & 15u) != 5u) {
        return 0;
    }
    return R(m, RV_OUT_FMT0) & (RV_OUT_COLOR0 << 1) ? 2 : 1;
}
static unsigned flat_routes(RVModel *m)
{
    unsigned mask = 0, nc = color_slots(m);
    bool r500 = rv_r500(m);
    for (unsigned i = 0; i < nc; i++) {
        unsigned w = R(m, (r500 ? RV_R500_RS_INST : RV_R300_RS_INST) + 4 * i);
        mask |= 1u << ((w >> (r500 ? 18 : 17)) & (r500 ? 127 : 31));
    }
    return mask;
}
static void flat_primitive(RVModel *m, Vertex *v, unsigned n, unsigned provoke)
{
    unsigned mask = flat_routes(m);
    if (!mask) {
        return;
    }
    for (unsigned i = 0; i < RV_RS_MAX_VARYINGS; i++) {
        if (mask & (1u << i)) {
            for (unsigned j = 0; j < n; j++) {
                if (j != provoke) {
                    v[j].varying[i] = v[provoke].varying[i];
                }
            }
        }
    }
}
static bool vertex(RVModel *m, const Stream *s, unsigned idx, Vertex *v)
{
    RVVec in[16], out[16];
    if (fetch(m, s, idx, in) || rv_pvs_execute(m, in, out)) {
        return false;
    }
    *v = (Vertex){
        .x = out[0].v[0], .y = out[0].v[1], .z = out[0].v[2], .w = out[0].v[3]};
    unsigned first = 1;
    if (R(m, RV_OUT_FMT0) & RV_OUT_POINT_SIZE) {
        /*
         * Native GA min/max both specify a one-pixel point; the optional
         * largePoints feature is not enabled, so only size one is supported.
         */
        if (!isfinite(out[1].v[0])) {
            return false;
        }
        first++;
    }
    unsigned nc = color_slots(m);
    if (!R(m, RV_OUT_FMT1) && !nc) {
        v->varying[0] = out[first];
    } else {
        bool r500 = rv_r500(m);
        unsigned count = R(m, RV_RS_INST_COUNT) + 1;
        for (unsigned i = 0; i < count; i++) {
            uint32_t inst =
                R(m, (r500 ? RV_R500_RS_INST : RV_R300_RS_INST) + 4 * i);
            if (i < nc) {
                v->varying[(inst >> (r500 ? 18 : 17)) & (r500 ? 127 : 31)] =
                    out[i + first];
            }
            if (inst & (r500 ? 1u << 4 : 1u << 3)) {
                v->varying[(inst >> (r500 ? 5 : 6)) & (r500 ? 127 : 31)] =
                    out[i + nc + first];
            }
        }
    }
    return isfinite(v->x) && isfinite(v->y) && isfinite(v->z) && isfinite(v->w);
}
static bool viewport(RVModel *m, Vertex *v)
{
    uint32_t ctl = R(m, RV_VTE_CNTL);
    if (ctl & ~0x73fu || v->w <= 0) {
        return false;
    }
    float x = v->x, y = v->y, z = v->z, w = v->w;
    if (!(ctl & RV_VTE_XY_PRETRANSFORMED)) {
        x /= w;
        y /= w;
    }
    if (!(ctl & RV_VTE_Z_PRETRANSFORMED)) {
        z /= w;
    }
    if (ctl & RV_VTE_X_SCALE) {
        x *= fp32(R(m, RV_XSCALE));
    }
    if (ctl & RV_VTE_X_OFFSET) {
        x += fp32(R(m, RV_XOFFSET));
    }
    if (ctl & RV_VTE_Y_SCALE) {
        y *= fp32(R(m, RV_YSCALE));
    }
    if (ctl & RV_VTE_Y_OFFSET) {
        y += fp32(R(m, RV_YOFFSET));
    }
    if (ctl & RV_VTE_Z_SCALE) {
        z *= fp32(R(m, RV_ZSCALE));
    }
    if (ctl & RV_VTE_Z_OFFSET) {
        z += fp32(R(m, RV_ZOFFSET));
    }
    if (!isfinite(x) || !isfinite(y) || !isfinite(z) || fabsf(x) > 1000000 ||
        fabsf(y) > 1000000) {
        return false;
    }
    v->x = x;
    v->y = y;
    v->z = z;
    return true;
}
static double distance(Vertex v, unsigned plane, bool dx)
{
    switch (plane) {
    case 0:
        return (double)v.w + v.x;
    case 1:
        return (double)v.w - v.x;
    case 2:
        return (double)v.w + v.y;
    case 3:
        return (double)v.w - v.y;
    case 4:
        return dx ? v.z : (double)v.w + v.z;
    default:
        return (double)v.w - v.z;
    }
}
static Vertex interpolate(Vertex a, Vertex b, double t)
{
    Vertex v = {.x = a.x + (b.x - a.x) * t,
                .y = a.y + (b.y - a.y) * t,
                .z = a.z + (b.z - a.z) * t,
                .w = a.w + (b.w - a.w) * t};
    for (unsigned j = 0; j < RV_RS_MAX_VARYINGS; j++) {
        for (unsigned i = 0; i < 4; i++) {
            v.varying[j].v[i] =
                a.varying[j].v[i] + (b.varying[j].v[i] - a.varying[j].v[i]) * t;
        }
    }
    return v;
}
/*
 * R3xx FP24 approximation: 17 significant bits (including hidden bit).
 * Only finite, normal values used by the current shaders are relied on.
 * R500 uses the host's IEEE binary32 ALU.
 */
static float fp24(float a)
{
    if (a == 0 || !isfinite(a)) {
        return a;
    }
    int exp;
    float v = frexpf(a, &exp);
    if (exp < -62) {
        return copysignf(0, a);
    }
    if (exp > 64) {
        return copysignf(INFINITY, a);
    }
    return ldexpf(nearbyintf(ldexpf(v, 17)), exp - 17);
}
static float mod(float v, unsigned m)
{
    return m == 0 ? v : m == 1 ? -v : m == 2 ? fabsf(v) : -fabsf(v);
}
static float sat(float v)
{
    return fminf(1.f, fmaxf(0.f, v));
}
static float omod(float a, unsigned m)
{
    switch (m) {
    case 0:
        return a;
    case 1:
        return a * 2;
    case 2:
        return a * 4;
    case 3:
        return a * 8;
    case 4:
        return a * .5f;
    case 5:
        return a * .25f;
    case 6:
        return a * .125f;
    default:
        return 0;
    }
}
static float unpack24(uint32_t u)
{
    unsigned e = (u >> 16) & 127u;
    if (!e) {
        return 0;
    }
    float v = ldexpf(1.f + (u & 65535u) / 65536.f, (int)e - 63);
    return u & (1u << 23) ? -v : v;
}
static bool r300_arg(const RVModel *m, const RVVec t[32], uint32_t addr,
                     unsigned arg, unsigned ch, bool alpha, float *out)
{
    unsigned s = arg & 31, reg = 0, c = 0;
    if (!alpha) {
        if (s < 12) {
            reg = s / 4;
            c = s % 4 ? s % 4 - 1 : ch;
        } else if (s < 15) {
            reg = s - 12;
            c = 3;
        } else if (s >= 20 && s <= 22) {
            *out = mod(s == 20 ? 0 : s == 21 ? 1 : .5f, arg >> 5);
            return true;
        } else if (s >= 23 && s <= 28) {
            reg = (s - 23) % 3;
            c = (ch + (s < 26 ? 1 : 2)) % 3;
        } else if (s >= 29) {
            reg = s - 29;
            c = 3 - ch;
        } else {
            return false;
        }
    } else {
        if (s < 9) {
            reg = s / 3;
            c = s % 3;
        } else if (s < 12) {
            reg = s - 9;
            c = 3;
        } else if (s >= 16 && s <= 18) {
            *out = mod(s == 16 ? 0 : s == 17 ? 1 : .5f, arg >> 5);
            return true;
        } else {
            return false;
        }
    }
    unsigned a = (addr >> (6 * reg)) & 63;
    *out =
        mod(a & 32 ? unpack24(R(m, RV_R300_FS_CONST0 + 16 * (a & 31) + 4 * c))
                   : t[a].v[c],
            arg >> 5);
    return true;
}
static bool alu(unsigned op, bool alpha, float a, float b, float c, float *v)
{
    if (!op) {
        *v = a * b + c;
    } else if ((!alpha && op == 4) || (alpha && op == 2)) {
        *v = fminf(a, b);
    } else if ((!alpha && op == 5) || (alpha && op == 3)) {
        *v = fmaxf(a, b);
    } else if ((!alpha && op == 9) || (alpha && op == 7)) {
        *v = a - floorf(a);
    } else if ((!alpha && op == 8) || (alpha && op == 6)) {
        *v = c < 0 ? b : a;
    } else if (alpha && op == 8) {
        *v = exp2f(a);
    } else if (alpha && op == 9) {
        *v = log2f(fabsf(a));
    } else if (alpha && op == 10) {
        *v = 1.f / a;
    } else if (alpha && op == 11) {
        *v = 1.f / sqrtf(fabsf(a));
    } else {
        return false;
    }
    return true;
}
/*
 * Functional TMU model, reached only through documented native TEX
 * instructions. This runs on the emulator host, never in the guest
 * Vulkan driver. Pitched linear normalized/float formats, one level.
 */
static float half_float(unsigned v)
{
    unsigned e = (v >> 10) & 31, frac = v & 1023;
    float f;
    if (e == 31) {
        f = frac ? NAN : INFINITY;
    } else {
        f = e ? ldexpf(1.f + frac / 1024.f, (int)e - 15)
              : ldexpf(frac / 1024.f, -14);
    }
    return v & 32768 ? -f : f;
}
static bool texture_format(uint32_t f, unsigned *channels, unsigned *bytes,
                           bool *fp)
{
    *fp = false;
    switch (f & 31) {
    case RV_TX_X8:
    case RV_TX_ATI1N:
        *channels = 1;
        *bytes = 1;
        break;
    case RV_TX_RG8:
    case RV_TX_ATI2N:
        *channels = 2;
        *bytes = 1;
        break;
    case RV_TX_RGBA8:
    case RV_TX_DXT1:
    case RV_TX_DXT3:
    case RV_TX_DXT5:
        *channels = 4;
        *bytes = 1;
        break;
    case RV_TX_RGB565:
        *channels = 3;
        *bytes = 2;
        break;
    case RV_TX_ARGB1555:
    case RV_TX_RGBA4444:
        *channels = 4;
        *bytes = 2;
        break;
    case RV_TX_RGB10A2:
        *channels = 4;
        *bytes = 4;
        break;
    case RV_TX_X16:
        *channels = 1;
        *bytes = 2;
        break;
    case RV_TX_RG16:
        *channels = 2;
        *bytes = 2;
        break;
    case RV_TX_RGBA16:
        *channels = 4;
        *bytes = 2;
        break;
    case RV_TX_X16F:
        *channels = 1;
        *bytes = 2;
        *fp = true;
        break;
    case RV_TX_RG16F:
        *channels = 2;
        *bytes = 2;
        *fp = true;
        break;
    case RV_TX_RGBA16F:
        *channels = 4;
        *bytes = 2;
        *fp = true;
        break;
    case RV_TX_X32F:
        *channels = 1;
        *bytes = 4;
        *fp = true;
        break;
    case RV_TX_RG32F:
        *channels = 2;
        *bytes = 4;
        *fp = true;
        break;
    case RV_TX_RGBA32F:
        *channels = 4;
        *bytes = 4;
        *fp = true;
        break;
    default:
        return false;
    }
    return true;
}
static float texture_component(const uint8_t *p, unsigned bytes, bool fp,
                               bool signed_norm)
{
    unsigned v = 0;
    for (unsigned i = 0; i < bytes; i++) {
        v |= (uint32_t)p[i] << (8 * i);
    }
    if (fp) {
        return bytes == 2 ? half_float(v) : fp32(v);
    }
    unsigned n = bytes * 8, mask = (1u << n) - 1;
    if (signed_norm) {
        int x = v & (1u << (n - 1)) ? (int)v - (1 << n) : (int)v;
        return fmaxf(-1, x / (float)(mask >> 1));
    }
    return v / (float)mask;
}
static bool texture_wrap_valid(unsigned wrap)
{
    return wrap == RV_TX_REPEAT || wrap == RV_TX_MIRROR_REPEAT ||
           wrap == RV_TX_CLAMP_EDGE || wrap == RV_TX_CLAMP_BORDER;
}
static float texture_coordinate(float v, unsigned wrap)
{
    if (wrap == RV_TX_REPEAT) {
        return v - floorf(v);
    }
    if (wrap == RV_TX_MIRROR_REPEAT) {
        v = fmodf(v, 2.f);
        if (v < 0) {
            v += 2;
        }
        return v > 1 ? 2 - v : v;
    }
    if (wrap == RV_TX_CLAMP_EDGE) {
        return sat(v);
    }
    return fmaxf(-1.f,
                 fminf(2.f, v)); /* bounded, but outside [0,1] remains border */
}
static int texture_index(int i, unsigned size, unsigned wrap)
{
    if (wrap == RV_TX_REPEAT) {
        i %= (int)size;
        return i < 0 ? i + (int)size : i;
    }
    /*
     * Mirror coordinates are folded before sampling. The edge texels
     * extend a half-pixel at either mirror seam, which clamps the taps.
     */
    if (wrap == RV_TX_CLAMP_BORDER && (i < 0 || i >= (int)size)) {
        return -1;
    }
    return i < 0 ? 0 : i >= (int)size ? (int)size - 1 : i;
}
/*
 * Fixed-function S3TC texture unit model.  The guest only supplies native
 * TX_FORMAT1 and VRAM address; this code is not linked into the ICD.
 */
static void dxt_color(unsigned rgb, float c[4])
{
    c[0] = ((rgb >> 11) & 31) / 31.f;
    c[1] = ((rgb >> 5) & 63) / 63.f;
    c[2] = (rgb & 31) / 31.f;
    c[3] = 1.f;
}
static void dxt_sample(const uint8_t *block, unsigned fmt, unsigned index,
                       float out[4])
{
    const uint8_t *c = block + (fmt == RV_TX_DXT1 ? 0 : 8);
    unsigned a = c[0] | c[1] << 8, b = c[2] | c[3] << 8,
             k = (c[4 + index / 4] >> (2 * (index % 4))) & 3;
    float p[4][4];
    dxt_color(a, p[0]);
    dxt_color(b, p[1]);
    bool four = fmt != RV_TX_DXT1 || a > b;
    for (unsigned j = 0; j < 4; j++) {
        p[2][j] =
            four ? (2 * p[0][j] + p[1][j]) / 3.f : (p[0][j] + p[1][j]) * .5f;
        p[3][j] = four ? (p[0][j] + 2 * p[1][j]) / 3.f : 0.f;
    }
    memcpy(out, p[k], 4 * sizeof(float));
    if (fmt == RV_TX_DXT3) {
        out[3] = ((block[index / 2] >> (4 * (index % 2))) & 15) / 15.f;
    }
    if (fmt == RV_TX_DXT5) {
        uint64_t bits = 0;
        for (unsigned i = 0; i < 6; i++) {
            bits |= (uint64_t)block[2 + i] << (8 * i);
        }
        unsigned i = (bits >> (3 * index)) & 7;
        float x = block[0], y = block[1];
        out[3] = (i == 0   ? x
                  : i == 1 ? y
                  : x > y  ? ((8 - i) * x + (i - 1) * y) / 7.f
                  : i == 6 ? 0
                  : i == 7 ? 255
                           : ((6 - i) * x + (i - 1) * y) / 5.f) /
                 255.f;
    }
}
/*
 * R5xx fixed-function ATI1N/ATI2N block decoding, modeled only in
 * the emulated TMU. Signed endpoints compare as signed and clamp -128
 * to -127, with interpolation in the signed normalized domain.
 */
static float rgtc_sample(const uint8_t *block, unsigned index, bool sign)
{
    uint64_t bits = 0;
    for (unsigned j = 0; j < 6; j++) {
        bits |= (uint64_t)block[j + 2] << (8 * j);
    }
    unsigned k = (bits >> (3 * index)) & 7;
    int x = sign ? (int)(int8_t)block[0] : block[0],
        y = sign ? (int)(int8_t)block[1] : block[1];
    if (sign) {
        if (x == -128) {
            x = -127;
        }
        if (y == -128) {
            y = -127;
        }
    }
    float value = k == 0   ? x
                  : k == 1 ? y
                  : x > y  ? ((8.f - k) * x + (k - 1.f) * y) / 7.f
                  : k == 6 ? (sign ? -127 : 0)
                  : k == 7 ? (sign ? 127 : 255)
                           : ((6.f - k) * x + (k - 1.f) * y) / 5.f;
    return value / (sign ? 127.f : 255.f);
}
static float srgb_decode(float v)
{
    return v <= 0.04045f ? v / 12.92f : powf((v + .055f) / 1.055f, 2.4f);
}
/*
 * Native cubic map projection; face order matches R300's cube miptree.
 * Project helper lanes on the primary face even at an edge so LOD measures
 * the derivative of the projected direction, not a discontinuous face index.
 */
static unsigned cube_face(RVVec v)
{
    float x = fabsf(v.v[0]), y = fabsf(v.v[1]), z = fabsf(v.v[2]);
    return x >= y && x >= z ? (v.v[0] < 0 ? 1 : 0)
           : y >= z         ? (v.v[1] < 0 ? 3 : 2)
                            : (v.v[2] < 0 ? 5 : 4);
}
static bool cube_uv(RVVec v, unsigned face, RVVec *uv)
{
    float x = v.v[0], y = v.v[1], z = v.v[2], u, t, d;
    switch (face) {
    case 0:
        u = -z;
        t = -y;
        d = x;
        break;
    case 1:
        u = z;
        t = -y;
        d = -x;
        break;
    case 2:
        u = x;
        t = z;
        d = y;
        break;
    case 3:
        u = x;
        t = -z;
        d = -y;
        break;
    case 4:
        u = x;
        t = -y;
        d = z;
        break;
    case 5:
        u = -x;
        t = -y;
        d = -z;
        break;
    default:
        return false;
    }
    if (!isfinite(d) || !d) {
        return false;
    }
    *uv = (RVVec){ { .5f + .5f * u / d, .5f + .5f * t / d, 0, 0 } };
    return isfinite(uv->v[0]) && isfinite(uv->v[1]);
}
static bool texture_sample_level(RVModel *m, unsigned unit, RVVec coord,
                                 unsigned level, bool linear, RVVec *out)
{
    uint32_t f = R(m, RV_TX_FILTER0 + 4 * unit),
             f0 = R(m, RV_TX_FORMAT0 + 4 * unit),
             f1 = R(m, RV_TX_FORMAT1 + 4 * unit),
             f2 = R(m, RV_TX_FORMAT2 + 4 * unit);
    unsigned wrap_s = f & 7, wrap_t = (f >> 3) & 7, wrap_r = (f >> 6) & 7,
             mag = (f >> 9) & 3, min = (f >> 11) & 3;
    unsigned type = f1 & RV_TX_COORD_TYPE_MASK, depth = 1u << ((f0 >> 22) & 15),
             face = 0;
    if (type == RV_TX_COORD_CUBE) {
        if (depth != 1 || !isfinite(coord.v[2])) {
            return false;
        }
        face = cube_face(coord);
        if (!cube_uv(coord, face, &coord)) {
            return false;
        }
    } else if (type == RV_TX_COORD_3D) {
        if (!texture_wrap_valid(wrap_r) || !isfinite(coord.v[2])) {
            return false;
        }
    } else if (type || depth != 1) {
        return false;
    }
    unsigned dxt = rv_dxt_block_bytes(f1),
             filter1 = R(m, RV_TX_FILTER1 + 4 * unit);
    if (unit >= 16 || !(R(m, RV_TX_ENABLE) & (1u << unit)) ||
        (f & ~(0x1e0000u | 0x7fffu)) || !texture_wrap_valid(wrap_s) ||
        !texture_wrap_valid(wrap_t) ||
        (mag != RV_TX_NEAREST && mag != RV_TX_LINEAR) ||
        (min != RV_TX_NEAREST && min != RV_TX_LINEAR) ||
        (filter1 & ~(RV_TX_LOD_BIAS_MASK | RV_TX_DXTC_SWIZZLE)) ||
        ((filter1 & RV_TX_DXTC_SWIZZLE) && (!rv_r500(m) || !rv_tx_s3tc(f1))) ||
        (f0 & ~(RV_TX_PITCH_EN | 0x03ffffffu | RV_TX_MIP_LAST(15u))) ||
        (f1 & ~(0x3fffffu | RV_TX_COORD_TYPE_MASK | 0xf8000000u)) ||
        (f2 & ~(rv_r500(m) ? (RV_R500_TX_PITCH_MASK | RV_R500_TXFORMAT_MSB |
                              RV_R500_TXWIDTH_BIT11 | RV_R500_TXHEIGHT_BIT11)
                           : RV_R300_TX_PITCH_MASK)) ||
        R(m, RV_TX_OFFSET + 4 * unit) % 32 || !isfinite(coord.v[0]) ||
        !isfinite(coord.v[1])) {
        return false;
    }
    bool rgtc = rv_tx_rgtc(f1);
    if (rgtc && (!rv_r500(m) ||
                 ((f1 & 31) == RV_TX_ATI1N) != !!(f2 & RV_R500_TXFORMAT_MSB))) {
        return false;
    }
    if (!rgtc && (f2 & RV_R500_TXFORMAT_MSB)) {
        return false;
    }
    unsigned channels, bytes;
    bool fp;
    if (!texture_format(f1, &channels, &bytes, &fp) ||
        (fp && (f1 & (15u << 5)))) {
        return false;
    }

    unsigned w = rv_tex_width(f0, f2), h = rv_tex_height(f0, f2);
    unsigned stride =
        f2 & (rv_r500(m) ? RV_R500_TX_PITCH_MASK : RV_R300_TX_PITCH_MASK);
    unsigned pitch = (f0 & RV_TX_PITCH_EN) ? stride + 1 : w;

    if (type == RV_TX_COORD_CUBE && w != h) {
        return false;
    }
    if (type == RV_TX_COORD_3D && (f0 & RV_TX_PITCH_EN)) {
        return false;
    }
    unsigned packed = f1 & 31,
             bpp = (packed == RV_TX_RGB565 || packed == RV_TX_ARGB1555 ||
                    packed == RV_TX_RGBA4444)
                       ? 2
                   : packed == RV_TX_RGB10A2 ? 4
                                             : channels * bytes;
    if ((f1 & RV_TX_GAMMA) &&
        (fp || channels != 4 || bytes != 1 || f1 & (15u << 5))) {
        return false;
    }
    if (f0 & RV_TX_PITCH_EN) {
        if (wrap_s < 2 || wrap_t < 2 || level) {
            return false;
        }
    } else if (stride || (w & (w - 1)) || (h & (h - 1))) {
        return false;
    }
    uint64_t base, offset = 0;
    /*
     * The R300 linear mip tree has implicit 32-byte aligned rows,
     * including ordinary 2D levels. Native TX_DEPTH describes level zero
     * and shrinks with each volume mip. See r300_texture_desc.c.
     */
    for (unsigned l = 0; l < level; l++) {
        uint64_t row =
            dxt ? ((uint64_t)dxt * ((w + 3) / 4) + 31) & ~UINT64_C(31)
                : ((uint64_t)bpp * w + 31) & ~UINT64_C(31);
        offset += (type == RV_TX_COORD_CUBE ? 6u
                   : type == RV_TX_COORD_3D ? depth
                                            : 1u) *
                  row * (dxt ? (h + 3) / 4 : h);
        w = w > 1 ? w / 2 : 1;
        h = h > 1 ? h / 2 : 1;
        depth = depth > 1 ? depth / 2 : 1;
        pitch = w;
    }
    if (!(f0 & RV_TX_PITCH_EN) && !dxt) {
        pitch = ((uint64_t)bpp * w + 31) / 32 * 32 / bpp;
    }
    unsigned face_h = type == RV_TX_COORD_CUBE && (h & (h - 1))
                          ? 1u << (32 - __builtin_clz(h - 1))
                          : h;
    unsigned block_pitch = 0;
    uint64_t footprint = (uint64_t)bpp * pitch * face_h;
    if (dxt) {
        if (!rgtc && (f1 & (15u << 5))) {
            return false;
        }
        if (rgtc &&
            ((f1 & (15u << 5)) &
             ~((f1 & 31) == RV_TX_ATI1N ? RV_TX_SIGNED_X
                                        : RV_TX_SIGNED_X | RV_TX_SIGNED_Y))) {
            return false;
        }
        block_pitch = (pitch + 3) / 4;
        if (!(f0 & RV_TX_PITCH_EN)) {
            unsigned a = 32 / dxt;
            block_pitch = (block_pitch + a - 1) & ~(a - 1);
        } else if (pitch % 4 || (block_pitch * dxt) % 32) {
            return false;
        }
        footprint = (uint64_t)dxt * block_pitch * ((face_h + 3) / 4);
    }
    offset += (uint64_t)face * footprint;
    if (pitch < w) {
        return false;
    }
    base = R(m, RV_TX_OFFSET + 4 * unit) + offset;
    float sx = texture_coordinate(coord.v[0], wrap_s) * w - (linear ? .5f : 0),
          sy = texture_coordinate(coord.v[1], wrap_t) * h - (linear ? .5f : 0);
    float sz = type == RV_TX_COORD_3D
                   ? texture_coordinate(coord.v[2], wrap_r) * depth -
                         (linear ? .5f : 0)
                   : 0;
    int ix = (int)floorf(sx), iy = (int)floorf(sy), iz = (int)floorf(sz);
    float fracx = sx - ix, fracy = sy - iy, fracz = sz - iz, rgba[4] = {0};
    unsigned shifts[] = {12, 15, 18, 9};
    for (unsigned j = 0; j < 4; j++) {
        if (((f1 >> shifts[j]) & 7) > 5) {
            return false;
        }
    }
    for (unsigned z = 0; z < (linear && type == RV_TX_COORD_3D ? 2u : 1u);
         z++) {
        for (unsigned y = 0; y < (linear ? 2u : 1u); y++) {
            for (unsigned x = 0; x < (linear ? 2u : 1u); x++) {
                int px = texture_index(ix + (int)x, w, wrap_s),
                    py = texture_index(iy + (int)y, h, wrap_t);
                int pz = type == RV_TX_COORD_3D
                             ? texture_index(iz + (int)z, depth, wrap_r)
                             : 0;
                float weight =
                    linear ? (x ? fracx : 1 - fracx) * (y ? fracy : 1 - fracy)
                           : 1;
                float tx[4] = {0};
                if (linear && type == RV_TX_COORD_3D) {
                    weight *= z ? fracz : 1 - fracz;
                }
                if (!weight) {
                    continue;
                }
                if (px < 0 || py < 0 || pz < 0) {
                    /*
                     * Border encodings follow r300g r300_get_border_color():
                     * 4x8-bit UNORM for 8-bit and four-channel half-float
                     * formats, two half floats for one or two channel
                     * half-float formats. Others are not accepted.
                     */
                    uint32_t border = R(m, RV_TX_BORDER_COLOR + 4 * unit);
                    if (f1 & (15u << 5)) {
                        return false;
                    }
                    if (fp && bytes == 2 && channels <= 2) {
                        tx[0] = half_float(border & 65535);
                        tx[1] = half_float(border >> 16);
                    } else if (channels == 4 &&
                               (bytes == 1 ? !fp : fp && bytes == 2)) {
                        for (unsigned j = 0; j < 4; j++) {
                            tx[j] = ((border >> (j * 8)) & 255) / 255.f;
                        }
                    } else {
                        return false;
                    }
                } else {
                    uint8_t p[RV_TEXEL_MAX_BYTES];
                    if (!rv_mc_read(m, base + (uint64_t)pz * footprint +
                                    (dxt ? (uint64_t)dxt *
                                     ((uint64_t)(py / 4) * block_pitch +
                                      px / 4)
                                     : (uint64_t)bpp *
                                     ((uint64_t)py * pitch + px)),
                                    p, dxt ? dxt : bpp)) {
                        return false;
                    }
                    if (rgtc) {
                        unsigned index = (py % 4) * 4 + px % 4;
                        tx[0] = rgtc_sample(p, index, !!(f1 & RV_TX_SIGNED_X));
                        if (packed == RV_TX_ATI2N) {
                            tx[1] = rgtc_sample(p + 8, index,
                                                !!(f1 & RV_TX_SIGNED_Y));
                        }
                    } else if (dxt) {
                        dxt_sample(p, packed, (py % 4) * 4 + px % 4, tx);
                    } else if (packed == RV_TX_RGB10A2) {
                        uint32_t u = u32(p);
                        for (unsigned j = 0; j < 3; j++) {
                            tx[j] = ((u >> (10 * j)) & 1023) / 1023.f;
                        }
                        tx[3] = (u >> 30) / 3.f;
                    } else if (packed == RV_TX_RGBA4444) {
                        unsigned u = (unsigned)p[0] | (unsigned)p[1] << 8;
                        for (unsigned j = 0; j < 4; j++) {
                            tx[j] = ((u >> (4 * j)) & 15) / 15.f;
                        }
                    } else if (packed == RV_TX_RGB565 ||
                               packed == RV_TX_ARGB1555) {
                        unsigned u = (unsigned)p[0] | (unsigned)p[1] << 8;
                        tx[0] = (u & 31) / 31.f;
                        if (packed == RV_TX_RGB565) {
                            tx[1] = ((u >> 5) & 63) / 63.f;
                            tx[2] = (u >> 11) / 31.f;
                        } else {
                            tx[1] = ((u >> 5) & 31) / 31.f;
                            tx[2] = ((u >> 10) & 31) / 31.f;
                            tx[3] = (u >> 15);
                        }
                    } else {
                        for (unsigned j = 0; j < channels; j++) {
                            tx[j] = texture_component(
                                p + j * bytes, bytes, fp,
                                !!(f1 & (RV_TX_SIGNED_X >> j)));
                        }
                    }
                }
                /*
                 * Decode RGB before filtering; the alpha channel is linear.
                 * Configured DXTC swizzle on R4xx/R5xx changes the native X/Z
                 * register order.
                 */
                if ((f1 & RV_TX_GAMMA) && px >= 0 && py >= 0 && pz >= 0) {
                    for (unsigned j = 0; j < 3; j++) {
                        tx[j] = srgb_decode(tx[j]);
                    }
                }
                if (filter1 & RV_TX_DXTC_SWIZZLE) {
                    float r = tx[0];
                    tx[0] = tx[2];
                    tx[2] = r;
                }
                for (unsigned j = 0; j < 4; j++) {
                    unsigned sw = (f1 >> shifts[j]) & 7;
                    rgba[j] += weight * (sw < 4 ? tx[sw] : sw == 5 ? 1.f : 0.f);
                }
            }
        }
    }
    *out = (RVVec){ { rgba[0], rgba[1], rgba[2], rgba[3] } };
    return true;
}
static bool texture_sample(RVModel *m, unsigned unit, RVVec coord,
                           float rho, RVVec *out)
{
    uint32_t f = R(m, RV_TX_FILTER0 + 4 * unit),
             f0 = R(m, RV_TX_FORMAT0 + 4 * unit),
             f1 = R(m, RV_TX_FILTER1 + 4 * unit);
    unsigned first = (f >> 17) & 15, last = (f0 >> 26) & 15,
             mode = (f >> 13) & 3;
    if (first > last || mode == 3 ||
        (last && (!mode || (f0 & RV_TX_PITCH_EN))) || (!last && mode)) {
        return false;
    }
    unsigned w = rv_tex_width(f0, R(m, RV_TX_FORMAT2 + 4 * unit)),
             h = rv_tex_height(f0, R(m, RV_TX_FORMAT2 + 4 * unit));
    unsigned depth = 1u << ((f0 >> 22) & 15);
    if (!(w >> last) && !(h >> last) && !(depth >> last)) {
        return false;
    }
    unsigned bias_field = (f1 & RV_TX_LOD_BIAS_MASK) >> RV_TX_LOD_BIAS_SHIFT;
    int bias =
        (int)(bias_field ^ RV_TX_LOD_BIAS_SIGN) - (int)RV_TX_LOD_BIAS_SIGN;
    float lod = log2f(fmaxf(rho, FLT_MIN)) +
                bias / (float)(1u << RV_TX_LOD_BIAS_FRAC_BITS);
    bool linear =
        ((first || lod > 0) ? (f >> 11) & 3 : (f >> 9) & 3) == RV_TX_LINEAR;
    lod = fmaxf(first, fminf(last, lod));
    unsigned level = mode == 2 ? (unsigned)lod : (unsigned)floorf(lod + .5f);
    if (!texture_sample_level(m, unit, coord, level, linear, out)) {
        return false;
    }
    if (mode == 2 && level < last && lod > level) {
        RVVec b;
        if (!texture_sample_level(m, unit, coord, level + 1, linear, &b)) {
            return false;
        }
        float t = lod - level;
        for (unsigned k = 0; k < 4; k++) {
            out->v[k] = (1 - t) * out->v[k] + t * b.v[k];
        }
    }
    return true;
}
/*
 * For interpolation-addressed TEX, compute LOD from the actual native
 * coordinate register and the selected native texture unit's extent.
 * Raster interpolation yields device-model gradients; the guest never
 * calculates these or reads shader operands.
 */
typedef struct {
    RVVec dx[RV_RS_MAX_VARYINGS], dy[RV_RS_MAX_VARYINGS];
} FSGrad;
static float texture_rho(const RVModel *m, unsigned unit, unsigned src,
                         unsigned u, unsigned v, const FSGrad *g)
{
    if (!g || src >= RV_RS_MAX_VARYINGS) {
        return 0;
    }
    unsigned f0 = R(m, RV_TX_FORMAT0 + 4 * unit),
             f2 = R(m, RV_TX_FORMAT2 + 4 * unit), w = rv_tex_width(f0, f2),
             h = rv_tex_height(f0, f2);
    float dx = g->dx[src].v[u] * w, dy = g->dx[src].v[v] * h,
          ex = g->dy[src].v[u] * w, ey = g->dy[src].v[v] * h;
    return sqrtf(fmaxf(dx * dx + dy * dy, ex * ex + ey * ey));
}
/*
 * Texture instructions derive LOD from neighboring US lanes even
 * when coordinates have been computed by ALU or prior TEX. These model
 * helper invocations execute the same native instructions but never
 * produce color/depth/query side effects. A common coarse derivative
 * is valid for the dependent fetch group.
 */
static float texture_rho_coords(const RVModel *m, unsigned unit, RVVec coord[3],
                                unsigned lanes)
{
    if (lanes < 3) {
        return 0;
    }
    unsigned f0 = R(m, RV_TX_FORMAT0 + 4 * unit),
             f2 = R(m, RV_TX_FORMAT2 + 4 * unit), w = rv_tex_width(f0, f2),
             h = rv_tex_height(f0, f2);
    unsigned type = R(m, RV_TX_FORMAT1 + 4 * unit) & RV_TX_COORD_TYPE_MASK;
    RVVec a[3];
    memcpy(a, coord, sizeof(a));
    if (type == RV_TX_COORD_CUBE) {
        unsigned face = cube_face(a[0]);
        for (unsigned l = 0; l < 3; l++) {
            if (!cube_uv(a[l], face, &a[l])) {
                return 0;
            }
        }
    }
    float dx = (a[1].v[0] - a[0].v[0]) * w, dy = (a[1].v[1] - a[0].v[1]) * h;
    float ex = (a[2].v[0] - a[0].v[0]) * w, ey = (a[2].v[1] - a[0].v[1]) * h;
    unsigned depth = 1u << ((f0 >> 22) & 15);
    float dz = type == RV_TX_COORD_3D ? (a[1].v[2] - a[0].v[2]) * depth : 0,
          ez = type == RV_TX_COORD_3D ? (a[2].v[2] - a[0].v[2]) * depth : 0;
    return sqrtf(
        fmaxf(dx * dx + dy * dy + dz * dz, ex * ex + ey * ey + ez * ez));
}
static unsigned texture_lanes(const RVModel *m, const FSGrad *g)
{
    if (!g) {
        return 1;
    }
    unsigned units = R(m, RV_TX_ENABLE);
    for (unsigned u = 0; u < 16; u++) {
        if (units & (1u << u)) {
            unsigned f = R(m, RV_TX_FILTER0 + 4 * u),
                     f0 = R(m, RV_TX_FORMAT0 + 4 * u);
            if ((f0 & RV_TX_MIP_LAST(15u)) || (((f >> 9) ^ (f >> 11)) & 3)) {
                return 3;
            }
        }
    }
    return 1;
}
static bool fs300(RVModel *m, const RVVec in[RV_RS_MAX_VARYINGS],
                  const FSGrad *g, FSOutputs *out)
{
    uint32_t ctl = R(m, RV_R300_US_CODE_OFFSET), config = R(m, RV_US_CONFIG);
    unsigned count = ((ctl >> 6) & 63) + 1, tex_end = (ctl >> 18) & 31,
             nn = (config & 3) + 1;
    if (ctl & ~((63u << 6) | (31u << 18)) || config & ~11u) {
        return false;
    }
    unsigned lanes = texture_lanes(m, g);
    RVVec t[3][32] = {0};
    *out = (FSOutputs){0};
    for (unsigned l = 0; l < lanes; l++) {
        for (unsigned i = 0; i < RV_RS_MAX_VARYINGS; i++) {
            for (unsigned j = 0; j < 4; j++) {
                t[l][i].v[j] = fp24(in[i].v[j] + (l == 1   ? g->dx[i].v[j]
                                                  : l == 2 ? g->dy[i].v[j]
                                                           : 0.f));
            }
        }
    }
    uint32_t dirty = ~((1u << RV_RS_MAX_VARYINGS) - 1);
    unsigned alu_at = 0, tex_at = 0;
    for (unsigned node = 0; node < nn; node++) {
        uint32_t node_addr = R(m, RV_R300_US_CODE_ADDR0 + 4 * (4 - nn + node));
        unsigned astart = node_addr & 63, alen = ((node_addr >> 6) & 63) + 1,
                 tstart = (node_addr >> 12) & 31,
                 tlen = ((node_addr >> 17) & 31) + 1;
        bool tex = node > 0 || (config & (1u << 3));
        if (!tex) {
            if (tlen != 1 || tstart) {
                return false;
            }
            tlen = 0;
        }
        if (node_addr & ~0x7fffffu || astart != alu_at || tstart != tex_at ||
            astart + alen > count || (tex && tstart + tlen > tex_end + 1) ||
            !!(node_addr & (1u << 22)) != (node + 1 == nn)) {
            return false;
        }
        uint32_t new_dests = 0;
        for (unsigned k = tstart; k < tstart + tlen; k++) {
            uint32_t inst = R(m, RV_R300_US_TEX_INST0 + 4 * k);
            if ((inst & ~31u) == (2u << 15)) {
                if (!(R(m, RV_TX_ENABLE) & 1u) ||
                    (new_dests & (1u << (inst & 31)))) {
                    return false;
                }
                for (unsigned j = 0; j < 4; j++) {
                    if (t[0][inst & 31].v[j] < 0) {
                        out->killed = true;
                        return true;
                    }
                }
                continue;
            }
            if (inst & ~(31u | (31u << 6) | (15u << 11) | (1u << 15)) ||
                !(inst & (1u << 15))) {
                return false;
            }
            unsigned src = inst & 31, dst = (inst >> 6) & 31,
                     unit = (inst >> 11) & 15;
            if (new_dests & ((1u << src) | (1u << dst))) {
                return false;
            }
            bool dependent = dirty & (1u << src);
            RVVec coord[3];
            for (unsigned l = 0; l < lanes; l++) {
                coord[l] = t[l][src];
            }
            float rho = (dependent || (R(m, RV_TX_FORMAT1 + 4 * unit) &
                                       RV_TX_COORD_TYPE_MASK))
                            ? texture_rho_coords(m, unit, coord, lanes)
                            : texture_rho(m, unit, src, 0, 1, g);
            for (unsigned l = 0; l < lanes; l++) {
                RVVec v;
                if (!texture_sample(m, unit, coord[l], rho, &v)) {
                    return false;
                }
                for (unsigned j = 0; j < 4; j++) {
                    t[l][dst].v[j] = fp24(v.v[j]);
                }
            }
            new_dests |= 1u << dst;
        }
        dirty |= new_dests;
        for (unsigned i = astart; i < astart + alen; i++) {
            uint32_t ra = R(m, RV_R300_RGB_ADDR0 + 4 * i),
                     aa = R(m, RV_R300_ALPHA_ADDR0 + 4 * i);
            uint32_t ri = R(m, RV_R300_RGB_INST0 + 4 * i),
                     ai = R(m, RV_R300_ALPHA_INST0 + 4 * i);
            if (ra >> 31 || aa >> 27 || ri & (1u << 31) || ai & (1u << 31)) {
                return false;
            }
            for (unsigned l = 0; l < lanes; l++) {
                RVVec val;
                for (unsigned j = 0; j < 4; j++) {
                    bool alpha = j == 3;
                    uint32_t addr = alpha ? aa : ra, inst = alpha ? ai : ri;
                    float a, b, c, v;
                    if (!r300_arg(m, t[l], addr, inst & 127, j, alpha, &a) ||
                        !r300_arg(m, t[l], addr, (inst >> 7) & 127, j, alpha,
                                  &b) ||
                        !r300_arg(m, t[l], addr, (inst >> 14) & 127, j, alpha,
                                  &c) ||
                        !alu((inst >> 23) & 15, alpha, a, b, c, &v)) {
                        return false;
                    }
                    v = omod(v, (inst >> 27) & 7);
                    val.v[j] = fp24(inst & (1u << 30) ? sat(v) : v);
                }
                if (ra & (7u << 23)) {
                    dirty |= 1u << ((ra >> 18) & 31);
                }
                if (aa & (1u << 23)) {
                    dirty |= 1u << ((aa >> 18) & 31);
                }
                unsigned rt = (ra >> 29) & 3, at = (aa >> 25) & 3;
                for (unsigned j = 0; j < 3; j++) {
                    if (ra & (1u << (23 + j))) {
                        t[l][(ra >> 18) & 31].v[j] = val.v[j];
                    }
                    if (!l && (ra & (1u << (26 + j)))) {
                        out->color[rt].v[j] = val.v[j];
                        out->wrote[rt] |= 1u << j;
                    }
                }
                if (aa & (1u << 23)) {
                    t[l][(aa >> 18) & 31].v[3] = val.v[3];
                }
                if (!l && (aa & (1u << 24))) {
                    out->color[at].v[3] = val.v[3];
                    out->wrote[at] |= 8;
                }
            }
        }
        alu_at += alen;
        tex_at += tlen;
    }
    if (alu_at != count || tex_at != (tex_at ? tex_end + 1 : 0) ||
        (!tex_at && tex_end)) {
        return false;
    }
    for (unsigned i = 0; i < RV_MAX_RTS; i++) {
        if (out->wrote[i] && out->wrote[i] != 15) {
            return false;
        }
    }
    return true;
}
static bool r500_arg(const RVModel *m, RVVec t[128], uint32_t addr,
                     unsigned sel, unsigned swz, unsigned modifier, float *out)
{
    if (swz >= 4) {
        if (swz > 6) {
            return false;
        }
        *out = mod(swz == 4 ? 0 : swz == 5 ? .5f : 1, modifier);
        return true;
    }
    if (sel > 2) {
        return false;
    }
    unsigned r = (addr >> (sel * 10)) & 1023;
    if (r & 512 || (!(r & 256) && r >= 128)) {
        return false;
    }
    *out =
        mod(r & 256 ? fp32(m->us_const[r & 255][swz]) : t[r].v[swz], modifier);
    return true;
}
static bool fs500(RVModel *m, const RVVec in[RV_RS_MAX_VARYINGS],
                  const FSGrad *g, FSOutputs *out)
{
    uint32_t ca = R(m, RV_R500_US_CODE_ADDR),
             range = R(m, RV_R500_US_CODE_RANGE);
    unsigned first = ca & 511, last = (ca >> 16) & 511;
    if (ca & ~0x01ff01ffu || range != ca || first > last ||
        R(m, RV_R500_US_CODE_OFFSET) || R(m, RV_R500_US_FC_CTRL)) {
        return false;
    }
    unsigned lanes = texture_lanes(m, g);
    RVVec t[3][128] = {0};
    *out = (FSOutputs){0};
    for (unsigned l = 0; l < lanes; l++) {
        for (unsigned i = 0; i < RV_RS_MAX_VARYINGS; i++) {
            for (unsigned j = 0; j < 4; j++) {
                t[l][i].v[j] = in[i].v[j] + (l == 1   ? g->dx[i].v[j]
                                             : l == 2 ? g->dy[i].v[j]
                                                      : 0.f);
            }
        }
    }
    bool dirty[128] = {0};
    for (unsigned i = RV_RS_MAX_VARYINGS; i < 128; i++) {
        dirty[i] = true;
    }
    for (unsigned i = first; i <= last; i++) {
        const uint32_t *w = m->us[i];
        uint32_t common = w[0], ra = w[1], aa = w[2], ri = w[3], ai = w[4],
                 rgba = w[5];
        unsigned kind = common & 3;
        if (kind == 3) {
            if (common == (3u | (1u << 2)) &&
                w[1] == ((2u << 22) | (1u << 25))) {
                if (aa != RV_TX_R500_ADDR(aa & 127, 0) || ri || ai || rgba ||
                    i == last) {
                    return false;
                }
                for (unsigned j = 0; j < 4; j++) {
                    if (t[0][aa & 127].v[j] < 0) {
                        out->killed = true;
                        return true;
                    }
                }
                continue;
            }
            unsigned unit = (w[1] >> 16) & 15;
            if ((common & ~(1u << 2)) != 3u + (15u << 11) ||
                w[1] != RV_TX_R500_LD(unit) || ri || ai || rgba ||
                (aa & ((1u << 7) | (1u << 23))) || i == last) {
                return false;
            }
            RVVec coord[3];
            unsigned src = aa & 127, dst = (aa >> 16) & 127;
            for (unsigned l = 0; l < lanes; l++) {
                for (unsigned j = 0; j < 4; j++) {
                    coord[l].v[j] = t[l][src].v[(aa >> (8 + 2 * j)) & 3];
                }
            }
            float rho = (dirty[src] || (R(m, RV_TX_FORMAT1 + 4 * unit) &
                                        RV_TX_COORD_TYPE_MASK))
                            ? texture_rho_coords(m, unit, coord, lanes)
                            : texture_rho(m, unit, src, (aa >> 8) & 3,
                                          (aa >> 10) & 3, g);
            for (unsigned l = 0; l < lanes; l++) {
                RVVec v;
                if (!texture_sample(m, unit, coord[l], rho, &v) ||
                    !(m->us[i + 1][0] & (1u << 2))) {
                    return false;
                }
                for (unsigned j = 0; j < 4; j++) {
                    t[l][dst].v[j] = v.v[(aa >> (24 + 2 * j)) & 3];
                }
            }
            dirty[dst] = true;
            continue;
        }
        if (kind > 1 ||
            (common & ~(3u | 4u | 1u << 8 | 1u << 10 | 15u << 11 | 15u << 15 |
                        3u << 19)) ||
            !!(common & (1u << 8)) != (i == last) || ri >> 31 ||
            rgba & (1u << 11)) {
            return false;
        }
        for (unsigned l = 0; l < lanes; l++) {
            RVVec val;
            for (unsigned j = 0; j < 4; j++) {
                bool alpha = j == 3;
                float a, b, c, v;
                unsigned op = alpha ? ai & 15 : rgba & 15;
                if (alpha) {
                    if (!r500_arg(m, t[l], aa, ai >> 12 & 3, ai >> 14 & 7,
                                  ai >> 17 & 3, &a) ||
                        !r500_arg(m, t[l], aa, ai >> 19 & 3, ai >> 21 & 7,
                                  ai >> 24 & 3, &b) ||
                        !r500_arg(m, t[l], aa, rgba >> 25 & 3, rgba >> 27 & 7,
                                  rgba >> 30 & 3, &c)) {
                        return false;
                    }
                } else {
                    if (!r500_arg(m, t[l], ra, ri & 3, ri >> (2 + 3 * j) & 7,
                                  ri >> 11 & 3, &a) ||
                        !r500_arg(m, t[l], ra, ri >> 13 & 3,
                                  ri >> (15 + 3 * j) & 7, ri >> 24 & 3, &b) ||
                        !r500_arg(m, t[l], ra, rgba >> 12 & 3,
                                  rgba >> (14 + 3 * j) & 7, rgba >> 23 & 3,
                                  &c)) {
                        return false;
                    }
                }
                if (!alu(op, alpha, a, b, c, &v)) {
                    return false;
                }
                v = omod(v, (alpha ? ai : ri) >> 26 & 7);
                val.v[j] = common & (1u << (alpha ? 20 : 19)) ? sat(v) : v;
            }
            for (unsigned j = 0; j < 4; j++) {
                unsigned dst = j == 3 ? ai >> 4 & 127 : rgba >> 4 & 127;
                if (common & (1u << (11 + j))) {
                    t[l][dst].v[j] = val.v[j];
                    dirty[dst] = true;
                }
                if (!l && (common & (1u << (15 + j)))) {
                    if (kind != 1) {
                        return false;
                    }
                    unsigned rt = (j == 3 ? ai : ri) >> 29 & 3;
                    out->color[rt].v[j] = val.v[j];
                    out->wrote[rt] |= 1u << j;
                }
            }
        }
    }
    for (unsigned i = 0; i < RV_MAX_RTS; i++) {
        if (out->wrote[i] && out->wrote[i] != 15) {
            return false;
        }
    }
    return true;
}
static bool blend_state_valid(RVModel *m)
{
    unsigned rgb = R(m, RV_RB3D_CBLEND), alpha = R(m, RV_RB3D_ABLEND);
    if (!(rgb & RV_BLEND_ENABLE)) {
        return rgb == 0 && alpha == 0;
    }
    if ((rgb & 0xfff) != 7 || alpha & 0xfff) {
        return false;
    }
    unsigned b[2] = {rgb, alpha};
    for (unsigned i = 0; i < 2; i++) {
        unsigned f = (b[i] >> 12) & 15, s = (b[i] >> 16) & 255, d = b[i] >> 24;
        if (f > 7 || s < 32 || s > 46 || d < 32 || d > 46) {
            return false;
        }
    }
    return true;
}
/*
 * Validate the actual VAP output packet and RS interpolation instructions.
 * Unsupported formats/swizzles or oversized destinations fail explicitly.
 */
static bool rs_valid(RVModel *m)
{
    bool r500 = rv_r500(m);
    unsigned ip = r500 ? RV_R500_RS_IP : RV_R300_RS_IP,
             ins = r500 ? RV_R500_RS_INST : RV_R300_RS_INST;
    uint32_t fmt = R(m, RV_OUT_FMT1),
             fmt0 = R(m, RV_OUT_FMT0) & ~RV_OUT_POINT_SIZE;
    unsigned nc = color_slots(m);
    if (!fmt && !nc) {
        return fmt0 == (RV_OUT_POS | RV_OUT_COLOR0) &&
               R(m, RV_RS_COUNT) == (RV_RS_HIRES | (1u << 7)) &&
               !R(m, RV_RS_INST_COUNT) && !R(m, ip) &&
               R(m, ins) == (r500 ? 1u << 16 : 1u << 14);
    }
    unsigned nt = 0;
    uint32_t expect = 0;
    while (nt < RV_RS_MAX_TEX && ((fmt >> (3 * nt)) & 7) == 4) {
        expect |= 4u << (3 * nt);
        nt++;
    }
    if (fmt != expect || nc + nt > RV_RS_MAX_VARYINGS ||
        fmt0 != (RV_OUT_POS | (((1u << nc) - 1) << 1)) ||
        R(m, RV_RS_COUNT) !=
            (RV_RS_HIRES | RV_RS_TEX_COUNT(nt) | RV_RS_COLOR_COUNT(nc))) {
        return false;
    }
    unsigned count = R(m, RV_RS_INST_COUNT) + 1, used = 0;
    if (count != (nt > nc ? nt : nc)) {
        return false;
    }
    for (unsigned i = 0; i < count; i++) {
        unsigned w = R(m, ins + 4 * i), ei = 0, ew = 0;
        if (i < nt) {
            ei = r500 ? RV_RS_R500_TEX_IP(i) : RV_RS_R300_TEX_IP(i);
            if (w & (r500 ? 1u << 4 : 1u << 3)) {
                unsigned dst = (w >> (r500 ? 5 : 6)) & (r500 ? 127 : 31);
                if (dst >= RV_RS_MAX_VARYINGS || (used & (1u << dst))) {
                    return false;
                }
                used |= 1u << dst;
                ew = r500 ? RV_RS_R500_TEX_ROUTE(i, dst)
                          : RV_RS_R300_TEX_ROUTE(i, dst);
            } else {
                ew = i;
            }
        }
        if (i < nc) {
            unsigned dst = (w >> (r500 ? 18 : 17)) & (r500 ? 127 : 31);
            if (dst >= RV_RS_MAX_VARYINGS || (used & (1u << dst))) {
                return false;
            }
            used |= 1u << dst;
            ei |= r500 ? RV_RS_R500_COLOR_IP(i) : RV_RS_R300_COLOR_IP(i);
            ew |= r500 ? RV_RS_R500_COLOR_ROUTE(i, dst)
                       : RV_RS_R300_COLOR_ROUTE(i, dst);
        }
        if (R(m, ip + 4 * i) != ei || w != ew) {
            return false;
        }
    }
    return true;
}
/*
 * R5xx Acceleration rev1.5 §§10.4.8 and 10.8.3: 4x4 pixels
 * use eight 32-byte cache words, sample-major. Cache-block Y bit 2
 * interleaves adjacent block rows, with R420+ odd-X sample-pair swap.
 * The document stops at cache-word granularity; row-major dwords inside
 * each sample block are the model's convention, NOT a claim of verified
 * raw per-texel hardware addressing. Native CB/ZB operations and
 * hardware resolve never expose that dword permutation to the guest.
 */
static uint64_t aa_offset(RVModel *m, unsigned pitch, unsigned x, unsigned y,
                          unsigned sample)
{
    unsigned block_x = x >> 2, block_y = y >> 2;
    unsigned word = 2 * sample + ((y & 3) >> 1);
    if (rv_r500(m) && (block_x & 1)) {
        word ^= 4;
    }
    return 32ULL * (8 * (2 * block_x + (block_y & 1)) +
                    16ULL * (y >> 3) * (pitch >> 2) + word) +
           4 * ((y & 1) * 4 + (x & 3));
}
/*
 * D16 AA guest storage is opaque. AMD section 2 describes the
 * native 16bpp 8x2 microtile and 64x16 macrotile; the raw ordering of
 * 4 AA samples in those tiles is unpublished for the Z cache. Use a
 * bijective sample-major emulator convention within each microtile.
 * No ICD upload, sampling, copy or layout query relies on this packing;
 * only the emulated native ZB sees it. Uniform fills are invariant.
 */
static uint64_t aa_z16_offset(unsigned pitch, unsigned x, unsigned y,
                              unsigned sample)
{
    uint64_t macro = (uint64_t)(y >> 4) * (pitch >> 6) + (x >> 6);
    unsigned micro = ((y & 15) >> 1) * 8 + ((x & 63) >> 3);
    return macro * 8192 + micro * 128 + sample * 32 +
           2 * ((y & 1) * 8 + (x & 7));
}
static unsigned sample_mask(Target *t, unsigned x, unsigned y)
{
    unsigned q = (x & 1) | ((y & 1) << 1);
    return (R(t->m, RV_SC_SCREENDOOR) >> (6 * q)) &
           (t->samples == 4 && !t->resolve ? 15 : 1);
}
static void sample_location(Target *t, unsigned sample, double *x, double *y)
{
    if (t->samples == 1 || t->resolve) {
        *x = *y = .5;
        return;
    }
    unsigned pos =
        R(t->m, sample < 3 ? RV_GB_MSPOS0 : RV_GB_MSPOS1) >> (8 * (sample % 3));
    unsigned pixels = R(t->m, RV_GB_TILE_CONFIG) & (1u << 16) ? 16 : 12;
    *x = (pos & 15) / (double)pixels;
    *y = ((pos >> 4) & 15) / (double)pixels;
}
static bool target_init(RVModel *m, Target *t)
{
    unsigned off = rv_r500(m) ? 0 : RV_R300_SCISSORS_OFFSET;
    uint32_t tl = R(m, RV_SC_TL), br = R(m, RV_SC_BR), ctl = R(m, RV_RB3D_CCTL),
             mask = R(m, RV_RB3D_MASK);
    unsigned aa = R(m, RV_GB_AA_CONFIG), resolve = R(m, RV_RB3D_AARESOLVE_CTL);
    if ((aa && aa != RV_AA_4X) ||
        (resolve && (aa != RV_AA_4X ||
                     resolve != (RV_AA_RESOLVE | RV_AA_ALPHA_AVERAGE))) ||
        (aa && R(m, RV_GB_Z_PEQ_CONFIG))) {
        return false;
    }
    t->samples = aa ? 4 : 1;
    t->resolve = !!resolve;
    if (!rs_valid(m) || R(m, RV_GB_ENABLE) || R(m, RV_TX_ENABLE) > 0xffffu ||
        ctl & ~(RV_RB_NO_WRITE_COMPRESSION | RV_RB_INDEPENDENT_MASK |
                RV_RB_INDEPENDENT_FORMAT) ||
        (!rv_r500(m) &&
         (ctl & (RV_RB_INDEPENDENT_FORMAT | RV_RB_INDEPENDENT_MASK))) ||
        !blend_state_valid(m) || R(m, RV_RB3D_ROP) & 4 ||
        R(m, RV_FG_ALPHA) & (1u << 11) || R(m, RV_VAP_STATUS) & (1u << 8) ||
        R(m, RV_PVS_FLOW) || mask & ~0xffffu || (R(m, RV_RB3D_DITHER) & ~5u) ||
        R(m, RV_SC_CLIP_RULE) != 0xffff || (R(m, RV_SU_CULL) & ~7u) ||
        (R(m, RV_SU_POLYOFFSET) & ~3u)) {
        return false;
    }
    t->x0 = (int)(tl & 8191) - (int)off;
    t->y0 = (int)((tl >> 13) & 8191) - (int)off;
    t->x1 = (int)(br & 8191) - (int)off;
    t->y1 = (int)((br >> 13) & 8191) - (int)off;
    t->m = m;
    if (t->x0 < 0 || t->y0 < 0 || t->x1 < t->x0 || t->y1 < t->y0 ||
        t->y1 >= 4096 || t->x1 >= 4096) {
        return false;
    }
    uint64_t bounds[RV_MAX_RTS] = {0};
    /*
     * Distinct colors use one CB write per shader packet color, and
     * US_OUT_FMT selects the number of contiguous active outputs.
     * Replication (NUM_MULTIWRITES>1) is a separate mode we don't use.
     */
    for (unsigned i = 0; i < RV_MAX_RTS; i++) {
        unsigned of = R(m, RV_US_OUT_FMT0 + 4 * i);
        if (of == 15u) {
            continue;
        }
        if (of & ~0xff1fu || i != t->ncolors) {
            return false;
        }
        unsigned pitch = R(m, RV_RB3D_PITCH + 4 * i),
                 format = pitch & (15u << 21);
        if (pitch & ~(0x3ffeu | 15u << 21)) {
            return false;
        }
        if (i && !(ctl & RV_RB_INDEPENDENT_FORMAT)) {
            format = t->color[0].format;
        }
        ColorTarget *c = &t->color[i];
        c->format = format;
        c->pitch = pitch & 0x3ffe;
        c->mask = (mask >> (ctl & RV_RB_INDEPENDENT_MASK ? 4 * i : 0)) & 15;
        /*
         * US_OUT_FMT selects float writeback width/packing independently
         * from CB pitch format, using the native r300g format pairs.
         */
        unsigned outformat = of & 31;
        switch (outformat) {
        case 0:
            switch (format) {
            case RV_COLOR_ARGB8888:
                c->bpp = 4;
                break;
            case RV_COLOR_I8:
                c->bpp = 1;
                break;
            case RV_COLOR_UV88:
            case RV_COLOR_RGB565:
            case RV_COLOR_ARGB1555:
                c->bpp = 2;
                break;
            default:
                return false;
            }
            break;
        case RV_OUT_C4_10:
            if (format != RV_COLOR_ARGB2101010 || !rv_r500(m)) {
                return false;
            }
            c->bpp = 4;
            break;
        case RV_OUT_C16F:
            if (format != RV_COLOR_UV88) {
                return false;
            }
            c->bpp = 2;
            break;
        case RV_OUT_C216F:
        case RV_OUT_C32F:
            if (format != RV_COLOR_ARGB8888) {
                return false;
            }
            c->bpp = 4;
            break;
        case RV_OUT_C416F:
        case RV_OUT_C232F:
            if (format != RV_COLOR_ARGB16161616) {
                return false;
            }
            c->bpp = 8;
            break;
        case RV_OUT_C432F:
            if (format != RV_COLOR_ARGB32323232) {
                return false;
            }
            c->bpp = 16;
            break;
        default:
            return false;
        }
        if (outformat >= RV_OUT_C16F &&
            (R(m, RV_RB3D_CBLEND) & RV_BLEND_ENABLE)) {
            if (!rv_r500(m) || outformat != RV_OUT_C416F) {
                return false;
            }
            for (unsigned a = 0; a < 2; a++) {
                unsigned f =
                    (R(m, a ? RV_RB3D_ABLEND : RV_RB3D_CBLEND) >> 12) & 7;
                if (f == 0 || f == 2 || f == 6) {
                    return false;
                }
            }
        }
        if (c->pitch <= (unsigned)t->x1 ||
            (aa &&
             (c->bpp != 4 || c->pitch % 4 || format != RV_COLOR_ARGB8888)) ||
            R(m, RV_RB3D_OFFSET + 4 * i) & 31) {
            return false;
        }
        c->base = R(m, RV_RB3D_OFFSET + 4 * i);
        uint64_t end = aa ? (uint64_t)c->pitch * ((t->y1 + 8) & ~7u) * 16
                          : ((uint64_t)t->y1 * c->pitch + t->x1 + 1) * c->bpp;
        bounds[i] = (c->mask || resolve) ? end : c->bpp;
        for (unsigned k = 0; k < i; k++) {
            if (c->base <= t->color[k].base
                    ? t->color[k].base - c->base < bounds[i]
                    : c->base - t->color[k].base < bounds[k]) {
                return false;
            }
        }
        t->ncolors++;
    }
    if (!t->ncolors) {
        return false;
    }
    if (t->resolve) {
        unsigned rp = R(m, RV_RB3D_AARESOLVE_PITCH);
        if (t->ncolors != 1 || rp & ~0x3ffeu || rp <= (unsigned)t->x1 ||
            R(m, RV_RB3D_AARESOLVE_OFFSET) & 31 ||
            R(m, RV_ZB_CNTL) || R(m, RV_RB3D_CBLEND) || mask != 15) {
            return false;
        }
        t->resolve_base = R(m, RV_RB3D_AARESOLVE_OFFSET);
        uint64_t dstlen = 4ULL * ((uint64_t)t->y1 * rp + t->x1 + 1),
                 base = t->color[0].base;
        if (base <= t->resolve_base ? t->resolve_base - base < bounds[0]
                                    : base - t->resolve_base < dstlen) {
            return false;
        }
        t->resolve_pitch = rp;
    }
    unsigned zb = R(m, RV_ZB_CNTL);
    if (zb & ~(7u | RV_ZB_FRONT_BACK | (rv_r500(m) ? RV_ZB_REFMASK_BF : 0))) {
        return false;
    }
    if (zb & 7) {
        uint32_t zpitch = R(m, RV_ZB_DEPTHPITCH);
        if (aa) {
            if ((zpitch & RV_AA_Z_TILE) != RV_AA_Z_TILE) {
                return false;
            }
            zpitch &= ~RV_AA_Z_TILE;
        }
        t->z16 = R(m, RV_ZB_FORMAT) == RV_ZB_FORMAT_D16;
        if ((aa && t->z16 && zpitch % 64) ||
            (!t->z16 && R(m, RV_ZB_FORMAT) != RV_ZB_FORMAT_D24S8) ||
            (t->z16 && (zb & RV_ZB_STENCIL_ENABLE)) || R(m, RV_ZB_ZTOP) ||
            R(m, RV_ZB_BW_CNTL) || zpitch & ~0x3ffcu ||
            zpitch <= (unsigned)t->x1 || R(m, RV_ZB_DEPTHOFFSET) & 31) {
            return false;
        }
        t->zbase = R(m, RV_ZB_DEPTHOFFSET);
        t->zpitch = zpitch;
    }
    return true;
}
static bool zs_cmp(unsigned f, unsigned a, unsigned b)
{
    switch (f & 7) {
    case 0:
        return false;
    case 1:
        return a < b;
    case 2:
        return a <= b;
    case 3:
        return a == b;
    case 4:
        return a >= b;
    case 5:
        return a > b;
    case 6:
        return a != b;
    default:
        return true;
    }
}
static unsigned stencil_op(unsigned op, unsigned old, unsigned ref)
{
    switch (op & 7) {
    case 0:
        return old;
    case 1:
        return 0;
    case 2:
        return ref;
    case 3:
        return old == 255 ? 255 : old + 1;
    case 4:
        return old ? old - 1 : 0;
    case 5:
        return old ^ 255;
    case 6:
        return (old + 1) & 255;
    default:
        return (old - 1) & 255;
    }
}
static bool depth_stencil(Target *t, int x, int y, unsigned sample, float z,
                          bool front)
{
    RVModel *m = t->m;
    unsigned ctrl = R(m, RV_ZB_CNTL), f = R(m, RV_ZB_ZSTENCILCNTL);
    if (!(ctrl & 7)) {
        return true;
    }
    uint64_t addr =
        t->zbase +
        (t->samples == 4 ? (t->z16 ? aa_z16_offset(t->zpitch, x, y, sample)
                                   : aa_offset(m, t->zpitch, x, y, sample))
                         : (t->z16 ? 2 : 4) * ((uint64_t)y * t->zpitch + x));
    uint8_t p[RV_DWORD_BYTES];
    unsigned bytes = t->z16 ? 2 : 4;
    if (!rv_mc_read(m, addr, p, bytes)) {
        t->fault = true;
        return false;
    }
    if (t->z16) {
        unsigned old = (unsigned)p[0] | (unsigned)p[1] << 8,
                 zd = (unsigned)(sat(z) * 65535.0 + .5);
        bool pass = !(ctrl & RV_ZB_DEPTH_ENABLE) || zs_cmp(f, zd, old);
        if (pass && (ctrl & RV_ZB_DEPTH_WRITE)) {
            p[0] = zd;
            p[1] = zd >> 8;
            t->fault |= !rv_mc_write(m, addr, p, bytes);
        }
        return pass;
    }
    uint32_t old = u32(p), zd = (uint32_t)(sat(z) * 16777215.0 + .5);
    unsigned st = old & 255u;
    bool back = !front && (ctrl & RV_ZB_FRONT_BACK);
    unsigned s = back ? 15 : 3,
             refmask = R(m, back && (ctrl & RV_ZB_REFMASK_BF)
                                ? RV_R500_ZB_STENCILREFMASK_BF
                                : RV_ZB_STENCILREFMASK);
    unsigned ref = refmask & 255, cm = (refmask >> 8) & 255,
             wm = (refmask >> 16) & 255;
    bool sp =
        !(ctrl & RV_ZB_STENCIL_ENABLE) || zs_cmp(f >> s, ref & cm, st & cm);
    bool zp = !(ctrl & RV_ZB_DEPTH_ENABLE) || zs_cmp(f, zd, old >> 8);
    if (ctrl & RV_ZB_STENCIL_ENABLE) {
        p[0] = (st & ~wm) | (stencil_op(f >> (s + (!sp  ? 3
                                                   : zp ? 6
                                                        : 9)),
                                        st, ref) &
                             wm);
    }
    if (sp && zp && (ctrl & RV_ZB_DEPTH_WRITE)) {
        p[1] = zd;
        p[2] = zd >> 8;
        p[3] = zd >> 16;
    }
    if ((ctrl & RV_ZB_STENCIL_ENABLE) ||
        (sp && zp && (ctrl & RV_ZB_DEPTH_WRITE))) {
        t->fault |= !rv_mc_write(m, addr, p, bytes);
    }
    return sp && zp;
}
static float blend_factor(unsigned factor, unsigned k, const float s[4],
                          const float d[4], const float c[4])
{
    switch (factor) {
    case 32:
        return 0;
    case 33:
        return 1;
    case 34:
        return s[k];
    case 35:
        return 1 - s[k];
    case 36:
        return d[k];
    case 37:
        return 1 - d[k];
    case 38:
        return s[3];
    case 39:
        return 1 - s[3];
    case 40:
        return d[3];
    case 41:
        return 1 - d[3];
    case 42:
        return k == 3 ? 1 : fminf(s[3], 1 - d[3]);
    case 43:
        return c[k];
    case 44:
        return 1 - c[k];
    case 45:
        return c[3];
    case 46:
        return 1 - c[3];
    default:
        return 0;
    }
}
static float blend(unsigned ctrl, unsigned k, const float s[4],
                   const float d[4], const float c[4])
{
    unsigned op = (ctrl >> 12) & 7;
    if (op == 4) {
        return fminf(s[k], d[k]);
    }
    if (op == 5) {
        return fmaxf(s[k], d[k]);
    }
    float a = s[k] * blend_factor((ctrl >> 16) & 63, k, s, d, c),
          b = d[k] * blend_factor((ctrl >> 24) & 63, k, s, d, c);
    float v = (op == 2 || op == 3)   ? a - b
              : (op == 6 || op == 7) ? b - a
                                     : a + b;
    return op & 1 ? v : sat(v);
}
/*
 * Native RB float output conversion: don't clamp to normalized
 * color range; preserve float32 bits and round float16 to nearest even.
 */
static uint16_t color_half(float f)
{
    uint32_t x;
    memcpy(&x, &f, 4);
    unsigned sign = (x >> 16) & 0x8000, exp = (x >> 23) & 255,
             frac = x & 0x7fffff;
    if (exp == 255) {
        return sign | 0x7c00 | (frac ? 0x200 : 0);
    }
    int e = (int)exp - 112;
    if (e >= 31) {
        return sign | 0x7c00;
    }
    if (e <= 0) {
        if (e < -10) {
            return sign;
        }
        frac |= 0x800000;
        unsigned shift = 14 - e, lower = frac & ((1u << shift) - 1),
                 half = 1u << (shift - 1);
        return sign |
               ((frac >> shift) +
                (lower > half || (lower == half && ((frac >> shift) & 1))));
    }
    unsigned half = (e << 10) | (frac >> 13), lower = frac & 8191;
    return sign | (half + (lower > 4096 || (lower == 4096 && (half & 1))));
}
static void color_write(Target *t, unsigned rt, int x, int y, unsigned sample,
                        RVVec out)
{
    RVModel *m = t->m;
    ColorTarget *c = &t->color[rt];
    if (!c->mask) {
        return;
    }
    uint64_t addr =
        c->base + (t->samples == 4 ? aa_offset(m, c->pitch, x, y, sample)
                                   : c->bpp * ((uint64_t)y * c->pitch + x));
    unsigned fmt = R(m, RV_US_OUT_FMT0 + 4 * rt), mask = c->mask,
             dither = R(m, RV_RB3D_DITHER);
    unsigned of = fmt & 31;
    uint8_t px[RV_TEXEL_MAX_BYTES];
    if (!rv_mc_read(m, addr, px, c->bpp)) {
        t->fault = true;
        return;
    }
    if (of >= RV_OUT_C16F) {
        unsigned bytes = of <= RV_OUT_C416F ? 2 : 4, n = c->bpp / bytes;
        float src[4] = {0}, dst[4] = {0}, constant[4] = {0};
        unsigned rgb = R(m, RV_RB3D_CBLEND), alpha = R(m, RV_RB3D_ABLEND);
        if (rgb & RV_BLEND_ENABLE) {
            for (unsigned j = 0; j < 4; j++) {
                unsigned sw = (fmt >> (8 + 2 * j)) & 3;
                src[j] = out.v[sw ? sw - 1 : 3];
                uint16_t u;
                memcpy(&u, px + 2 * j, 2);
                dst[j] = half_float(u);
                unsigned reg =
                    R(m, j < 2 ? RV_R500_BLEND_GB : RV_R500_BLEND_AR);
                constant[j] = half_float((reg >> ((j & 1) * 16)) & 65535);
            }
        }
        for (unsigned j = 0; j < n; j++) {
            unsigned channel = of == RV_OUT_C232F ? 2 * j : j;
            unsigned enable = n == 1 ? 15 : n == 2 ? (j ? 9 : 6) : 1u << j;
            if (!(mask & enable)) {
                continue;
            }
            unsigned sw = (fmt >> (8 + 2 * channel)) & 3;
            float v = out.v[sw ? sw - 1 : 3];
            if (rgb & RV_BLEND_ENABLE) {
                v = blend(j == 3 && (rgb & RV_BLEND_SEPARATE_ALPHA) ? alpha
                                                                    : rgb,
                          j, src, dst, constant);
            }
            if (bytes == 2) {
                uint16_t half = color_half(v);
                memcpy(px + 2 * j, &half, 2);
            } else {
                memcpy(px + 4 * j, &v, 4);
            }
        }
        t->fault |= !rv_mc_write(m, addr, px, c->bpp);
        return;
    }
    float src[4], dst[4] = {0, 0, 0, 1}, constant[4];
    /*
     * Describe storage using physical ROP channels (C0..C3). For I8 and
     * UV88, hardware writes C2 and C2/C0 respectively. Packed formats use
     * the documented ARGB fields.
     */
    unsigned bits[4] = {8, 8, 8, 8}, shift[4] = {0, 8, 16, 24};
    switch (c->format) {
    case RV_COLOR_I8:
        bits[0] = bits[1] = bits[3] = 0;
        shift[2] = 0;
        break;
    case RV_COLOR_UV88:
        bits[1] = bits[3] = 0;
        shift[2] = 0;
        shift[0] = 8;
        break;
    case RV_COLOR_RGB565:
        bits[0] = bits[2] = 5;
        bits[1] = 6;
        bits[3] = 0;
        shift[1] = 5;
        shift[2] = 11;
        break;
    case RV_COLOR_ARGB2101010:
        bits[0] = bits[1] = bits[2] = 10;
        bits[3] = 2;
        shift[1] = 10;
        shift[2] = 20;
        shift[3] = 30;
        break;
    case RV_COLOR_ARGB1555:
        bits[0] = bits[1] = bits[2] = 5;
        bits[3] = 1;
        shift[1] = 5;
        shift[2] = 10;
        shift[3] = 15;
        break;
    }
    uint32_t packed = 0;
    for (unsigned j = 0; j < c->bpp; j++) {
        packed |= (uint32_t)px[j] << (8 * j);
    }
    for (unsigned j = 0; j < 4; j++) {
        unsigned s = (fmt >> (8 + 2 * j)) & 3;
        src[j] = sat(out.v[s == 0 ? 3 : s - 1]);
        if (bits[j]) {
            unsigned max = (1u << bits[j]) - 1;
            dst[j] = ((packed >> shift[j]) & max) / (float)max;
        }
        if (rv_r500(m)) {
            unsigned reg =
                R(m, (j == 0 || j == 1) ? RV_R500_BLEND_GB : RV_R500_BLEND_AR);
            constant[j] = ((reg >> ((j & 1) * 16)) & 1023) / 1023.f;
        } else {
            constant[j] =
                ((R(m, RV_R300_BLEND_COLOR) >> (8 * j)) & 255) / 255.f;
        }
    }
    unsigned rgb = R(m, RV_RB3D_CBLEND), alpha = R(m, RV_RB3D_ABLEND);
    for (unsigned j = 0; j < 4; j++) {
        if (!bits[j] || !(mask & (1u << j))) {
            continue;
        }
        unsigned max = (1u << bits[j]) - 1;
        float v =
            sat(rgb & RV_BLEND_ENABLE
                    ? blend(j == 3 && (rgb & RV_BLEND_SEPARATE_ALPHA) ? alpha
                                                                      : rgb,
                            j, src, dst, constant)
                    : src[j]) *
            max;
        packed =
            (packed & ~(max << shift[j])) |
            ((uint32_t)floorf(v + ((dither & (j == 3 ? 4 : 1)) ? .5f : 0.f))
             << shift[j]);
    }
    for (unsigned j = 0; j < c->bpp; j++) {
        px[j] = packed >> (8 * j);
    }
    t->fault |= !rv_mc_write(m, addr, px, c->bpp);
}
/*
 * Coverage and depth are per-sample. With sample shading disabled the
 * native pixel shader evaluates only once per covered fragment, at the
 * pixel center; each covered sample then passes through Z/S and RB.
 */
static bool pixel_samples(Target *t, int x, int y,
                          const RVVec varying[RV_RS_MAX_VARYINGS],
                          const float z[4], bool front, const FSGrad *g,
                          unsigned coverage)
{
    RVModel *m = t->m;
    if (x < t->x0 || y < t->y0 || x > t->x1 || y > t->y1) {
        return true;
    }
    coverage &= sample_mask(t, x, y);
    if (!coverage) {
        return true;
    }
    if (t->resolve) {
        /*
         * Section 10.8.2: ignore FS output, read only this pixel's samples,
         * gamma=1 and alpha-averaging explicitly selected by the driver.
         */
        unsigned sum[4] = {0};
        uint8_t p[RV_DWORD_BYTES];
        for (unsigned s = 0; s < 4; s++) {
            if (!rv_mc_read(m, t->color[0].base +
                            aa_offset(m, t->color[0].pitch, x, y, s),
                            p, sizeof(p))) {
                return false;
            }
            for (unsigned k = 0; k < 4; k++) {
                sum[k] += p[k];
            }
        }
        for (unsigned k = 0; k < 4; k++) {
            p[k] = (sum[k] + 2) / 4;
        }
        return rv_mc_write(m, t->resolve_base +
                           4ULL * ((uint64_t)y * t->resolve_pitch + x),
                           p, sizeof(p));
    }
    FSOutputs out;
    if (!(rv_r500(m) ? fs500(m, varying, g, &out)
                     : fs300(m, varying, g, &out))) {
        return false;
    }
    if (out.killed) {
        return true;
    }
    for (unsigned s = 0; s < t->samples; s++) {
        if ((coverage & (1u << s)) && depth_stencil(t, x, y, s, z[s], front)) {
            R(m, RV_ZB_ZPASS_DATA)++;
            for (unsigned rt = 0; rt < t->ncolors; rt++) {
                if (out.wrote[rt]) {
                    color_write(t, rt, x, y, s, out.color[rt]);
                }
            }
        }
    }
    return !t->fault;
}
static bool pixel(Target *t, int x, int y,
                  const RVVec varying[RV_RS_MAX_VARYINGS], float z, bool front,
                  const FSGrad *g)
{
    float depth[4] = {z, z, z, z};
    return pixel_samples(t, x, y, varying, depth, front, g, 1);
}
/*
 * Antisymmetric expanded edge equation: reversing an exactly shared
 * edge negates the same terms, eliminating floating cancellation gaps
 * between triangles when a rational subsample lies on their diagonal.
 */
static double edge(Vertex a, Vertex b, double x, double y)
{
    return (((double)b.x - a.x) * y - ((double)b.y - a.y) * x) +
           ((double)b.y * a.x - (double)b.x * a.y);
}
static bool top_left(Vertex a, Vertex b)
{
    return b.y < a.y || (a.y == b.y && b.x > a.x);
}
static bool triangle(Target *t, Vertex a, Vertex b, Vertex c)
{
    double area = edge(a, b, c.x, c.y);
    if (area == 0) {
        return true;
    }
    unsigned cull = R(t->m, RV_SU_CULL), flat = flat_routes(t->m);
    /* Positive signed area is clockwise on the upper-left framebuffer. */
    bool front = (area > 0) == !!(cull & RV_FRONT_CW);
    if (cull & (front ? RV_CULL_FRONT : RV_CULL_BACK)) {
        return true;
    }
    if (area < 0) {
        Vertex tmp = b;
        b = c;
        c = tmp;
        area = -area;
    }
    double bias = 0;
    if (R(t->m, RV_SU_POLYOFFSET) & (front ? 1 : 2)) {
        double dzdx = ((b.z - a.z) * ((double)c.y - a.y) -
                       (c.z - a.z) * ((double)b.y - a.y)) /
                      area;
        double dzdy = (((double)b.x - a.x) * (c.z - a.z) -
                       ((double)c.x - a.x) * (b.z - a.z)) /
                      area;
        float scale = fp32(
            R(t->m, front ? RV_SU_POLY_FRONT_SCALE : RV_SU_POLY_BACK_SCALE));
        float units = fp32(
            R(t->m, front ? RV_SU_POLY_FRONT_OFFSET : RV_SU_POLY_BACK_OFFSET));
        if (!isfinite(scale) || !isfinite(units)) {
            return false;
        }
        bias = fmax(fabs(dzdx), fabs(dzdy)) * (scale / 12.) +
               units / (t->z16 ? 4. * 65535. : 2. * 16777215.);
    }
    int x0 = (int)fmaxf(t->x0, floorf(fminf(a.x, fminf(b.x, c.x))));
    int y0 = (int)fmaxf(t->y0, floorf(fminf(a.y, fminf(b.y, c.y))));
    int x1 = (int)fminf(t->x1, ceilf(fmaxf(a.x, fmaxf(b.x, c.x))));
    int y1 = (int)fminf(t->y1, ceilf(fmaxf(a.y, fmaxf(b.y, c.y))));
    for (int y = y0; y <= y1; y++) {
        for (int x = x0; x <= x1; x++) {
            unsigned coverage = 0;
            float depth[4] = {0};
            for (unsigned s = 0; s < (t->resolve ? 1 : t->samples); s++) {
                double dx, dy;
                sample_location(t, s, &dx, &dy);
                double sa = edge(b, c, x + dx, y + dy),
                       sb = edge(c, a, x + dx, y + dy),
                       sc = edge(a, b, x + dx, y + dy);
                if (sa < 0 || sb < 0 || sc < 0 ||
                    (sa == 0 && !top_left(b, c)) ||
                    (sb == 0 && !top_left(c, a)) ||
                    (sc == 0 && !top_left(a, b))) {
                    continue;
                }
                coverage |= 1u << s;
                depth[s] =
                    (float)((sa * a.z + sb * b.z + sc * c.z) / area + bias);
            }
            if (!coverage) {
                continue;
            }
            double ea = edge(b, c, x + .5, y + .5),
                   eb = edge(c, a, x + .5, y + .5),
                   ec = edge(a, b, x + .5, y + .5);
            RVVec varying[RV_RS_MAX_VARYINGS];
            double aw = ea / a.w, bw = eb / b.w, cw = ec / c.w,
                   sum = aw + bw + cw;
            for (unsigned i = 0; i < RV_RS_MAX_VARYINGS; i++) {
                for (unsigned j = 0; j < 4; j++) {
                    varying[i].v[j] = flat & (1u << i)
                                          ? a.varying[i].v[j]
                                          : (float)((aw * a.varying[i].v[j] +
                                                     bw * b.varying[i].v[j] +
                                                     cw * c.varying[i].v[j]) /
                                                    sum);
                }
            }
            FSGrad grad = {0};
            const FSGrad *g = NULL;
            if (R(t->m, RV_TX_ENABLE)) {
                /*
                 * Each native TEX can have different coordinate routes and
                 * image dimensions. Interpolate neighboring pixel centers once;
                 * preserve per-register unscaled gradients for all independent
                 * samples.
                 */
                g = &grad;
                for (unsigned dir = 0; dir < 2; dir++) {
                    double pa =
                        (ea + (dir ? (double)c.x - b.x : (double)b.y - c.y)) /
                        a.w;
                    double pb =
                        (eb + (dir ? (double)a.x - c.x : (double)c.y - a.y)) /
                        b.w;
                    double pc =
                        (ec + (dir ? (double)b.x - a.x : (double)a.y - b.y)) /
                        c.w;
                    double d = pa + pb + pc;
                    if (d == 0) {
                        continue;
                    }
                    RVVec *dst = dir ? grad.dy : grad.dx;
                    for (unsigned r = 0; r < RV_RS_MAX_VARYINGS; r++) {
                        for (unsigned j = 0; j < 4; j++) {
                            dst[r].v[j] =
                                flat & (1u << r)
                                    ? 0.f
                                    : (float)((pa * a.varying[r].v[j] +
                                               pb * b.varying[r].v[j] +
                                               pc * c.varying[r].v[j]) /
                                                  d -
                                              varying[r].v[j]);
                        }
                    }
                }
            }
            if (!pixel_samples(t, x, y, varying, depth, front, g, coverage)) {
                return false;
            }
        }
    }
    return true;
}
static bool clipped_triangle(Target *t, Vertex a, Vertex b, Vertex c)
{
    Vertex p[16] = {a, b, c}, q[16];
    unsigned n = 3;
    flat_primitive(t->m, p, 3,
                   (R(t->m, RV_GA_COLOR) & RV_GA_PROVOKE_SECOND) ? 1 : 0);
    bool dx = !!(R(t->m, RV_VAP_CNTL) & RV_DX_CLIP);
    for (unsigned plane = 0; plane < 6 && n; plane++) {
        unsigned k = 0;
        for (unsigned i = 0; i < n; i++) {
            Vertex u = p[i], v = p[(i + 1) % n];
            double du = distance(u, plane, dx), dv = distance(v, plane, dx);
            if (du >= 0) {
                if (k >= 16) {
                    return false;
                }
                q[k++] = u;
            }
            if ((du < 0 && dv > 0) || (du > 0 && dv < 0)) {
                if (k >= 16) {
                    return false;
                }
                q[k++] = interpolate(u, v, du / (du - dv));
            }
        }
        n = k;
        memcpy(p, q, n * sizeof(*p));
    }
    if (n < 3) {
        return true;
    }
    for (unsigned i = 0; i < n; i++) {
        if (p[i].w <= 0) {
            return true;
        }
        if (!viewport(t->m, &p[i])) {
            return false;
        }
    }
    for (unsigned i = 1; i + 1 < n; i++) {
        if (!triangle(t, p[0], p[i], p[i + 1])) {
            return false;
        }
    }
    return true;
}
/*
 * GA line end type SQR: horizontal/vertical end caps selected by
 * major axis. The functional model covers native sixth-pixel aliased widths,
 * with perspective-correct interpolators and half-open endpoints.
 */
static bool clipped_line(Target *t, Vertex a, Vertex b)
{
    unsigned flat = flat_routes(t->m);
    Vertex initial[2] = {a, b};
    flat_primitive(t->m, initial, 2, 0);
    a = initial[0];
    b = initial[1];
    bool dx = !!(R(t->m, RV_VAP_CNTL) & RV_DX_CLIP);
    for (unsigned plane = 0; plane < 6; plane++) {
        double da = distance(a, plane, dx), db = distance(b, plane, dx);
        if (da < 0 && db < 0) {
            return true;
        }
        if (da < 0) {
            a = interpolate(a, b, da / (da - db));
        } else if (db < 0) {
            b = interpolate(a, b, da / (da - db));
        }
    }
    if (a.w <= 0 || b.w <= 0) {
        return true;
    }
    if (!viewport(t->m, &a) || !viewport(t->m, &b)) {
        return false;
    }
    double vx = (double)b.x - a.x, vy = (double)b.y - a.y;
    bool major_x = fabs(vx) >= fabs(vy);
    double major = major_x ? vx : vy;
    if (major == 0) {
        return true;
    }
    double half = (R(t->m, RV_GA_LINE_CNTL) & 65535) / 12.0;
    int x0 = (int)fmax(t->x0, floor(fmin(a.x, b.x) - half)),
        x1 = (int)fmin(t->x1, ceil(fmax(a.x, b.x) + half));
    int y0 = (int)fmax(t->y0, floor(fmin(a.y, b.y) - half)),
        y1 = (int)fmin(t->y1, ceil(fmax(a.y, b.y) + half));
    for (int y = y0; y <= y1; y++) {
        for (int x = x0; x <= x1; x++) {
            unsigned coverage = 0;
            float depth[4] = {0};
            for (unsigned s = 0; s < t->samples; s++) {
                double sx, sy;
                sample_location(t, s, &sx, &sy);
                double u = (major_x ? x + sx - a.x : y + sy - a.y) / major;
                double delta =
                    major_x ? y + sy - (a.y + u * vy) : x + sx - (a.x + u * vx);
                if (u < 0 || u >= 1 || delta < -half || delta >= half) {
                    continue;
                }
                coverage |= 1u << s;
                depth[s] = (float)((1 - u) * a.z + u * b.z);
            }
            if (!coverage) {
                continue;
            }
            double u = (major_x ? x + .5 - a.x : y + .5 - a.y) / major;
            double aw = (1 - u) / a.w, bw = u / b.w;
            RVVec varying[RV_RS_MAX_VARYINGS];
            for (unsigned i = 0; i < RV_RS_MAX_VARYINGS; i++) {
                for (unsigned k = 0; k < 4; k++) {
                    varying[i].v[k] = flat & (1u << i)
                                          ? a.varying[i].v[k]
                                          : (float)((aw * a.varying[i].v[k] +
                                                     bw * b.varying[i].v[k]) /
                                                    (aw + bw));
                }
            }
            if (!pixel_samples(t, x, y, varying, depth, true, 0, coverage)) {
                return false;
            }
        }
    }
    return true;
}
static bool indexed_vertex(RVModel *m, const Stream *s, unsigned index,
                           Vertex *v)
{
    unsigned id = index;
    if (s->indices) {
        unsigned word = s->index32 ? index : index / RV_INDICES16_PER_DWORD;
        if (word >= s->index_words) {
            return false;
        }
        unsigned shift = RV_INDEX16_BITS * (index % RV_INDICES16_PER_DWORD);
        id = s->index32 ? s->indices[word]
                        : (s->indices[word] >> shift) & RV_INDEX16_MASK;
    }
    if (id < R(m, RV_VF_MIN) || id > R(m, RV_VF_MAX)) {
        return false;
    }
    return vertex(m, s, id, v);
}
static int draw(RVModel *m, uint32_t ctl, const Stream *s)
{
    unsigned prim = ctl & 15, n = ctl >> 16;
    unsigned mode = s->indices    ? RV_PRIM_INDICES |
                                        (s->index32 ? RV_INDEX_32 : 0)
                    : s->vertices ? RV_PRIM_EMBEDDED
                                  : RV_PRIM_LIST;
    if ((ctl & 0xfff0) != mode || !n ||
        (prim != RV_PRIM_POINTS && prim != RV_PRIM_TRIANGLES &&
         prim != RV_PRIM_TRIANGLE_STRIP && prim != RV_PRIM_TRIANGLE_FAN &&
         prim != RV_PRIM_LINES && prim != RV_PRIM_LINE_STRIP) ||
        (prim == RV_PRIM_LINES && n % 2) ||
        (prim == RV_PRIM_TRIANGLES && n % 3) ||
        R(m, RV_VF_MAX) > RV_MAX_INDEX || R(m, RV_VF_MIN) > R(m, RV_VF_MAX) ||
        (!s->indices && (R(m, RV_VF_MIN) || R(m, RV_VF_MAX) < n - 1))) {
        return -1;
    }
    if (prim == RV_PRIM_LINES || prim == RV_PRIM_LINE_STRIP) {
        unsigned lc = R(m, RV_GA_LINE_CNTL), units = lc & 65535;
        if (lc != RV_LINE_WIDTH(units) || units < 6 ||
            units > RV_LINE_MAX_UNITS) {
            return -1;
        }
    }
    if (prim == RV_PRIM_POINTS && (R(m, RV_POINT_SIZE) != (6u << 16 | 6u) ||
                                   R(m, RV_POINT_MINMAX) != (6u << 16 | 6u))) {
        return -1;
    }
    unsigned nc = color_slots(m),
             shade_mode =
                 nc ? (RV_GA_FLAT_COLOR(nc) |
                       (prim == RV_PRIM_TRIANGLE_FAN ? RV_GA_PROVOKE_SECOND
                                                     : 0))
                    : 10;
    if (R(m, RV_GA_COLOR) != shade_mode) {
        return -1;
    }
    Target t = {0};
    if (!target_init(m, &t) || (t.resolve && prim != RV_PRIM_TRIANGLES)) {
        return -1;
    }
    /*
     * Do not estimate raster work as vertex count times the full scissor.
     * Real rasterization walks each clipped primitive's bounded tile/pixel
     * region, so finely tessellated meshes are not intrinsically expensive.
     * The old estimate falsely reported a GPU fault on legal mesh draws.
     * Draw counts, VRAM addresses, clipping and scissor are validated above
     * and below; the test harness controls elapsed-time limits.
     */
    if (prim == RV_PRIM_POINTS) {
        for (unsigned i = 0; i < n; i++) {
            Vertex v;
            if (!indexed_vertex(m, s, i, &v)) {
                return -1;
            }
            bool inside = v.w > 0;
            for (unsigned j = 0; j < 6; j++) {
                inside &=
                    distance(v, j, !!(R(m, RV_VAP_CNTL) & RV_DX_CLIP)) >= 0;
            }
            if (!inside) {
                continue;
            }
            if (!viewport(m, &v)) {
                return -1;
            }
            if (t.samples == 1) {
                if (!pixel(&t, (int)floorf(v.x), (int)floorf(v.y), v.varying,
                           v.z, true, 0)) {
                    return -1;
                }
            } else {
                for (int y = (int)floorf(v.y - .5f);
                     y <= (int)floorf(v.y + .5f); y++) {
                    for (int x = (int)floorf(v.x - .5f);
                         x <= (int)floorf(v.x + .5f); x++) {
                        unsigned coverage = 0;
                        float depth[4] = {v.z, v.z, v.z, v.z};
                        for (unsigned s = 0; s < 4; s++) {
                            double dx, dy;
                            sample_location(&t, s, &dx, &dy);
                            if (x + dx >= v.x - .5 && x + dx < v.x + .5 &&
                                y + dy >= v.y - .5 && y + dy < v.y + .5) {
                                coverage |= 1u << s;
                            }
                        }
                        if (!pixel_samples(&t, x, y, v.varying, depth, true, 0,
                                           coverage)) {
                            return -1;
                        }
                    }
                }
            }
        }
    } else if (prim == RV_PRIM_LINES || prim == RV_PRIM_LINE_STRIP) {
        unsigned step = prim == RV_PRIM_LINES ? 2 : 1;
        for (unsigned i = 0; i + 1 < n; i += step) {
            Vertex a, b;
            if (!indexed_vertex(m, s, i, &a) ||
                !indexed_vertex(m, s, i + 1, &b) ||
                !clipped_line(&t, a, b)) {
                return -1;
            }
        }
    } else if (prim == RV_PRIM_TRIANGLES) {
        for (unsigned i = 0; i < n; i += 3) {
            Vertex v[3];
            for (unsigned j = 0; j < 3; j++) {
                if (!indexed_vertex(m, s, i + j, &v[j])) {
                    return -1;
                }
            }
            if (!clipped_triangle(&t, v[0], v[1], v[2])) {
                return -1;
            }
        }
    } else if (n >= 3) {
        Vertex a, b, c;
        if (!indexed_vertex(m, s, 0, &a) ||
            !indexed_vertex(m, s, 1, &b)) {
            return -1;
        }
        for (unsigned i = 2; i < n; i++) {
            if (!indexed_vertex(m, s, i, &c) ||
                !(prim == RV_PRIM_TRIANGLE_FAN ? clipped_triangle(&t, a, b, c)
                  : (i & 1) ? clipped_triangle(&t, a, c, b)
                            : clipped_triangle(&t, a, b, c))) {
                return -1;
            }
            if (prim != RV_PRIM_TRIANGLE_FAN) {
                a = b;
            }
            b = c;
        }
    }
    return 0;
}
static int draw_vertices(RVModel *m, uint32_t ctl, const uint32_t *data,
                         unsigned words, bool embedded)
{
    Stream s = { .vertices = embedded ? data : NULL, .vertex_words = words };
    if (!embedded && words) {
        return -1;
    }
    R(m, RV_VF_CNTL) = ctl;
    return draw(m, ctl, &s);
}
static unsigned index_words(uint32_t ctl)
{
    unsigned count = ctl >> 16;
    return ctl & RV_INDEX_32 ? count
                             : (count + RV_INDICES16_PER_DWORD - 1) /
                                   RV_INDICES16_PER_DWORD;
}
static int draw_indices(RVModel *m, uint32_t ctl, const uint32_t *data,
                        unsigned words)
{
    Stream s = {
        .indices = data,
        .index_words = words,
        .index32 = !!(ctl & RV_INDEX_32),
    };
    if (!(ctl >> 16) ||
        (ctl & 0xfff0) != (RV_PRIM_INDICES | (ctl & RV_INDEX_32))) {
        return -1;
    }
    R(m, RV_VF_CNTL) = ctl;
    if (!words) {
        m->pending_index_draw = ctl;
        m->index_count = 0;
        return 0;
    }
    if (words != index_words(ctl)) {
        return -1;
    }
    return draw(m, ctl, &s);
}
int rv_draw_index_port(RVModel *m, uint32_t v)
{
    uint32_t ctl = m->pending_index_draw;
    if (!ctl) {
        return -1;
    }
    m->index_words[m->index_count++] = v;
    if (m->index_count < index_words(ctl)) {
        return 0;
    }
    m->pending_index_draw = 0;
    Stream s = {
        .indices = m->index_words,
        .index_words = m->index_count,
        .index32 = !!(ctl & RV_INDEX_32),
    };
    return draw(m, ctl, &s);
}
static int hyperz_clear(const uint32_t *d, unsigned n, unsigned ram_dwords)
{
    if (n != RV_CLEAR_PACKET_DWORDS || (d[1] & ~RV_CLEAR_COUNT_MASK) ||
        d[0] > ram_dwords || d[1] > ram_dwords - d[0]) {
        return -1;
    }
    return 0;
}
int rv_draw_packet(RVModel *m, unsigned op, const uint32_t *d, unsigned n)
{
    switch (op) {
    case RV_3D_LOAD_VBPNTR:
        return load_vb(m, d, n);
    case RV_3D_DRAW_VBUF:
    case RV_3D_DRAW_IMMD:
        return n < RV_VTX_FMT_DWORDS + 1 ? -1 :
               draw_vertices(m, d[RV_VTX_FMT_DWORDS],
                             d + RV_VTX_FMT_DWORDS + 1,
                             n - RV_VTX_FMT_DWORDS - 1, op == RV_3D_DRAW_IMMD);
    case RV_3D_DRAW_VBUF_2:
    case RV_3D_DRAW_IMMD_2:
        return draw_vertices(m, d[0], d + 1, n - 1, op == RV_3D_DRAW_IMMD_2);
    case RV_3D_DRAW_INDX:
        return n < RV_VTX_FMT_DWORDS + 1 ? -1 :
               draw_indices(m, d[RV_VTX_FMT_DWORDS], d + RV_VTX_FMT_DWORDS + 1,
                            n - RV_VTX_FMT_DWORDS - 1);
    case RV_3D_DRAW_INDX_2:
        return draw_indices(m, d[0], d + 1, n - 1);
    case RV_3D_CLEAR_HIZ:
        return hyperz_clear(d, n, m->die->hiz_pipe_dwords * m->die->z_pipes);
    case RV_3D_CLEAR_ZMASK:
        return hyperz_clear(d, n, m->die->zmask_pipe_dwords * m->die->z_pipes);
    case RV_3D_CLEAR_CMASK:
        return hyperz_clear(d, n, m->die->cmask_dwords);
    default:
        return -1;
    }
}
