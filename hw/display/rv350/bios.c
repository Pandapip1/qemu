/* SPDX-License-Identifier: MIT */
#include "bios.h"
#include <limits.h>
#include <string.h>

#define OPTION_ROM_SIGNATURE 0xaa55u
#define OPTION_ROM_BLOCK_BYTES 512u
#define X86_RETF 0xcbu
#define PCIR_CODE_X86 0x00u
#define PCIR_LAST_IMAGE 0x80u
#define DWORD_ALIGN 4u
#define WORD_BYTES 2u
#define DWORD_BYTES 4u
#define WORD_BITS 16u
#define OPTION_ROM_CHECKSUM_MODULUS (UINT8_MAX + 1u)

enum {
    ROM_SIGNATURE = 0x00,
    ROM_BLOCKS = 0x02,
    ROM_INIT_ENTRY = 0x03,
    ROM_PCIR_POINTER = 0x18,
    ROM_ATI_MAGIC = 0x30,
    ROM_HEADER_POINTER = 0x48,
    ROM_FIXED_BYTES = ROM_HEADER_POINTER + WORD_BYTES,
};

enum {
    PCIR_SIGNATURE = 0x00,
    PCIR_VENDOR = 0x04,
    PCIR_DEVICE = 0x06,
    PCIR_LENGTH = 0x0a,
    PCIR_CLASS_PROG = 0x0d,
    PCIR_CLASS_DEVICE = 0x0e,
    PCIR_IMAGE_BLOCKS = 0x10,
    PCIR_CODE_TYPE = 0x14,
    PCIR_INDICATOR = 0x15,
    PCIR_BYTES = 0x18,
};

enum {
    COMBIOS_HEADER_SIZE = 0x06,
    COMBIOS_HEADER_PLL_INFO = 0x30,
    COMBIOS_HEADER_CONNECTOR_INFO = 0x50,
    COMBIOS_HEADER_I2C_INFO = 0x70,
    COMBIOS_HEADER_BYTES = COMBIOS_HEADER_I2C_INFO + WORD_BYTES,
};

enum {
    PLL_REVISION = 0x00,
    PLL_MCLK = 0x08,
    PLL_SCLK = 0x0a,
    PLL_PPLL_REF_FREQ = 0x0e,
    PLL_PPLL_REF_DIV = 0x10,
    PLL_PPLL_OUT_MIN = 0x12,
    PLL_PPLL_OUT_MAX = 0x16,
    PLL_SPLL_REF_FREQ = 0x1a,
    PLL_SPLL_REF_DIV = 0x1c,
    PLL_SPLL_OUT_MIN = 0x1e,
    PLL_SPLL_OUT_MAX = 0x22,
    PLL_MPLL_REF_FREQ = 0x26,
    PLL_MPLL_REF_DIV = 0x28,
    PLL_MPLL_OUT_MIN = 0x2a,
    PLL_MPLL_OUT_MAX = 0x2e,
    PLL_PPLL_IN_MIN = 0x36,
    PLL_PPLL_IN_MAX = 0x3a,
    PLL_REV10_BYTES = PLL_PPLL_IN_MAX + DWORD_BYTES,
};

#define PLL_REVISION_PPLL_INPUT 10u

enum {
    CONNECTOR_ENTRIES = 0x02,
    CONNECTOR_KIND_SHIFT = 12,
    CONNECTOR_DDC_SHIFT = 8,
    CONNECTOR_TMDS_SHIFT = 4,
    CONNECTOR_DAC_SHIFT = 0,
};

enum {
    ATOM_ROM_SIGNATURE = 0x04,
    ATOM_ROM_MESSAGE = 0x10,
    ATOM_ROM_PCI_INFO = 0x1c,
    ATOM_ROM_COMMAND_TABLES = 0x1e,
    ATOM_ROM_DATA_TABLES = 0x20,
    ATOM_ROM_HEADER_BYTES = 0x24,
};

enum {
    ATOM_TABLE_SIZE = 0x00,
    ATOM_TABLE_FORMAT = 0x02,
    ATOM_TABLE_CONTENT = 0x03,
    ATOM_TABLE_HEADER_BYTES = 0x04,
    ATOM_TABLE_ENTRY_BYTES = 2,
    ATOM_IIO_END_BYTES = 1,
};

enum {
    ATOM_COMMAND_TABLE_COUNT = 81,
    ATOM_DATA_TABLE_COUNT = 34,
    ATOM_DATA_FIRMWARE_INFO = 4,
    ATOM_DATA_INDIRECT_IO = 23,
};

enum {
    FW_DEFAULT_ENGINE_CLOCK = 0x08,
    FW_DEFAULT_MEMORY_CLOCK = 0x0c,
    FW_MAX_ENGINE_PLL_OUTPUT = 0x18,
    FW_MAX_MEMORY_PLL_OUTPUT = 0x1c,
    FW_MAX_PIXEL_PLL_OUTPUT = 0x20,
    FW_MIN_PIXEL_PLL_OUTPUT = 0x38,
    FW_MIN_ENGINE_PLL_INPUT = 0x3c,
    FW_MAX_ENGINE_PLL_INPUT = 0x3e,
    FW_MIN_ENGINE_PLL_OUTPUT = 0x40,
    FW_MIN_MEMORY_PLL_INPUT = 0x42,
    FW_MAX_MEMORY_PLL_INPUT = 0x44,
    FW_MIN_MEMORY_PLL_OUTPUT = 0x46,
    FW_MAX_PIXEL_CLOCK = 0x48,
    FW_MIN_PIXEL_PLL_INPUT = 0x4a,
    FW_MAX_PIXEL_PLL_INPUT = 0x4c,
    FW_CAPABILITY = 0x50,
    FW_REFERENCE_CLOCK = 0x52,
    FW_V1_2_BYTES = 0x59,
};

#define ATOM_TABLE_FORMAT_1 1u
#define ATOM_ROM_HEADER_CONTENT 1u
#define ATOM_MASTER_TABLE_CONTENT 1u
#define ATOM_FIRMWARE_INFO_CONTENT 2u
#define ATOM_INDIRECT_IO_CONTENT 1u
#define ATOM_IIO_END 9u
#define ATOM_ROM_MAGIC "ATOM"
#define ATOM_ATI_MAGIC " 761295520"
#define PCIR_MAGIC "PCIR"

typedef struct {
    uint8_t *rom;
    unsigned next;
    bool fits;
} RomImage;

static unsigned place(RomImage *img, unsigned bytes)
{
    unsigned at = (img->next + DWORD_ALIGN - 1) & ~(DWORD_ALIGN - 1);

    if (at + bytes > RV_ROM_BYTES - 1) {
        img->fits = false;
        return 0;
    }
    img->next = at + bytes;
    return at;
}

static void w8(RomImage *img, unsigned at, uint32_t v)
{
    if (v > UINT8_MAX) {
        img->fits = false;
    }
    img->rom[at] = (uint8_t)v;
}

static void w16(RomImage *img, unsigned at, uint32_t v)
{
    if (v > UINT16_MAX) {
        img->fits = false;
    }
    img->rom[at] = (uint8_t)v;
    img->rom[at + 1] = (uint8_t)(v >> CHAR_BIT);
}

static void w32(RomImage *img, unsigned at, uint32_t v)
{
    w16(img, at, v & UINT16_MAX);
    w16(img, at + WORD_BYTES, v >> WORD_BITS);
}

static void combios_pll(RomImage *img, unsigned pll, unsigned div,
                        unsigned out_min, unsigned out_max, const RVPll *p)
{
    w16(img, pll + div, p->reference_div);
    w32(img, pll + out_min, p->out_min);
    w32(img, pll + out_max, p->out_max);
}

static void combios_connectors(RomImage *img, unsigned table,
                               const RVBoard *board)
{
    for (unsigned i = 0; i < board->connector_count; i++) {
        const RVConnector *c = &board->connectors[i];

        w16(img, table + CONNECTOR_ENTRIES + WORD_BYTES * i,
            (c->kind << CONNECTOR_KIND_SHIFT) |
            (c->ddc << CONNECTOR_DDC_SHIFT) |
            (c->tmds << CONNECTOR_TMDS_SHIFT) |
            (c->dac << CONNECTOR_DAC_SHIFT));
    }
}

static void combios(RomImage *img, unsigned header, const RVBoard *board)
{
    unsigned pll = place(img, PLL_REV10_BYTES);
    unsigned connectors = 0;

    if (board->connector_count) {
        connectors = place(img, CONNECTOR_ENTRIES +
                           WORD_BYTES * (board->connector_count + 1));
    }
    if (!img->fits) {
        return;
    }
    w8(img, header + COMBIOS_HEADER_SIZE, COMBIOS_HEADER_BYTES);
    w16(img, header + COMBIOS_HEADER_PLL_INFO, pll);
    w16(img, header + COMBIOS_HEADER_CONNECTOR_INFO, connectors);
    w8(img, pll + PLL_REVISION, PLL_REVISION_PPLL_INPUT);
    w16(img, pll + PLL_MCLK, board->mclk);
    w16(img, pll + PLL_SCLK, board->sclk);
    w16(img, pll + PLL_PPLL_REF_FREQ, board->reference_freq);
    combios_pll(img, pll, PLL_PPLL_REF_DIV, PLL_PPLL_OUT_MIN, PLL_PPLL_OUT_MAX,
                &board->ppll);
    w32(img, pll + PLL_PPLL_IN_MIN, board->ppll.in_min);
    w32(img, pll + PLL_PPLL_IN_MAX, board->ppll.in_max);
    w16(img, pll + PLL_SPLL_REF_FREQ, board->reference_freq);
    combios_pll(img, pll, PLL_SPLL_REF_DIV, PLL_SPLL_OUT_MIN, PLL_SPLL_OUT_MAX,
                &board->spll);
    w16(img, pll + PLL_MPLL_REF_FREQ, board->reference_freq);
    combios_pll(img, pll, PLL_MPLL_REF_DIV, PLL_MPLL_OUT_MIN, PLL_MPLL_OUT_MAX,
                &board->mpll);
    combios_connectors(img, connectors, board);
}

static void atom_table(RomImage *img, unsigned at, unsigned bytes,
                       uint8_t content)
{
    w16(img, at + ATOM_TABLE_SIZE, bytes);
    w8(img, at + ATOM_TABLE_FORMAT, ATOM_TABLE_FORMAT_1);
    w8(img, at + ATOM_TABLE_CONTENT, content);
}

static void atom_firmware_info(RomImage *img, unsigned fw,
                               const RVBoard *board)
{
    atom_table(img, fw, FW_V1_2_BYTES, ATOM_FIRMWARE_INFO_CONTENT);
    w32(img, fw + FW_DEFAULT_ENGINE_CLOCK, board->sclk);
    w32(img, fw + FW_DEFAULT_MEMORY_CLOCK, board->mclk);
    w32(img, fw + FW_MAX_ENGINE_PLL_OUTPUT, board->spll.out_max);
    w32(img, fw + FW_MAX_MEMORY_PLL_OUTPUT, board->mpll.out_max);
    w32(img, fw + FW_MAX_PIXEL_PLL_OUTPUT, board->ppll.out_max);
    w32(img, fw + FW_MIN_PIXEL_PLL_OUTPUT, board->ppll.out_min);
    w16(img, fw + FW_MIN_ENGINE_PLL_INPUT, board->spll.in_min);
    w16(img, fw + FW_MAX_ENGINE_PLL_INPUT, board->spll.in_max);
    w16(img, fw + FW_MIN_ENGINE_PLL_OUTPUT, board->spll.out_min);
    w16(img, fw + FW_MIN_MEMORY_PLL_INPUT, board->mpll.in_min);
    w16(img, fw + FW_MAX_MEMORY_PLL_INPUT, board->mpll.in_max);
    w16(img, fw + FW_MIN_MEMORY_PLL_OUTPUT, board->mpll.out_min);
    w16(img, fw + FW_MAX_PIXEL_CLOCK, board->max_pixel_clock);
    w16(img, fw + FW_MIN_PIXEL_PLL_INPUT, board->ppll.in_min);
    w16(img, fw + FW_MAX_PIXEL_PLL_INPUT, board->ppll.in_max);
    w16(img, fw + FW_CAPABILITY, board->firmware_capability);
    w16(img, fw + FW_REFERENCE_CLOCK, board->reference_freq);
}

static void atom(RomImage *img, unsigned header, unsigned pcir,
                 const RVDie *die, const RVBoard *board)
{
    unsigned commands_bytes = ATOM_TABLE_HEADER_BYTES +
                              ATOM_TABLE_ENTRY_BYTES * ATOM_COMMAND_TABLE_COUNT;
    unsigned data_bytes = ATOM_TABLE_HEADER_BYTES +
                          ATOM_TABLE_ENTRY_BYTES * ATOM_DATA_TABLE_COUNT;
    unsigned iio_bytes = ATOM_TABLE_HEADER_BYTES + ATOM_IIO_END_BYTES;
    size_t name = strlen(die->name) + 1;
    unsigned message = place(img, name);
    unsigned commands = place(img, commands_bytes);
    unsigned data = place(img, data_bytes);
    unsigned fw = place(img, FW_V1_2_BYTES);
    unsigned iio = place(img, iio_bytes);

    if (!img->fits) {
        return;
    }
    atom_table(img, header, ATOM_ROM_HEADER_BYTES, ATOM_ROM_HEADER_CONTENT);
    memcpy(img->rom + header + ATOM_ROM_SIGNATURE, ATOM_ROM_MAGIC,
           strlen(ATOM_ROM_MAGIC));
    w16(img, header + ATOM_ROM_MESSAGE, message);
    w16(img, header + ATOM_ROM_PCI_INFO, pcir);
    w16(img, header + ATOM_ROM_COMMAND_TABLES, commands);
    w16(img, header + ATOM_ROM_DATA_TABLES, data);
    memcpy(img->rom + message, die->name, name);
    atom_table(img, commands, commands_bytes, ATOM_MASTER_TABLE_CONTENT);
    atom_table(img, data, data_bytes, ATOM_MASTER_TABLE_CONTENT);
    w16(img, data + ATOM_TABLE_HEADER_BYTES +
        ATOM_TABLE_ENTRY_BYTES * ATOM_DATA_FIRMWARE_INFO, fw);
    w16(img, data + ATOM_TABLE_HEADER_BYTES +
        ATOM_TABLE_ENTRY_BYTES * ATOM_DATA_INDIRECT_IO, iio);
    atom_firmware_info(img, fw, board);
    atom_table(img, iio, iio_bytes, ATOM_INDIRECT_IO_CONTENT);
    w8(img, iio + ATOM_TABLE_HEADER_BYTES, ATOM_IIO_END);
}

bool rv_bios_build(const RVDie *die, const RVBoard *board, uint16_t vendor,
                   uint32_t class_code, uint8_t rom[RV_ROM_BYTES])
{
    RomImage img = { .rom = rom, .next = ROM_FIXED_BYTES, .fits = true };
    unsigned pcir = place(&img, PCIR_BYTES);
    unsigned header = place(&img, die->bios == RV_BIOS_ATOM ?
                            ATOM_ROM_HEADER_BYTES : COMBIOS_HEADER_BYTES);
    unsigned sum = 0;

    memset(rom, 0, RV_ROM_BYTES);
    w16(&img, ROM_SIGNATURE, OPTION_ROM_SIGNATURE);
    w8(&img, ROM_BLOCKS, RV_ROM_BYTES / OPTION_ROM_BLOCK_BYTES);
    w8(&img, ROM_INIT_ENTRY, X86_RETF);
    w16(&img, ROM_PCIR_POINTER, pcir);
    memcpy(rom + ROM_ATI_MAGIC, ATOM_ATI_MAGIC, strlen(ATOM_ATI_MAGIC));
    w16(&img, ROM_HEADER_POINTER, header);
    memcpy(rom + pcir + PCIR_SIGNATURE, PCIR_MAGIC, strlen(PCIR_MAGIC));
    w16(&img, pcir + PCIR_VENDOR, vendor);
    w16(&img, pcir + PCIR_DEVICE, board->device_id);
    w16(&img, pcir + PCIR_LENGTH, PCIR_BYTES);
    w8(&img, pcir + PCIR_CLASS_PROG, class_code & UINT8_MAX);
    w16(&img, pcir + PCIR_CLASS_DEVICE, class_code >> CHAR_BIT);
    w16(&img, pcir + PCIR_IMAGE_BLOCKS,
        RV_ROM_BYTES / OPTION_ROM_BLOCK_BYTES);
    w8(&img, pcir + PCIR_CODE_TYPE, PCIR_CODE_X86);
    w8(&img, pcir + PCIR_INDICATOR, PCIR_LAST_IMAGE);
    if (die->bios == RV_BIOS_ATOM) {
        atom(&img, header, pcir, die, board);
    } else {
        combios(&img, header, board);
    }
    for (unsigned i = 0; i < RV_ROM_BYTES - 1; i++) {
        sum += rom[i];
    }
    w8(&img, RV_ROM_BYTES - 1,
       (OPTION_ROM_CHECKSUM_MODULUS - sum % OPTION_ROM_CHECKSUM_MODULUS) %
       OPTION_ROM_CHECKSUM_MODULUS);
    return img.fits;
}
