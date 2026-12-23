/* External-flash LBJ tables (train categories / locomotive models).
 *
 * Both tables are one 4 KiB sector in the spare external-flash area, right
 * after the overlay-app slots and before the fonts:
 *   0x1B0000  train-types.bin  magic "LBJT"
 *   0x1B1000  loco-models.bin  magic "LBJM"
 * The web page writes them through the same 0x073A/0x073C/0x073E flow as the
 * fonts.  Reads use PY25Q16_ReadBuffer(), exactly like the font glyphs.
 */
#include <string.h>

#include "lbj_tables.h"
#include "driver/py25q16.h"

#define TABLE_HEADER 16u
#define TABLE_SECTOR 4096u

static bool read_header(uint32_t base, const char *magic,
                        uint16_t *count, uint32_t *total)
{
    uint8_t h[TABLE_HEADER];

    PY25Q16_ReadBuffer(base, h, sizeof h);
    if (h[0] != (uint8_t)magic[0] || h[1] != (uint8_t)magic[1] ||
        h[2] != (uint8_t)magic[2] || h[3] != (uint8_t)magic[3] ||
        h[4] != 1u)
        return false;
    const uint16_t n = (uint16_t)(h[6] | ((uint16_t)h[7] << 8));
    const uint32_t t = (uint32_t)h[8] | ((uint32_t)h[9] << 8) |
                       ((uint32_t)h[10] << 16) | ((uint32_t)h[11] << 24);
    if (t < TABLE_HEADER || t > TABLE_SECTOR || n == 0u || n > 255u)
        return false;
    *count = n;
    *total = t;
    return true;
}

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static bool copy_name(uint32_t base, uint32_t off, uint8_t len, uint32_t total,
                      char *out, uint8_t cap)
{
    if (cap == 0u || len == 0u || off < TABLE_HEADER || off > total ||
        (uint32_t)len > total - off)
        return false;
    uint8_t n = len;
    if (n >= cap)
        n = (uint8_t)(cap - 1u);
    PY25Q16_ReadBuffer(base + off, out, n);
    out[n] = '\0';
    return true;
}

bool LBJ_TypeNameRead(uint16_t c, char *out, uint8_t cap)
{
    uint16_t count;
    uint32_t total;

    if (!out || cap == 0u)
        return false;
    if (!read_header(LBJ_MODEL_TABLE_BASE, "LBJM", &count, &total))
        return false;

    uint16_t lo = 0u, hi = count;
    while (lo < hi) {
        const uint16_t mid = (uint16_t)(lo + ((hi - lo) >> 1));
        uint8_t rec[8];
        PY25Q16_ReadBuffer(LBJ_MODEL_TABLE_BASE + TABLE_HEADER +
                           (uint32_t)mid * 8u, rec, sizeof rec);
        const uint16_t code = (uint16_t)(rec[0] | ((uint16_t)rec[1] << 8));
        if (code < c) {
            lo = (uint16_t)(mid + 1u);
        } else if (code > c) {
            hi = mid;
        } else {
            return copy_name(LBJ_MODEL_TABLE_BASE, rd32(rec + 4), rec[2],
                             total, out, cap);
        }
    }
    return false;
}

bool LBJ_TrainTypeRead(const char *prefix, uint32_t train_no,
                       char *out, uint8_t cap)
{
    uint16_t count;
    uint32_t total;

    if (!out || cap == 0u)
        return false;
    if ((train_no >= 90001u && train_no <= 91998u) ||
        (train_no >= 93001u && train_no <= 94998u))
        return false;
    if (!read_header(LBJ_TRAIN_TABLE_BASE, "LBJT", &count, &total))
        return false;

    char p[2] = { 0, 0 };
    uint8_t plen = 0u;
    if (prefix) {
        uint8_t letters = 0u;
        for (const char *s = prefix; *s; s++) {
            char ch = *s;
            if (ch >= 'a' && ch <= 'z')
                ch = (char)(ch - 'a' + 'A');
            if (ch >= 'A' && ch <= 'Z') {
                if (letters < 2u)
                    p[letters] = ch;
                letters++;
            }
        }
        plen = (letters > 2u) ? 3u : letters;
    }

    uint8_t rec[16];
    for (uint16_t i = 0u; i < count; i++) {
        PY25Q16_ReadBuffer(LBJ_TRAIN_TABLE_BASE + TABLE_HEADER +
                           (uint32_t)i * 16u, rec, sizeof rec);
        const uint8_t p0 = rec[0], p1 = rec[1];
        if (p0) {
            if (plen == 0u || (uint8_t)p[0] != p0)
                continue;
            if (p1 && (plen != 2u || (uint8_t)p[1] != p1))
                continue;
        }
        const uint32_t lo = rd32(rec + 4);
        const uint32_t hi = rd32(rec + 8);
        if (train_no < lo || train_no > hi)
            continue;
        if (rec[2] == 0u)
            return false;               /* stop rule: class has no type */
        return copy_name(LBJ_TRAIN_TABLE_BASE, rd32(rec + 12), rec[2],
                         total, out, cap);
    }
    return false;
}
