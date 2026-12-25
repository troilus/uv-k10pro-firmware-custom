/* Embedded label glyphs, shared by the two drawing leaves.
 *
 * Chinese labels are drawn from the app's own 8x8 strips (assets), 9 px per
 * character, straight into the frame buffer: the original F4HWN 8.0.0 small
 * font has no GB2312 path, so a label it rendered would be blank there.
 *
 * This lives here, not in the root, because only the leaves draw labels: a
 * `static` copy in each leaf keeps the resident root (receiver + decoder)
 * under the leaf window and costs nothing at run time. It may not be in a
 * header the root includes as well - two extern definitions would clash. */
#ifndef LBJ_CN_LABELS_H
#define LBJ_CN_LABELS_H

#include "lbj_app.h"

#define CN_MAX 4u
static void cn_draw(uint8_t row, uint8_t x, uint8_t id)
{
    uint8_t d[3], n, buf[CN_MAX * 8u];
    g.A->asset_read((uint16_t)(CN8_DIR + (uint16_t)id * 3u), d, 3u);
    n = d[2];
    if (n > CN_MAX) n = CN_MAX;
    g.A->asset_read((uint16_t)(CN8_DATA + (uint16_t)(d[0] | ((uint16_t)d[1] << 8))),
                    buf, (uint16_t)(n * 8u));
    uint8_t *fb = g.A->fb[row];
    for (uint8_t i = 0; i < n; i++) {
        const uint8_t *gl = buf + i * 8u;
        uint8_t *f = fb + (uint8_t)(x + 1u + i * 9u);
        /* Two 32-bit copies; the overlay has no memcpy. Cortex-M0 LDR/STR
         * take unaligned addresses, the frame buffer pitch is odd. */
        *(uint32_t *)f = *(const uint32_t *)gl;
        *(uint32_t *)(f + 4) = *(const uint32_t *)(gl + 4);
    }
}

#endif /* LBJ_CN_LABELS_H */
