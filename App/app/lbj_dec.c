/* LBJ / POCSAG decoder core - see lbj_dec.h. Resident copy of the LBJ RX
 * overlay app's decoder (App/apps/lbj/lbj_dec.c). */

#include "lbj_dec.h"

#include <string.h>

#define POC_SYNC      0x7CD215D8u
#define POC_IDLE      2055848343u
#define SYNC_ERR      2u        /* wrong bits tolerated in a sync word (upstream);
                                 * the complement test is e >= 32 - SYNC_ERR */

/* 32-bit popcount without a hardware instruction. */
static uint8_t pc32(uint32_t x)
{
    x = x - ((x >> 1) & 0x55555555u);
    x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
    x = (x + (x >> 4)) & 0x0F0F0F0Fu;
    return (uint8_t)((x * 0x01010101u) >> 24);
}

/* BCH(31,21) syndrome: process the 31 bits MSB first through a 10-bit LFSR. */
static uint16_t bch_syn(uint32_t d31)
{
    uint16_t r = 0;
    for (uint8_t i = 31u; i-- > 0u;) {
        uint8_t fb = (uint8_t)((r >> 9) & 1u);
        r = (uint16_t)(((r << 1) | ((d31 >> i) & 1u)) & 0x3FFu);
        if (fb)
            r ^= 873u;
    }
    return r;
}

/* The syndrome of a single-bit error at position p.  Recomputing it inside the
 * search (bch_syn(1u << p)) costs 31 iterations per candidate; this 62-byte
 * table turns the search into 31 comparisons, and makes the two-bit search
 * below cheap enough for the main loop.  Generated from bch_syn(1u << p). */
static const uint16_t BCH_SYN1[31] = {
    0x001u, 0x002u, 0x004u, 0x008u, 0x010u, 0x020u, 0x040u, 0x080u,
    0x100u, 0x200u, 0x369u, 0x1BBu, 0x376u, 0x185u, 0x30Au, 0x17Du,
    0x2FAu, 0x29Du, 0x253u, 0x3CFu, 0x0F7u, 0x1EEu, 0x3DCu, 0x0D1u,
    0x1A2u, 0x344u, 0x1E1u, 0x3C2u, 0x0EDu, 0x1DAu, 0x3B4u
};

/* BCH(31,21) decode. Returns 0 when the word was already clean, 1 when a
 * single bit was corrected, 2 when two bits were corrected, 3 when it is
 * uncorrectable. The verdict is what the display's trailing '*' / '!' mark is
 * made of (same as the resident LBJ dual-watch popup).
 *
 * The syndrome only sees the 31-bit BCH word, never the trailing even-parity
 * bit, so the parity is checked too (as upstream fix() does): a null syndrome
 * with odd parity means the parity bit itself is the one in error, and a bit
 * correction that still leaves the parity odd means a second bit was wrong.
 *
 * Two-bit correction is safe here because the POCSAG word carries the trailing
 * even-parity bit: the extended code has minimum distance 6, so a three-bit
 * error cannot be within distance 2 of another codeword.  A three-bit error
 * leaves odd parity and the pair search finds no even-parity candidate. */
static uint8_t bch_dec(uint32_t cw, uint32_t *out)
{
    uint32_t d31 = (cw >> 1) & 0x7FFFFFFFu;
    uint16_t s = bch_syn(d31);
    if (!s) {
        if (pc32(cw) & 1u) {           /* the parity bit is the error */
            *out = cw ^ 1u;
            return 1u;
        }
        *out = cw;
        return 0u;
    }
    for (uint8_t p = 0; p < 31u; p++) {
        if (BCH_SYN1[p] == s) {
            uint32_t c = ((d31 ^ (1u << p)) << 1) | (cw & 1u);
            if ((pc32(c) & 1u) == 0u) {   /* even parity: the one bit was it */
                *out = c;
                return 1u;
            }
            /* Odd parity: the second error is the parity bit itself.  A
             * three-data-bit error cannot land here (its syndrome would need a
             * weight-4 codeword, and the BCH code has d=5), so flipping p and
             * the parity bit is the unique two-bit repair. */
            *out = c ^ 1u;
            return 2u;
        }
    }
    for (uint8_t p = 0; p < 31u; p++) {
        for (uint8_t q = (uint8_t)(p + 1u); q < 31u; q++) {
            if ((uint16_t)(BCH_SYN1[p] ^ BCH_SYN1[q]) != s)
                continue;
            uint32_t c = ((d31 ^ (1u << p) ^ (1u << q)) << 1) | (cw & 1u);
            if ((pc32(c) & 1u) == 0u) {   /* even parity: the two bits were it */
                *out = c;
                return 2u;
            }
        }
    }
    *out = cw;
    return 3u;
}

/* Chase-2 retry for a word the two-bit BCH could not repair.  Such a word is
 * usually a three-error word, and the slicer knows which bits were marginal:
 * flip the least confident bit (then the next two) and let the ordinary
 * decoder try again - a three-error word becomes a two-error one, which
 * bch_dec() repairs.  Only one flipped bit is tried: that is the common case,
 * and a pair trial would double the time spent in the 10 ms tick. */
static uint8_t bch_dec_soft(uint32_t cw, const uint8_t *conf, uint32_t *out)
{
    uint32_t cor;
    uint8_t st = bch_dec(cw, &cor);
    if (st < 3u) {
        *out = cor;
        return st;
    }

    uint8_t p0 = 0u, p1 = 0u, p2 = 0u;
    uint8_t c0 = 4u, c1 = 4u, c2 = 4u;
    for (uint8_t i = 0; i < 32u; i++) {
        const uint8_t c = (uint8_t)((conf[i >> 2] >> ((i & 3u) * 2u)) & 3u);
        if (c < c0)      { c2 = c1; p2 = p1; c1 = c0; p1 = p0; c0 = c; p0 = i; }
        else if (c < c1) { c2 = c1; p2 = p1; c1 = c; p1 = i; }
        else if (c < c2) { c2 = c; p2 = i; }
    }

    const uint8_t p[3] = { p0, p1, p2 };
    for (uint8_t k = 0; k < 3u; k++) {
        /* p[] is the arrival index; bit 31 of the word arrived first. */
        if (bch_dec(cw ^ (1u << (31u - p[k])), &cor) < 3u) {
            *out = cor;
            return 2u;                 /* repaired */
        }
    }
    *out = cw;
    return 3u;
}

/* One message finished: extract the BCD string and hand it to the app.  The
 * buffer is static (BSS) so the app's stack is not grown by 70 bytes. */
static void lbj_flush(lbj_rx_t *r)
{
    static char bcd[LBJ_CWMAX * 5u];
    uint16_t k = 0;
    r->inmsg = 0;
    if (!r->n)
        return;
    for (uint8_t i = 0; i < r->n; i++) {
        if (!r->cws[i]) {                    /* a lost word: its 5 chars are '?' */
            for (uint8_t n = 0; n < 5u; n++)
                bcd[k++] = '?';
            continue;
        }
        uint32_t d20 = (r->cws[i] >> 11) & 0xFFFFFu;
        for (uint8_t n = 0; n < 5u; n++) {
            uint8_t v = (uint8_t)((d20 >> (16u - n * 4u)) & 0xFu);
            uint8_t rev = (uint8_t)(((v & 1u) << 3) | ((v & 2u) << 1) |
                                    ((v & 4u) >> 1) | ((v & 8u) >> 3));
            bcd[k++] = "0123456789*U -)("[rev];
        }
    }
    lbj_emit_msg(r, bcd, k);
    r->n = 0;
}

/* ISR context (19.2 kHz, 52 us): shift the bit, hunt the sync word (both
 * polarities in one popcount) and queue the raw 32-bit words of the batch. The
 * BCH and the word state machine are the main loop's job - see lbj_dec.h. */
void lbj_rx_bit(lbj_rx_t *r, uint8_t bit, uint8_t conf)
{
    r->sr = (r->sr << 1) | (bit & 1u);

    if (r->state == 0u) {
        /* The discriminator polarity is not known: the sync word may arrive
         * inverted. One popcount of xor with the sync word answers both. */
        uint8_t e = pc32(r->sr ^ POC_SYNC);
        if (e <= SYNC_ERR) {
            r->pol = 1u; r->state = 1u; r->nb = 0u; r->hunt = 0u; r->synced = 1u;
            memset(r->cb, 0, LBJ_CONF);
        } else if (e >= 32u - SYNC_ERR) {
            r->pol = 0u; r->state = 1u; r->nb = 0u; r->hunt = 0u; r->synced = 1u;
            memset(r->cb, 0, LBJ_CONF);
        } else if (r->inmsg) {
            if (++r->hunt > 64u)
                r->flushReq = 1u;    /* message not closed by sync/idle/batch end */
        }
        return;
    }

    /* Two bits of confidence per bit, in arrival order: the Chase retry in the
     * main loop needs to know which bits of this word were marginal. */
    r->cb[r->nb >> 2] |= (uint8_t)((conf & 3u) << ((r->nb & 3u) * 2u));
    if (++r->nb < 32u)
        return;
    r->nb = 0u;

    uint8_t nt = (uint8_t)((r->qt + 1u) % LBJ_CWQ);
    if (nt == r->qh) {                   /* full: the loop is far behind */
        r->state = 0u;                   /* stop queueing, hunt the next sync */
        r->flushReq = 1u;                /* and drop this report cleanly       */
        return;
    }
    r->q[r->qt] = r->pol ? r->sr : ~r->sr;
    memcpy(r->qc[r->qt], r->cb, LBJ_CONF);
    memset(r->cb, 0, LBJ_CONF);
    r->qt = nt;
}

/* Main-loop context: drain the queued words through BCH and the word state
 * machine (sync / idle / address / message / batch end). */
void lbj_process(lbj_rx_t *r)
{
    if (r->flushReq) {
        r->flushReq = 0u;
        r->qh = r->qt = 0u;
        lbj_flush(r);
        return;
    }
    if (r->state == 0u) {                /* hunting: nothing queued is current */
        r->qh = r->qt = 0u;
        return;
    }
    if (r->synced) {                     /* the ISR found the sync word */
        r->synced = 0u;
        r->wc = r->fp = 0u;
    }

    uint8_t budget = 2u;                 /* Chase retries per tick, at most    */
    while (r->qh != r->qt) {
        uint32_t raw = r->q[r->qh];
        const uint8_t *conf = r->qc[r->qh];
        r->qh = (uint8_t)((r->qh + 1u) % LBJ_CWQ);

        uint32_t cor;
        uint8_t st;
        if (budget) {
            budget--;
            st = bch_dec_soft(raw, conf, &cor);  /* 0 clean, 1/2 repaired, 3 bad */
        } else {
            st = bch_dec(raw, &cor);
        }

        r->fp++;
        r->wc++;

        if (pc32(cor ^ POC_SYNC) <= SYNC_ERR) {
            r->wc = r->fp = 0u;
        } else if (pc32(cor ^ POC_IDLE) <= SYNC_ERR) {
            if (r->inmsg)
                lbj_flush(r);
        } else if (!(cor >> 31)) {
            if (r->inmsg)
                lbj_flush(r);
            r->func = (uint8_t)((cor >> 11) & 3u);
            r->addr = ((cor >> 13) & 0x3FFFFu) * 8u + (uint32_t)((r->fp - 1u) >> 1);
            r->n = 0u;
            r->inmsg = 1u;
            r->err = (st == 3u) ? 1u : 0u;      /* new report: the flags start here */
            r->cor = (st == 1u || st == 2u) ? 1u : 0u;
        } else if (r->inmsg) {
            /* A word that cannot be corrected is kept as a 0 marker (no real
             * message word has its id bit clear): its 20 bits are lost but the
             * words that follow stay in place, and the display fills the gap
             * with '?'. The '!' mark is still set. */
            if (r->n < LBJ_CWMAX)
                r->cws[r->n++] = (st == 3u) ? 0u : cor;
            if (st == 3u)
                r->err = 1u;                /* '!' wins over '*' */
            else if (st == 1u || st == 2u)
                r->cor = 1u;
        }

        if (r->wc >= 16u) {
            r->state = 0u;              /* end of batch: hunt the next sync */
            r->qh = r->qt = 0u;
            break;
        }
    }
}
