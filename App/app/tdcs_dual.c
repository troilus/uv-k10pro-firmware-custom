/* TDCS receive mode (resident firmware feature) - see tdcs_dual.h.
 *
 * 450 MHz train-number check system, TB/T 3325-2013 A-class frame, on-air
 * format per TDCS_FFSK_params.md:
 *
 *  160 bit  preamble (TB/T 3052 uses 51 bit; the sync hunt does not count it)
 *   32 bit  frame sync, 0DD4259F, MSB first, popcount <= 2 (inverted >= 30)
 *           TB/T 3052 specifies 31 bit; both 31/32-bit alignments are tried
 *   26 bit  BCH(26,16) codeword, 16 data bits (MSB first) + 10 parity bits
 *           generator 0x5B9, d_min 3
 *  ...     23 codewords for the 45-byte TDCS frame (last data byte padded 0x00)
 *
 * Decoded frame (45 bytes):
 *    0     0C   frame start
 *    1     43   frame length excluding CRC; total = f[1] + 2 = 45
 *    2     --   station address (variable)
 *    3..6  --   locomotive address (variable)
 *    7     1F   signature (FF in a test frame)
 *    8     8C   signature (FF in a test frame)
 *    9     30   information function code (FF in a test frame)
 *   10     32   information length; total = f[10] + 13 = 45
 *   11..42 payload (32 bytes, offsets below)
 *   43..44 CRC-16/XMODEM, poly 1021, init 0, big-endian, over f[0..42]
 *
 * Payload:
 *   0 signal aspect (low nibble)      1 signal type (low 3 bits)
 *   2 crew/passenger bits             3..6 train class (4 ASCII)
 *   7..9 train number (24 bit LE)    10 loco type
 *  11 loco type extension            12..13 loco number (16 bit LE)
 *  14..16 kilometre post (24 bit LE) 17..19 speed (24 bit LE, low 10 bits)
 *  20..21 total weight               22..23 length (16 bit LE, 0.1)
 *  24 cars                           25 station
 *  26 station extension              27 section
 *  28 actual route                   29..30 driver number (16 bit LE)
 *  31 driver extension
 *
 * FFSK: 1200 baud, 1200 Hz mark / 1800 Hz space, direct FSK (no NRZI/HDLC).
 * The PA4 sampler runs at 9.6 kHz (8 samples per bit) with the normal FM audio
 * path (STD), as APRS RX: band-pass, 1200/1800 sliding correlators, per-tone
 * AGC and three slicers (2:3, 1:1, 3:2), each with its own DPLL.  The ISR only
 * produces bits; sync, BCH, CRC and field parsing run in the 10 ms tick.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "external/printf/printf.h"

#include "tdcs_dual.h"
#include "pa4_sampler.h"

#include "driver/backlight.h"
#include "driver/bk4819.h"
#include "driver/keyboard.h"
#include "driver/st7565.h"
#include "functions.h"
#include "misc.h"
#include "radio.h"
#include "rx_alert.h"
#include "rx_event.h"
#include "settings.h"
#include "ui/helper.h"
#include "ui/ui.h"

#ifdef ENABLE_FEAT_F4HWN_LBJ
#include "lbj_dual.h"   /* LBJ and TDCS share the screen: one window at a time */
#endif
#ifdef ENABLE_LBJ_EXT_TABLES
#include "lbj_tables.h"
#endif
#ifdef ENABLE_FMRADIO
#include "app/fm.h"     /* gFmRadioMode: the window is not drawn over the FM radio */
#endif

/* ---- receiver ---------------------------------------------------------- */
#define TDCS_MAX_TICKS       6000u   /* 60 s watchdog                        */
#define TDCS_LOST_DEBOUNCE     20u   /* squelch closed for 200 ms -> stop    */
#define TDCS_BITQ              32u
#define TDCS_HISTORY            4u
#define TDCS_MERGE_SECS        30u
#ifdef ENABLE_LBJ_EXT_TABLES
#define TDCS_FIELDS            20u
#else
#define TDCS_FIELDS            18u
#endif
#ifdef ENABLE_FEAT_F4HWN_KLW
#define KLW_RAW_MAX            17u   /* longest KLW information field      */
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
/* TB/T 3231 table 5: a fixed 48-byte header, then up to 190 bytes of body per
 * packet. Two packets (the usual maximum) are kept; a third/fourth packet
 * replaces the record and is shown on its own. */
#define TCC_HDR_BYTES          48u
#define TCC_PKT_TEXT          190u
#define TCC_TEXT_MAX          380u
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
/* TB/T 3231 table 7: a fixed 48-byte confirmation/sign-off payload. */
#define ACK_HDR_BYTES          48u
#define ACK_HISTORY             4u
/* Train-number reports and table 7 receipts share one window and one list. */
#define MERGED_MAX     (TDCS_HISTORY + ACK_HISTORY)
#else
#define MERGED_MAX              TDCS_HISTORY
#endif
/* gFrameBuffer is FRAME_LINES (7) rows, 0..6, and LCD page 0 is the status
 * line: a write to row 7 runs 128 bytes past the array and lands on whatever
 * the linker put behind it.  Fields take rows 0..5, the footer row 6. */
#define TDCS_ROWS               6u
#define TDCS_FOOTER             6u
#define TDCS_PAGES              3u
_Static_assert(TDCS_FOOTER < FRAME_LINES, "TDCS popup must fit gFrameBuffer");

/* Popup text positions, the LBJ window's arrangement: the page number on the
 * top right, and the footer split into history index / age / EXIT. */
#define TDCS_PAGE_X           100u   /* "P1/3", 4 x 7 px, hard right        */
#define TDCS_AGE_X             52u   /* "12s" / "3m05s", middle             */
#define TDCS_TEST_X            24u   /* "测试" beside the index, test frames */
#define TDCS_EXIT_X           100u   /* EXIT, hard right (100..127)         */

#define TDCS_FRAME_BYTES       45u   /* TDCS frame without the BCH pad byte  */
#ifdef ENABLE_FEAT_F4HWN_TCC
/* TCC frames are variable: 13 + m bytes, m = 48 + up to 190 bytes of body,
 * i.e. at most 251 bytes / 126 codewords. One collector per slicer holds the
 * whole frame, so the pad is two bytes per codeword. */
#define TDCS_FRAME_PAD        258u   /* 129 codewords x 2 bytes               */
#define TDCS_CW_COUNT         129u
#elif defined(ENABLE_FEAT_F4HWN_TDCS_ACK)
/* A table 7 reply is 48 + 11 = 59 bytes, i.e. 31 codewords. */
#define TDCS_FRAME_PAD         62u   /* 31 codewords x 2 bytes                */
#define TDCS_CW_COUNT          31u
#else
#define TDCS_FRAME_PAD         46u   /* 23 codewords x 2 bytes                */
#define TDCS_CW_COUNT          23u
#endif
#define TDCS_CW_BITS           26u
#define TDCS_BCH_GEN       0x5B9u
#define TDCS_SYNC       0x0DD4259Fu  /* 31/32-bit sync, MSB first            */
#define TDCS_SYNC31_INV 0x722BDA60u  /* 31-bit complement                    */
#define TDCS_SYNC32_INV 0xF22BDA60u  /* 32-bit complement                    */

/* APRS RX demodulator, retuned to 1200/1800 Hz at 9.6 kHz. */
#define TDCS_SLICERS            3u
#define TDCS_AGC_ATT            5
#define TDCS_AGC_DEC           10
#define TDCS_PK_MIN            16
#define TDCS_PLL_STEP        8192    /* 65536 / 8 samples per bit            */
#define TDCS_PLL_CTR        36864    /* transitions pulled to mid-bit        */
#define TDCS_PLL_SHIFT          2

/* Band-pass 1470 Hz, Q 0.9 at 9.6 kHz, Q14 (b2 = -b0, b1 = 0). */
#define BP_B0                5130
#define BP_A1              (-12870)
#define BP_A2                6125

/* APRS RX-style cosine tables: 127*cos(2*pi*f*n/9600).
 * 1200 Hz: 8 entries = 1 cycle; sine is +6 entries.
 * 1800 Hz: 16 entries = 3 cycles; sine is +4 entries (3/4 cycle). */
static const int8_t TDCS_COS1200[8] = {
    127, 90, 0, -90, -127, -90, 0, 90
};
static const int8_t TDCS_COS1800[16] = {
    127, 49, -90, -117, 0, 117, 90, -49,
    -127, -49, 90, 117, 0, -117, -90, 49
};

#ifdef ENABLE_FEAT_F4HWN_APRS
/* APRS (Bell 202, 1200 baud) on the same 9.6 kHz front end: the mark/space
 * tones are 1200/2200 Hz instead of TDCS's 1200/1800.  2200 Hz is 11 cycles
 * over 48 samples, so its table is 48 entries and the sine is 12 entries
 * (a quarter of the table) ahead.  The band-pass is APRS RX's 1625 Hz, Q 0.9;
 * the TDCS one (1470 Hz) would sit too low for the 2200 Hz tone. */
#define APRS_BP_B0       5356
#define APRS_BP_A1     (-10714)
#define APRS_BP_A2       5673
#define APRS_SLICERS        3u   /* the APRS RX app's 2:3 / 1:1 / 3:2             */
#define APRS_FRAME_MAX    200u   /* 3 buffers share the RAM; typical frames < 100 */
#define APRS_FRAME_MIN     18u   /* 2 addresses + control + PID + FCS             */
#define APRS_INFO_MAX     128u   /* what the window can show, not the wire limit   */
#define APRS_LOST_DEBOUNCE 50u   /* squelch closed 500 ms -> stop (tail included) */

static const int8_t APRS_COS2200[48] = {
    127, 17, -123, -49, 110, 77, -90, -101,
    64, 117, -33, -126, 0, 126, 33, -117,
    -63, 101, 90, -77, -110, 49, 123, -17,
    -127, -17, 123, 49, -110, -77, 90, 101,
    -64, -117, 33, 126, 0, -126, -33, 117,
    63, -101, -90, 77, 110, -49, -123, 17
};
#endif

/* ---- frame sync / BCH ------------------------------------------------- */

typedef struct {
    int32_t  dc;
    int32_t  x1, x2, y1, y2;
    int32_t  im, qm, is, qs;
    int32_t  pm, ps;
    uint8_t  r, ks;
    int16_t  ring[8][4];
} tdcs_dem_t;

typedef struct {
    int32_t  dprev;
    int32_t  phase;
    uint8_t  wa, wb;
} tdcs_slice_t;

typedef struct {
    uint32_t cw;               /* current 26-bit BCH codeword             */
    uint8_t  done;
    uint8_t  cw_bits;
    uint8_t  cw_index;
    uint8_t  total_cw;
    uint16_t nbytes;
    uint8_t  frame[TDCS_FRAME_PAD];
} tdcs_collector_t;

typedef struct {
    uint32_t sr;               /* 32-bit sync shift register              */
    uint8_t  state;            /* 0 hunt, 1 collect codewords             */
    uint8_t  inv;              /* sync matched inverted                   */
    tdcs_collector_t col;      /* the 31/32-bit sync alignment            */
} tdcs_framer_t;

#ifdef ENABLE_FEAT_F4HWN_APRS
/* APRS HDLC collector, the APRS RX app's sl_t without the history/dedupe:
 * one collector per slicer, one frame, the newest one wins.  The three
 * alias the TDCS framers (a channel is either TDCS/KLW/TCC or FM/APRS,
 * never both). */
typedef struct {
    uint16_t n, crc;           /* bytes collected, running FCS           */
    uint8_t  sr, ones, byte, nb;
    uint8_t  inframe, hdr, bits, last;   /* last = NRZI level               */
    bool     pre;
    uint8_t  buf[APRS_FRAME_MAX];
} aprs_sl_t;
#endif

typedef struct {
    uint8_t  sig, sig_type, crew;
    uint8_t  loco_type, loco_ext;
    uint8_t  cars, station, station_ext, section, route, driver_ext;
    uint8_t  test, crc_ok, km_valid, km_neg, km_inc;
    uint16_t loco_no, speed, weight, length10, driver;
    uint32_t km_abs, train_no;
    char     cls[5];
} tdcs_msg_t;

#ifdef ENABLE_FEAT_F4HWN_KLW
/* End-of-train (KLW) report, TB/T 2973 table 12. Only the six bytes the
 * standard defines are parsed; a longer frame keeps them and drops the rest.
 * raw holds the whole information field as received, so the window can show
 * it unchanged when the layout of a longer frame is not the six-byte one. */
typedef struct {
    uint16_t loco;        /* 4 BCD digits, 0x12 0x34 -> 1234 */
    uint16_t param;       /* 4 BCD digits, the top one always 0 (kPa) */
    uint8_t  cmd;         /* table 13 command code */
    uint8_t  len;         /* information length m */
    uint8_t  crc_ok;
    uint8_t  raw[KLW_RAW_MAX];   /* p[0..m-1] */
} klw_msg_t;
#endif

/* The two protocols keep their own history. A TDCS report and an end-of-train
 * report are different things: a window opened on one never pages into the
 * other, and a busy TDCS channel cannot push the KLW entries out (nor the
 * other way round). Both arrays are newest first. */
typedef struct {
    tdcs_msg_t m;
    uint16_t   sec;
    int16_t    rssi;
} tdcs_rec_t;

#ifdef ENABLE_FEAT_F4HWN_APRS
/* The newest APRS UI frame, raw: the two calls and the information field as
 * received.  No Mic-E / position parsing and no history - MSGBOX shows this
 * one entry until the next frame replaces it. */
typedef struct {
    char     src[10];          /* "F4HWN-7"                              */
    char     dst[10];
    char     info[APRS_INFO_MAX];
    uint8_t  type;             /* the APRS data-type byte                */
    uint8_t  len;
    uint16_t sec;
    int16_t  rssi;
    bool     valid;
} aprs_rec_t;
#endif

#ifdef ENABLE_FEAT_F4HWN_KLW
typedef struct {
    klw_msg_t  k;
    uint16_t   sec;
    int16_t    rssi;
} klw_rec_t;
#endif

#ifdef ENABLE_FEAT_F4HWN_TCC
/* One dispatch command (TB/T 3231 table 5), plus the reply (table 7) that
 * matched it. Only the newest command is kept: TCC reports are rare, and the
 * RAM is better spent on the two-packet body. */
typedef struct {
    uint8_t  func;                /* table 5 function code                 */
    uint8_t  total, pkt;          /* total packets / this packet           */
    uint8_t  status;              /* table 6 command status bits           */
    uint8_t  haveAck, ackType;    /* table 7 reply: 0x81 / 0x82 / 0x91     */
    uint8_t  fix;                 /* the reply carried a usable position   */
    uint8_t  date[3], time[3], send[3];
    uint8_t  ackDate[3], ackTime[3];
    uint8_t  placeLo, placeHi;
    uint8_t  kmValid, kmNeg, kmInc;
    char     train[8], loco[9], num[7], sender[9];
    uint16_t textLen;
    uint16_t sec;
    int16_t  rssi;
    uint32_t kmAbs;               /* table 7 签收地点公里标, metres         */
    uint32_t lat6, lon6;          /* table 7 签收地点, 1e-6 degree          */
    char     text[TCC_TEXT_MAX];
} tcc_rec_t;

/* The header of one table 5 frame; text points into the collector buffer. */
typedef struct {
    uint8_t  func, total, pkt, status;
    uint8_t  date[3], time[3], send[3];
    uint8_t  placeLo, placeHi;
    char     train[8], loco[9], num[7], sender[9];
    const uint8_t *text;
    uint16_t textLen;
} tcc_cmd_t;

/* The parsed table 7 reply, small enough to keep on the stack. */
typedef struct {
    uint8_t  type, func;
    uint8_t  date[3], time[3];
    uint8_t  placeLo, placeHi;
    uint8_t  kmValid, kmNeg, kmInc, fix;
    char     train[8], loco[9], num[7];
    uint32_t kmAbs, lat6, lon6;
} tcc_ack_t;
#endif

#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
/* One table 7 confirmation / sign-off / shunting-request report. */
typedef struct {
    uint8_t  type, func;
    uint8_t  date[3], time[3];
    uint8_t  placeLo, placeHi;
    uint8_t  kmValid, kmNeg, kmInc, fix;
    uint8_t  pkt;
    char     train[8], loco[9], num[7];
    uint32_t kmAbs, lat6, lon6;
    uint16_t sec;
    int16_t  rssi;
} ack_rec_t;
#endif

static struct {
    tdcs_dem_t    dem;
    tdcs_slice_t  sl[TDCS_SLICERS];
#ifdef ENABLE_FEAT_F4HWN_APRS
    /* One collector or three, never both: an FM channel runs APRS, a
     * TDCS/KLW/TCC channel runs the BCH framers.  The union keeps the
     * APRS frame buffer from costing its 330 bytes on top of them. */
    union {
        tdcs_framer_t fr[TDCS_SLICERS];
        aprs_sl_t     asl[APRS_SLICERS];
    };
    aprs_rec_t    aprsRec;
    uint8_t       aprs;        /* the sampler is in APRS mode             */
#else
    tdcs_framer_t fr[TDCS_SLICERS];
#endif
    volatile uint8_t bits[TDCS_SLICERS][TDCS_BITQ];
    volatile uint8_t qh[TDCS_SLICERS], qt[TDCS_SLICERS];
    tdcs_rec_t    trec[TDCS_HISTORY];
#ifdef ENABLE_FEAT_F4HWN_KLW
    klw_rec_t     krec[TDCS_HISTORY];
    uint8_t       kcount;
#endif
    uint8_t       tcount;
    uint8_t       mlist[MERGED_MAX];  /* (kind << 4) | index, newest first   */
    uint8_t       mcount;
#ifdef ENABLE_FEAT_F4HWN_TCC
    tcc_rec_t     tcc;
    bool          tccValid;
    bool          tccQr;              /* the map QR page is up               */
#ifdef ENABLE_TCC_DEBUG_RAW
    uint16_t      tccSync;            /* sync matches seen                   */
    uint16_t      tccFrames;          /* frames handed to the parser         */
    uint16_t      tccCrc;             /* frames whose CRC passed             */
    uint8_t       tccRaw[64];         /* first bytes of the last frame       */
    uint8_t       tccRawLen;
    bool          tccCrcOk;
    uint32_t      tccCw;              /* first 26-bit codeword after sync    */
    bool          tccCwValid;
#endif
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    ack_rec_t     arec[ACK_HISTORY];
    uint8_t       acount;
    bool          ackQr;              /* the map QR page is up               */
#endif
    uint8_t       kind;               /* window protocol: 0 TDCS, 1 KLW, 2 ACK, 3 TCC */
    uint8_t       cur, page;          /* index into that protocol's array */
    bool          popup, dismissed, dirty, on;
    bool          pinned;             /* opened by hand: TDCPOP does not apply */
    uint8_t       ledPhase, ledTick, ledVfo;
    uint16_t      ticks, lostTicks;
    uint16_t      sec, subSec;
    uint16_t      popSec;
} g;

/* ---- the merged history ------------------------------------------------
 * TDCS train-number reports and table 7 receipts share one list and one
 * window: a confirmation is read next to the reports it belongs to, and the
 * two no longer hide each other.  mlist holds (kind << 4) | index, newest
 * first; kind 0 = trec, 2 = arec.  KLW keeps its own list: an end-of-train
 * report is a different thing, and a busy TDCS channel must not push it out. */
#define M_KIND(e) ((uint8_t)((e) >> 4))
#define M_IDX(e)  ((uint8_t)((e) & 0x0Fu))

static void merged_rebuild(void)
{
    uint8_t n = 0u, ti = 0u, ai = 0u;
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    const uint8_t an = g.acount;
#else
    const uint8_t an = 0u;
#endif

    while (ti < g.tcount || ai < an) {
        bool take_t;
        if (ti >= g.tcount)
            take_t = false;
        else if (ai >= an)
            take_t = true;
        else {
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
            take_t = (uint16_t)(g.sec - g.trec[ti].sec) <=
                     (uint16_t)(g.sec - g.arec[ai].sec);
#else
            take_t = true;   /* an == 0, this branch is never reached */
#endif
        }
        if (take_t) {
            g.mlist[n++] = ti++;
        } else {
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
            g.mlist[n++] = (uint8_t)(0x20u | ai);
#endif
            ai++;
        }
    }
    g.mcount = n;
}

/* The kind of the entry the window is on: 0 TDCS, 1 KLW, 2 receipt, 3 TCC. */
static uint8_t hist_kind(void)
{
#ifdef ENABLE_FEAT_F4HWN_APRS
    if (g.kind == 4u)
        return 4u;
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
    if (g.kind == 2u)
        return 2u;
#endif
    if (g.kind == 1u)
        return 1u;
    if (!g.mcount)
        return g.kind;
    return M_KIND(g.mlist[g.cur]);
}

/* How many entries the window's list holds. */
static uint8_t hist_count(void)
{
#ifdef ENABLE_FEAT_F4HWN_APRS
    if (g.kind == 4u)
        return g.aprsRec.valid ? 1u : 0u;
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
    if (g.kind == 2u)
        return g.tccValid ? 1u : 0u;
#endif
#ifdef ENABLE_FEAT_F4HWN_KLW
    if (g.kind == 1u)
        return g.kcount;
#endif
    return g.mcount;
}

/* How many pages the window has: TDCS lists its 18 fields over three pages,
 * KLW shows the five decoded fields and then the raw information field, TCC
 * has two field pages followed by as many body pages as the text needs, and
 * a receipt fits on one. */
#ifdef ENABLE_FEAT_F4HWN_TCC
static uint8_t tcc_pages(void);
#endif
static uint8_t hist_pages(void)
{
#ifdef ENABLE_FEAT_F4HWN_APRS
    if (g.kind == 4u) {   /* 4 rows x 18 characters per page */
        const uint8_t pages = (uint8_t)((g.aprsRec.len + 71u) / 72u);
        return pages ? pages : 1u;
    }
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
    if (g.kind == 2u)
        return tcc_pages();
#endif
    const uint8_t k = hist_kind();
    (void)k;
#ifdef ENABLE_FEAT_F4HWN_KLW
    if (k == 1u)
        return 2u;
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    if (k == 2u)
        return 1u;
#endif
    return TDCS_PAGES;
}

/* A report may take the window only when no window is up or the window is
 * already on the same list.  TDCS and its receipts are one list, so either
 * may refresh the other; KLW stays apart, so a KLW window is never replaced
 * by an incoming TDCS frame mid-read. */
static bool hist_owns_window(uint8_t kind)
{
    if (!g.popup)
        return true;
#ifdef ENABLE_FEAT_F4HWN_APRS
    /* The APRS window is opened by hand; a TDCS report must not replace it. */
    if (g.kind == 4u)
        return kind == 4u;
#endif
    if (kind == 1u || g.kind == 1u)
        return g.kind == kind;
    return true;
}

/* The receive time of the entry the window is showing. */
static uint16_t hist_sec(void)
{
#ifdef ENABLE_FEAT_F4HWN_APRS
    if (g.kind == 4u)
        return g.aprsRec.sec;
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
    if (g.kind == 2u)
        return g.tcc.sec;
#endif
    const uint8_t k = hist_kind();
    (void)k;
#ifdef ENABLE_FEAT_F4HWN_KLW
    if (k == 1u)
        return g.krec[g.cur].sec;
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    if (k == 2u)
        return g.arec[M_IDX(g.mlist[g.cur])].sec;
#endif
    return g.trec[M_IDX(g.mlist[g.cur])].sec;
}

/* ---- tiny helpers ------------------------------------------------------ */
static uint8_t pc32(uint32_t x)
{
    x = x - ((x >> 1) & 0x55555555u);
    x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
    x = (x + (x >> 4)) & 0x0F0F0F0Fu;
    return (uint8_t)((x * 0x01010101u) >> 24);
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t le24(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

/* BCD byte helpers, shared by the TDCS ACK, TCC and KLW parsers. */
#if defined(ENABLE_FEAT_F4HWN_TDCS_ACK) || defined(ENABLE_FEAT_F4HWN_TCC) || \
    defined(ENABLE_FEAT_F4HWN_KLW)
static uint8_t bcd2(uint8_t v)
{
    return (uint8_t)(((v >> 4) & 0x0Fu) * 10u + (v & 0x0Fu));
}
#endif

/* True when both nibbles are a decimal digit. 0xFF is the usual "no value"
 * filler, and bcd2() would turn it into 165; a field that is not BCD stays
 * unknown instead of showing 16665. */
#define BCD_OK(v) ((((v) & 0x0Fu) <= 9u) && (((v) >> 4) <= 9u))

#ifdef ENABLE_FEAT_F4HWN_KLW
/* Two BCD bytes -> 0..9999, or 0xFFFF when either is not BCD.  One shared
 * copy keeps the two call sites in klw_frame() from duplicating the check. */
__attribute__((noinline))
static uint16_t bcd4(uint8_t hi, uint8_t lo)
{
    if (!BCD_OK(hi) || !BCD_OK(lo))
        return 0xFFFFu;
    return (uint16_t)(bcd2(hi) * 100u + bcd2(lo));
}
#endif

static uint16_t crc16(const uint8_t *p, uint16_t n, uint16_t init)
{
    uint16_t crc = init;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (uint8_t i = 0; i < 8u; i++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
    }
    return crc;
}

/* |I| + |Q| approximation, as APRS RX. */
static int32_t mag(int32_t i, int32_t q)
{
    if (i < 0) i = -i;
    if (q < 0) q = -q;
    if (i < q) { int32_t t = i; i = q; q = t; }
    return i + (q >> 2) + (q >> 3);
}

static char *put(char *o, const char *s)
{
    while (*s)
        *o++ = *s++;
    return o;
}

static char *putu(char *o, uint32_t v)
{
    char t[10];
    uint8_t n = 0;
    do {
        t[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v);
    while (n)
        *o++ = t[--n];
    return o;
}

static char *puthex2(char *o, uint8_t v)
{
    static const char H[] = "0123456789ABCDEF";
    *o++ = H[v >> 4];
    *o++ = H[v & 0x0Fu];
    return o;
}

/* Zero-padded unsigned, width 2..10 digits (train numbers, kilometre posts). */
static char *putpad(char *o, uint32_t v, uint8_t width)
{
    char t[10];
    uint8_t n = 0;
    do {
        t[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v && n < 10u);
    while (n < width)
        t[n++] = '0';
    while (n)
        *o++ = t[--n];
    return o;
}

/* How long ago the report was received, the way the LBJ window prints it:
 * 12s, 3m05s, 99m+ past the hour. */
static char *putage(char *o, uint16_t sec)
{
    if (sec < 60u) {
        o = putu(o, sec);
        *o++ = 's';
        return o;
    }
    uint32_t v = sec;
    const unsigned m = (unsigned)(v / 60u);
    v %= 60u;
    if (m > 99u)
        return put(o, "99m+");
    o = putu(o, m);
    *o++ = 'm';
    if (v < 10u)
        *o++ = '0';
    o = putu(o, v);
    *o++ = 's';
    return o;
}

/* ---- bit queues (ISR producer, main-loop consumer) --------------------- */
static void push_bit(uint8_t si, uint8_t b)
{
    const uint8_t nh = (uint8_t)((g.qh[si] + 1u) & (TDCS_BITQ - 1u));
    if (nh == g.qt[si])
        g.qt[si] = (uint8_t)((g.qt[si] + 1u) & (TDCS_BITQ - 1u));
    g.bits[si][g.qh[si]] = b;
    g.qh[si] = nh;
}

static bool pop_bit(uint8_t si, uint8_t *b)
{
    if (g.qt[si] == g.qh[si])
        return false;
    *b = g.bits[si][g.qt[si]];
    g.qt[si] = (uint8_t)((g.qt[si] + 1u) & (TDCS_BITQ - 1u));
    return true;
}

/* One tone magnitude with its slow peak tracker (APRS RX). */
static int32_t tone_mag(int32_t i, int32_t q, int32_t *pk)
{
    const int32_t mt = mag(i, q);
    int32_t p = *pk;
    p += (mt > p) ? ((mt - p) >> TDCS_AGC_ATT) : -(p >> TDCS_AGC_DEC);
    if (p < TDCS_PK_MIN)
        p = TDCS_PK_MIN;
    *pk = p;
    return mt;
}

/* ---- FFSK demodulator: APRS RX front-end retuned to 1200/1800 Hz -------- */
static void tdcs_sample(int32_t adc)
{
    tdcs_dem_t *m = &g.dem;
    m->dc += ((adc << 4) - m->dc) >> 6;
    const int32_t x = adc - (m->dc >> 4);
#ifdef ENABLE_FEAT_F4HWN_APRS
    const int32_t b0 = g.aprs ? APRS_BP_B0 : BP_B0;
    const int32_t a1 = g.aprs ? APRS_BP_A1 : BP_A1;
    const int32_t a2 = g.aprs ? APRS_BP_A2 : BP_A2;
    const int32_t y = (b0 * (x - m->x2) - a1 * m->y1 - a2 * m->y2) >> 14;
#else
    const int32_t y = (BP_B0 * (x - m->x2) - BP_A1 * m->y1 - BP_A2 * m->y2) >> 14;
#endif
    m->x2 = m->x1; m->x1 = x;
    m->y2 = m->y1; m->y1 = y;

    int16_t *o = m->ring[m->r];
    int32_t p;
    p = (y * TDCS_COS1200[m->r]) >> 8;              m->im += p - o[0]; o[0] = (int16_t)p;
    p = (y * TDCS_COS1200[(m->r + 6u) & 7u]) >> 8;  m->qm += p - o[1]; o[1] = (int16_t)p;
#ifdef ENABLE_FEAT_F4HWN_APRS
    /* The space tone: 1800 Hz (16-entry table, 3 cycles) for TDCS, 2200 Hz
     * (48 entries, 11 cycles) for APRS.  Its sine is a quarter table ahead. */
    {
        const int8_t *tab  = g.aprs ? APRS_COS2200 : TDCS_COS1800;
        const uint8_t tlen = g.aprs ? 48u : 16u;
        const uint8_t quad = g.aprs ? 12u : 4u;
        uint8_t k2 = (uint8_t)(m->ks + quad);
        if (k2 >= tlen)
            k2 = (uint8_t)(k2 - tlen);
        p = (y * tab[m->ks]) >> 8;   m->is += p - o[2]; o[2] = (int16_t)p;
        p = (y * tab[k2]) >> 8;      m->qs += p - o[3]; o[3] = (int16_t)p;
        if (++m->ks >= tlen)
            m->ks = 0u;
    }
#else
    p = (y * TDCS_COS1800[m->ks]) >> 8;             m->is += p - o[2]; o[2] = (int16_t)p;
    p = (y * TDCS_COS1800[(m->ks + 4u) & 15u]) >> 8; m->qs += p - o[3]; o[3] = (int16_t)p;
    m->ks = (uint8_t)((m->ks + 1u) & 15u);
#endif
    m->r = (uint8_t)((m->r + 1u) & 7u);

    const int32_t mm = tone_mag(m->im, m->qm, &m->pm);
    const int32_t ms = tone_mag(m->is, m->qs, &m->ps);
    const int32_t a = mm * m->ps;
    const int32_t b = ms * m->pm;

    for (uint8_t i = 0; i < TDCS_SLICERS; i++) {
        tdcs_slice_t *s = &g.sl[i];
        const int32_t d = a * s->wa - b * s->wb;
        s->phase += TDCS_PLL_STEP;
        if ((d > 0) != (s->dprev > 0)) {
            /* APRS RX's DPLL (App/apps/aprsrx): a fixed step and a quarter of
             * the error per transition.  The rate loop this used to carry
             * (step += e >> 10, clamped 7200..9200) is not in the upstream app
             * and could latch at the clamp after a stretch of noise, leaving
             * the bit clock 12% off for the whole page. */
            s->phase += (TDCS_PLL_CTR - s->phase) >> TDCS_PLL_SHIFT;
        }
        s->dprev = d;
        if (s->phase >= 65536) {
            s->phase -= 65536;
            push_bit(i, d > 0);
        }
    }
}

/* ---- BCH(26,16), generator 0x5B9 --------------------------------------- */
static uint16_t bch_syn(uint32_t cw)
{
    uint32_t r = cw & 0x3FFFFFFu;
    for (int i = 25; i >= 10; i--) {
        if ((r >> i) & 1u)
            r ^= TDCS_BCH_GEN << (i - 10);
    }
    return (uint16_t)(r & 0x3FFu);
}

/* Decode one 26-bit codeword: 16 data bits (MSB first) + 10 parity bits.
 * Correct one or two bit errors; an uncorrectable word keeps its raw data and
 * is left to the CRC. */
static uint16_t bch_decode(uint32_t cw, uint8_t *err)
{
    const uint16_t s = bch_syn(cw);
    if (s == 0u) {
        *err = 0u;
        return (uint16_t)((cw >> 10) & 0xFFFFu);
    }

    uint16_t syn1[TDCS_CW_BITS];
    for (uint8_t p = 0; p < TDCS_CW_BITS; p++)
        syn1[p] = bch_syn(1u << p);

    for (uint8_t p = 0; p < TDCS_CW_BITS; p++) {
        if (syn1[p] == s) {
            cw ^= 1u << p;
            *err = 1u;
            return (uint16_t)((cw >> 10) & 0xFFFFu);
        }
    }
    for (uint8_t p = 0; p < TDCS_CW_BITS; p++) {
        for (uint8_t q = (uint8_t)(p + 1u); q < TDCS_CW_BITS; q++) {
            if ((uint16_t)(syn1[p] ^ syn1[q]) == s) {
                cw ^= (1u << p) | (1u << q);
                *err = 2u;
                return (uint16_t)((cw >> 10) & 0xFFFFu);
            }
        }
    }

    *err = 3u;
    return (uint16_t)((cw >> 10) & 0xFFFFu);
}

#ifdef ENABLE_LBJ_HIDE9
/* LBJRadio hides the two train-number blocks that are not real services:
 * 90001..91998 and 93001..94998. */
static bool train_hidden_range(uint32_t v)
{
    return (v >= 90001u && v <= 91998u) || (v >= 93001u && v <= 94998u);
}

/* The same blocks for the string forms (TDCS ACK, TCC): skip spaces, keep a
 * class-letter prefix, parse the digits and ignore leading zeros. */
static bool train_hidden_str(const char *t)
{
    uint8_t i = 0u;

    while (t[i] == ' ')
        i++;
    if (t[i] < '0' || t[i] > '9')
        return false;          /* a class prefix: K9..., G9..., never hidden */

    uint32_t v = 0;
    uint8_t n = 0u;
    while (t[i] >= '0' && t[i] <= '9') {
        if (n >= 9u)
            return false;      /* not a normal train number */
        v = v * 10u + (uint32_t)(t[i] - '0');
        i++;
        n++;
    }
    return train_hidden_range(v);
}
#endif

/* ---- TDCS ACK: TB/T 3231 table 7 --------------------------------------- */
/* Automatic confirmation, manual sign-off and shunting request travel on the
 * TDCS (wireless train-number check) channel, in a 0x88 frame whose 48-byte
 * payload is table 7. They are kept in their own history: a confirmation is
 * not a train-number report. The signing position gives the LBJ-style distance
 * and map QR. */
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
static void alert(uint8_t setting);

static uint32_t ack_bcd(const uint8_t *p, uint8_t n)
{
    uint32_t v = 0u;

    for (uint8_t i = 0; i < n; i++) {
        if (!BCD_OK(p[i]))
            return 0xFFFFFFFFu;
        v = v * 100u + bcd2(p[i]);
    }
    return v;
}

static void ack_str(char *dst, const uint8_t *src, uint8_t n)
{
    uint8_t k = 0u;

    for (uint8_t i = 0; i < n; i++) {
        const uint8_t c = src[i];
        if (c >= 0x20u && c < 0x7Fu)
            dst[k++] = (char)c;
    }
    while (k && dst[k - 1u] == ' ')
        k--;
    dst[k] = '\0';
}

/* Pure numeric train numbers in the two hidden blocks are dropped only on the
 * LBJRadio builds; Fusion shows everything. A class letter in front (K9, G9)
 * is never hidden. */
static bool ack_train_hidden(const char *t)
{
#ifdef ENABLE_LBJ_HIDE9
    return train_hidden_str(t);
#else
    (void)t;
    return false;
#endif
}

/* Table 7 签收地点经纬度: longitude 5 BCD (2 degrees + 3 minutes), latitude
 * 4 BCD (1 degree + 3 minutes). Minutes are MM.mmmm. */
static void ack_fix(const uint8_t *p, ack_rec_t *a)
{
    const uint32_t lonDeg = ack_bcd(p + 0u, 2u);
    const uint32_t lonMin = ack_bcd(p + 2u, 3u);
    const uint32_t latDeg = ack_bcd(p + 5u, 1u);
    const uint32_t latMin = ack_bcd(p + 6u, 3u);

    if (lonDeg == 0xFFFFFFFFu || lonMin == 0xFFFFFFFFu ||
        latDeg == 0xFFFFFFFFu || latMin == 0xFFFFFFFFu)
        return;
    if (lonDeg > 180u || latDeg > 90u || lonMin >= 600000u || latMin >= 600000u)
        return;

    a->lon6 = lonDeg * 1000000u + (lonMin * 5u) / 3u;
    a->lat6 = latDeg * 1000000u + (latMin * 5u) / 3u;
    a->fix  = 1u;
}

static void ack_store(const ack_rec_t *a)
{
    int found = -1;

    for (uint8_t i = 0; i < g.acount; i++) {
        if (g.arec[i].type == a->type &&
            strcmp(g.arec[i].train, a->train) == 0 &&
            strcmp(g.arec[i].loco, a->loco) == 0 &&
            strcmp(g.arec[i].num, a->num) == 0 &&
            (uint16_t)(g.sec - g.arec[i].sec) <= TDCS_MERGE_SECS) {
            found = (int)i;
            break;
        }
    }

    if (found >= 0) {
        g.arec[found] = *a;
        g.arec[found].sec  = g.sec;
        g.arec[found].rssi = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band]);
    } else {
        if (g.acount < ACK_HISTORY)
            g.acount++;
        for (uint8_t i = (uint8_t)(g.acount - 1u); i > 0u; i--)
            g.arec[i] = g.arec[i - 1u];
        g.arec[0] = *a;
        g.arec[0].sec  = g.sec;
        g.arec[0].rssi = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band]);
    }

    /* The receipt just stored carries g.sec, so it is the newest entry of the
     * merged list: position 0. */
    merged_rebuild();
    if (hist_owns_window(2u)) {
        g.cur  = 0u;
        g.page = 0u;
    }

    g.dirty = true;
    alert(gRalAlert);

    if (!g.dismissed) {
#ifdef ENABLE_FEAT_F4HWN_LBJ
        if (LBJ_PopupActive())
            return;
#endif
        if (!hist_owns_window(2u))
            return;
        if (!g.popup)
            g.pinned = false;
        g.kind  = 0u;          /* the merged TDCS + receipt list */
        g.popup = true;
    }
    g.popSec = g.sec;
    BACKLIGHT_TurnOn();
}

/* One 0x88 information field carrying table 7. */
static bool ack_frame(const uint8_t *f, uint16_t len)
{
    if (len < 61u)
        return false;
    if (f[0] != 0x0Cu || f[9] != 0x88u)
        return false;

    const uint8_t m = f[10];
    if (m < ACK_HDR_BYTES)
        return false;
    if (f[1] != (uint8_t)(m + 11u))
        return false;
    if ((uint16_t)f[1] + 2u > len)
        return false;

    const uint16_t rx = (uint16_t)(((uint16_t)f[f[1]] << 8) | f[f[1] + 1u]);
    if (crc16(f, f[1], 0x0000u) != rx)
        return false;

    const uint8_t *p = f + 11u;
    if (p[0] != 0x81u && p[0] != 0x82u && p[0] != 0x91u)
        return false;

    ack_rec_t a;
    memset(&a, 0, sizeof a);
    a.type = p[0];
    a.func = p[1];
    memcpy(a.date, p + 2u, 3u);
    memcpy(a.time, p + 5u, 3u);
    ack_str(a.train, p + 8u, 7u);
    ack_str(a.loco, p + 15u, 8u);
    a.placeLo = p[23];
    ack_str(a.num, p + 24u, 6u);

    const uint32_t km = le24(p + 30u);
    if (km != 0xFFFFFFu) {
        a.kmValid = 1u;
        a.kmAbs   = km & 0x3FFFFFu;
        a.kmNeg   = (km & 0x800000u) ? 1u : 0u;
        a.kmInc   = (km & 0x400000u) ? 1u : 0u;
    }
    ack_fix(p + 33u, &a);
    a.placeHi = p[42];
    a.pkt = p[47];

    if (ack_train_hidden(a.train))
        return false;

    ack_store(&a);
    return true;
}
#endif /* ENABLE_FEAT_F4HWN_TDCS_ACK */

/* ---- decoded TCC frame (TB/T 3231, 450 MHz dispatch command) ----------- */
#ifdef ENABLE_FEAT_F4HWN_TCC
static void alert(uint8_t setting);

/* Packed BCD to a number; 0xFFFFFFFF when a nibble is not a digit. */
static uint32_t tcc_bcd(const uint8_t *p, uint8_t n)
{
    uint32_t v = 0u;

    for (uint8_t i = 0; i < n; i++) {
        if (!BCD_OK(p[i]))
            return 0xFFFFFFFFu;
        v = v * 100u + bcd2(p[i]);
    }
    return v;
}

/* Copy an ASCII field, drop anything that is not printable, trim the trailing
 * spaces the standard pads with, and terminate it. */
static void tcc_str(char *dst, const uint8_t *src, uint8_t n)
{
    uint8_t k = 0u;

    for (uint8_t i = 0; i < n; i++) {
        const uint8_t c = src[i];
        if (c >= 0x20u && c < 0x7Fu)
            dst[k++] = (char)c;
    }
    while (k && dst[k - 1u] == ' ')
        k--;
    dst[k] = '\0';
}

/* The same two hidden blocks the TDCS and LBJ windows use. Leading zeros do
 * not count, and a class letter in front makes it a different kind of number,
 * so K9xxxx, G9xxxx and the like are kept. */
static bool tcc_train_hidden(const char *t)
{
#ifdef ENABLE_LBJ_HIDE9
    return train_hidden_str(t);
#else
    (void)t;
    return false;
#endif
}

/* 表7 签收地点经纬度: longitude 5 BCD bytes (2 degrees + 3 minutes), latitude
 * 4 BCD bytes (1 degree + 3 minutes). The minutes are MM.mmmm, the same
 * degrees-and-minutes form the LBJ detail block carries; all-FF is "no fix". */
static void tcc_fix(const uint8_t *p, tcc_ack_t *a)
{
    const uint32_t lonDeg = tcc_bcd(p + 0u, 2u);
    const uint32_t lonMin = tcc_bcd(p + 2u, 3u);
    const uint32_t latDeg = tcc_bcd(p + 5u, 1u);
    const uint32_t latMin = tcc_bcd(p + 6u, 3u);

    if (lonDeg == 0xFFFFFFFFu || lonMin == 0xFFFFFFFFu ||
        latDeg == 0xFFFFFFFFu || latMin == 0xFFFFFFFFu)
        return;
    if (lonDeg > 180u || latDeg > 90u || lonMin >= 600000u || latMin >= 600000u)
        return;

    /* 1e-6 degree: deg * 1e6 + minutes * (1e6 / 600000) = deg * 1e6 + min*5/3 */
    a->lon6 = lonDeg * 1000000u + (lonMin * 5u) / 3u;
    a->lat6 = latDeg * 1000000u + (latMin * 5u) / 3u;
    a->fix  = 1u;
}

/* Store a table 5 command. Packet 2 of the same command is appended to packet
 * 1; anything else (a new command, packet 1 again, packet 3/4) replaces the
 * record. Only one record is kept: TCC commands are rare and the body of two
 * packets already fills the RAM this build can spare. */
static void tcc_cmd_store(const tcc_cmd_t *c)
{
    bool append = false;

    if (g.tccValid && c->pkt > 1u &&
        c->pkt == (uint8_t)(g.tcc.pkt + 1u) &&
        (uint16_t)(g.sec - g.tcc.sec) <= TDCS_MERGE_SECS &&
        c->func == g.tcc.func && c->total == g.tcc.total &&
        strcmp(c->train, g.tcc.train) == 0 &&
        strcmp(c->loco, g.tcc.loco) == 0 &&
        strcmp(c->num, g.tcc.num) == 0)
        append = true;

    if (append) {
        uint16_t n = g.tcc.textLen;
        uint16_t add = c->textLen;

        if ((uint32_t)n + add > TCC_TEXT_MAX)
            add = (uint16_t)(TCC_TEXT_MAX - n);
        memcpy(g.tcc.text + n, c->text, add);
        g.tcc.textLen = (uint16_t)(n + add);
        g.tcc.pkt     = c->pkt;
        g.tcc.sec     = g.sec;
        g.tcc.rssi    = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band]);
    } else {
        memset(&g.tcc, 0, sizeof g.tcc);
        g.tcc.func = c->func;
        g.tcc.total = c->total;
        g.tcc.pkt = c->pkt;
        g.tcc.status = c->status;
        g.tcc.placeLo = c->placeLo;
        g.tcc.placeHi = c->placeHi;
        memcpy(g.tcc.date, c->date, sizeof g.tcc.date);
        memcpy(g.tcc.time, c->time, sizeof g.tcc.time);
        memcpy(g.tcc.send, c->send, sizeof g.tcc.send);
        memcpy(g.tcc.train, c->train, sizeof g.tcc.train);
        memcpy(g.tcc.loco, c->loco, sizeof g.tcc.loco);
        memcpy(g.tcc.num, c->num, sizeof g.tcc.num);
        memcpy(g.tcc.sender, c->sender, sizeof g.tcc.sender);
        g.tcc.textLen = c->textLen > TCC_TEXT_MAX ? TCC_TEXT_MAX : c->textLen;
        memcpy(g.tcc.text, c->text, g.tcc.textLen);
        g.tcc.sec  = g.sec;
        g.tcc.rssi = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band]);
        g.tccValid = true;
        if (!g.popup || g.kind == 2u)
            g.page = 0u;       /* a new command starts on its first page */
    }

    g.dirty = true;
    alert(gEeprom.TCC_ALERT);

    if (!g.dismissed) {
#ifdef ENABLE_FEAT_F4HWN_LBJ
        if (LBJ_PopupActive())
            return;
#endif
        if (!hist_owns_window(2u))
            return;
        if (!g.popup)
            g.pinned = false;
        g.kind  = 2u;
        g.popup = true;
    }
    g.popSec = g.sec;
    BACKLIGHT_TurnOn();
}

/* Attach a table 7 reply to the command it belongs to. The reply is not a
 * record of its own: it carries the train's signing position, which is what
 * the window's distance and map QR use. A reply with no matching command is
 * ignored (the command was missed or has already been replaced). */
static void tcc_ack_apply(const tcc_ack_t *a)
{
    if (!g.tccValid)
        return;
    if (a->func != g.tcc.func ||
        strcmp(a->train, g.tcc.train) != 0 ||
        strcmp(a->loco, g.tcc.loco) != 0 ||
        strcmp(a->num, g.tcc.num) != 0)
        return;

    g.tcc.haveAck = 1u;
    g.tcc.ackType = a->type;
    memcpy(g.tcc.ackDate, a->date, sizeof g.tcc.ackDate);
    memcpy(g.tcc.ackTime, a->time, sizeof g.tcc.ackTime);
    g.tcc.kmValid = a->kmValid;
    g.tcc.kmNeg   = a->kmNeg;
    g.tcc.kmInc   = a->kmInc;
    g.tcc.kmAbs   = a->kmAbs;
    g.tcc.fix     = a->fix;
    g.tcc.lat6    = a->lat6;
    g.tcc.lon6    = a->lon6;
    g.dirty = true;
}

/* One 0x88 information field: table 5 when the first byte is 01..20, table 7
 * when it is 81/82/91. Returns true when the frame was accepted. */
/* Debug: keep the first bytes of the last frame and open the window even when
 * the frame does not check out. The RAW page shows them next to the counters. */
#ifdef ENABLE_TCC_DEBUG_RAW
static char *puthex26(char *o, uint32_t v)
{
    static const char H[] = "0123456789ABCDEF";

    for (int8_t s = 24; s >= 0; s -= 4)
        *o++ = H[(v >> s) & 0x0Fu];
    return o;
}

/* A sync match is already worth showing: open the RAW page before the frame
 * has a chance to fail the length/CRC checks. */
static void tcc_sync_store(void)
{
    memset(&g.tcc, 0, sizeof g.tcc);
    g.tcc.sec = g.sec;
    g.tccValid = true;
    g.dirty = true;
    g.tccRawLen = 0;
    g.tccCwValid = false;

    if (!g.popup && !g.dismissed) {
        g.kind   = 2u;
        g.page   = 2u;          /* the RAW page */
        g.popup  = true;
        g.pinned = false;
    }
    g.popSec = g.sec;
    BACKLIGHT_TurnOn();
}
#endif

/* Debug: keep the first bytes of the last frame and open the window even when
 * the frame does not check out. The RAW page shows them next to the counters. */
#ifdef ENABLE_TCC_DEBUG_RAW
static void tcc_raw_store(void)
{
    memset(&g.tcc, 0, sizeof g.tcc);
    g.tcc.sec = g.sec;
    g.tcc.textLen = 0;
    g.tccValid = true;
    g.dirty = true;

    if (!g.dismissed) {
#ifdef ENABLE_FEAT_F4HWN_LBJ
        if (LBJ_PopupActive())
            return;
#endif
        if (!hist_owns_window(2u))
            return;
        if (!g.popup)
            g.pinned = false;
        g.kind  = 2u;
        g.popup = true;
        g.page  = 0u;
    }
    g.popSec = g.sec;
    BACKLIGHT_TurnOn();
}
#endif

static bool tcc_frame(const uint8_t *f, uint16_t len)
{
#ifdef ENABLE_TCC_DEBUG_RAW
    g.tccFrames++;
    g.tccRawLen = (uint8_t)(len > sizeof g.tccRaw ? sizeof g.tccRaw : len);
    memcpy(g.tccRaw, f, g.tccRawLen);
#endif
    if (len < 61u)
        return false;
    if (f[0] != 0x0Cu) {
#ifdef ENABLE_TCC_DEBUG_RAW
        tcc_raw_store();
#endif
        return false;
    }
    if (f[9] != 0x88u) {
#ifdef ENABLE_TCC_DEBUG_RAW
        g.tccCrcOk = false;
        tcc_raw_store();
        return true;
#else
        return false;
#endif
    }

    const uint8_t m = f[10];
    if (m < TCC_HDR_BYTES || m > 238u) {
#ifdef ENABLE_TCC_DEBUG_RAW
        g.tccCrcOk = false;
        tcc_raw_store();
        return true;
#else
        return false;
#endif
    }
    if (f[1] != (uint8_t)(m + 11u)) {
#ifdef ENABLE_TCC_DEBUG_RAW
        g.tccCrcOk = false;
        tcc_raw_store();
        return true;
#else
        return false;
#endif
    }
    if ((uint16_t)f[1] + 2u > len)
        return false;

    const uint16_t rx = (uint16_t)(((uint16_t)f[f[1]] << 8) | f[f[1] + 1u]);
    const bool crc_ok = (crc16(f, f[1], 0x0000u) == rx);
#ifdef ENABLE_TCC_DEBUG_RAW
    g.tccCrcOk = crc_ok;
    if (crc_ok)
        g.tccCrc++;
#else
    if (!crc_ok)
        return false;
#endif

    const uint8_t *p = f + 11u;

    if (p[0] >= 0x80u) {
        /* 表7: automatic confirmation, manual sign-off, shunting request. */
        if (p[0] != 0x81u && p[0] != 0x82u && p[0] != 0x91u) {
#ifdef ENABLE_TCC_DEBUG_RAW
            tcc_raw_store();
            return true;
#else
            return false;
#endif
        }

        tcc_ack_t a;
        memset(&a, 0, sizeof a);
        a.type = p[0];
        a.func = p[1];
        memcpy(a.date, p + 2u, 3u);
        memcpy(a.time, p + 5u, 3u);
        tcc_str(a.train, p + 8u, 7u);
        tcc_str(a.loco, p + 15u, 8u);
        a.placeLo = p[23];
        tcc_str(a.num, p + 24u, 6u);

        const uint32_t km = le24(p + 30u);
        if (km != 0xFFFFFFu) {
            a.kmValid = 1u;
            a.kmAbs   = km & 0x3FFFFFu;
            a.kmNeg   = (km & 0x800000u) ? 1u : 0u;
            a.kmInc   = (km & 0x400000u) ? 1u : 0u;
        }
        tcc_fix(p + 33u, &a);
        a.placeHi = p[42];

        if (tcc_train_hidden(a.train))
            return false;
        tcc_ack_apply(&a);
        return true;
    }

    if (p[0] == 0x00u || p[0] > 0x20u) {
#ifdef ENABLE_TCC_DEBUG_RAW
        tcc_raw_store();
        return true;
#else
        return false;
#endif
    }

    tcc_cmd_t c;
    memset(&c, 0, sizeof c);
    c.func = p[0];
    memcpy(c.date, p + 1u, 3u);
    memcpy(c.time, p + 4u, 3u);
    memcpy(c.send, p + 7u, 3u);
    tcc_str(c.train, p + 10u, 7u);
    tcc_str(c.loco, p + 17u, 8u);
    c.placeLo = p[25];
    tcc_str(c.num, p + 26u, 6u);
    memcpy(c.sender, p + 32u, 8u);
    c.sender[8] = '\0';
    c.status = p[40];
    c.placeHi = p[41];
    c.total = p[46];
    c.pkt = p[47];
    c.text = p + TCC_HDR_BYTES;
    c.textLen = (uint16_t)(m - TCC_HDR_BYTES);
    if (c.textLen > TCC_TEXT_MAX)
        c.textLen = TCC_TEXT_MAX;

#ifndef ENABLE_TCC_DEBUG_RAW
    if (c.total == 0u || c.pkt == 0u || c.pkt > c.total)
        return false;
    if (tcc_train_hidden(c.train))
        return false;
#else
    if (tcc_train_hidden(c.train)) {
        tcc_raw_store();
        return true;
    }
#endif

    tcc_cmd_store(&c);
    return true;
}
#endif /* ENABLE_FEAT_F4HWN_TCC */

/* ---- decoded TDCS frame ------------------------------------------------ */
static void tdcs_store(const tdcs_msg_t *m);
#ifdef ENABLE_FEAT_F4HWN_KLW
static void klw_store(const klw_msg_t *k);
static bool klw_frame(const uint8_t *f, uint16_t len);
static bool rx_is_klw(void);
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
static bool rx_is_tcc(void);
#endif

__attribute__((noinline))
static bool tdcs_frame(const uint8_t *f, uint16_t len)
{
#ifdef ENABLE_FEAT_F4HWN_TCC
    if (rx_is_tcc())
        return tcc_frame(f, len);
#endif
#ifdef ENABLE_FEAT_F4HWN_KLW
    if (rx_is_klw())
        return klw_frame(f, len);
#endif
#if defined(ENABLE_FEAT_F4HWN_TDCS_ACK)
    /* A table 7 reply travels on the TDCS channel, in a 0x88 frame. */
    if (f[9] == 0x88u)
        return ack_frame(f, len);
#elif defined(ENABLE_FEAT_F4HWN_TCC)
    if (f[9] == 0x88u)
        return tcc_frame(f, len);
#endif

    if (len < TDCS_FRAME_BYTES)
        return false;
    if (f[0] != 0x0Cu || f[1] != 43u || f[10] != 32u)
        return false;
    /* The 3F 1F pair is the fixed part of the 40-bit address (TB/T 3325
     * table 9: 003F1F0000H); the station and locomotive parts around it vary,
     * so only the magic pair is checked here. */
    if (f[3] != 0x3Fu || f[4] != 0x1Fu)
        return false;

    const bool test = (f[7] == 0xFFu && f[8] == 0xFFu && f[9] == 0xFFu);
    if (!test) {
        if (f[7] != 0x1Fu || f[8] != 0x8Cu || f[9] != 0x30u)
            return false;
    }
    if ((uint16_t)f[1] + 2u != (uint16_t)f[10] + 13u)
        return false;

    const uint16_t rx = (uint16_t)(((uint16_t)f[43] << 8) | f[44]);
    const bool ok = (crc16(f, TDCS_FRAME_BYTES - 2u, 0x0000u) == rx);
    if (!ok) {
#ifndef TDCS_ACCEPT_BAD_CRC
        return false;
#endif
    }

    tdcs_msg_t m;
    memset(&m, 0, sizeof m);
    const uint8_t *p = f + 11u;

    m.sig       = (uint8_t)(p[0] & 0x0Fu);
    m.sig_type  = (uint8_t)(p[1] & 0x07u);
    m.crew      = p[2];
    for (uint8_t i = 0; i < 4u; i++)
        m.cls[i] = (char)p[3u + i];
    m.cls[4]    = '\0';
    m.train_no  = le24(p + 7u);
    m.loco_type = p[10];
    m.loco_ext  = p[11];
    m.loco_no   = le16(p + 12u);

    const uint32_t km = le24(p + 14u);
    const bool km_test = (km == 9999888u || km == 8888888u);
    if ((km & 0x3FFFFFu) <= 999999u && !km_test) {
        m.km_valid = 1u;
        m.km_abs   = km & 0x3FFFFFu;
        m.km_neg   = (km & 0x800000u) ? 1u : 0u;
        m.km_inc   = (km & 0x400000u) ? 1u : 0u;
    }

    m.speed      = (uint16_t)(le24(p + 17u) & 0x3FFu);
    m.weight     = le16(p + 20u);
    m.length10   = le16(p + 22u);
    m.cars       = p[24];
    m.station    = p[25];
    m.station_ext= p[26];
    m.section    = p[27];
    m.route      = p[28];
    m.driver     = le16(p + 29u);
    m.driver_ext = p[31];
    m.test       = (test || km_test) ? 1u : 0u;
    m.crc_ok     = ok ? 1u : 0u;

#ifdef ENABLE_LBJ_HIDE9
    /* LBJRadio drops the 90001..91998 and 93001..94998 train-number blocks
     * before anything is stored, shown or announced.  The TDCS number is
     * numeric; its class is a separate field, so only the number is checked. */
    if (train_hidden_range(m.train_no))
        return false;
#endif

    tdcs_store(&m);

    /* Hand the raw 45-byte frame to the web page (the host parses the 18
     * fields itself), so the browser shows exactly the frames the popup got. */
    RX_EVENT_Tdcs(f, (uint8_t)TDCS_FRAME_BYTES);
    return true;
}

#ifdef ENABLE_FEAT_F4HWN_KLW
/* ---- decoded KLW (end-of-train) frame ---------------------------------- */
/* TB/T 2973 table 12: the six bytes it defines are 机车号 (4 BCD digits),
 * 命令 (high byte reserved, low byte from table 13) and 参数 (4 BCD digits, the
 * thousands one always 0).  A longer information field is not defined by the
 * standard, so everything past those six bytes is ignored. */
static bool klw_frame(const uint8_t *f, uint16_t len)
{
    if (len < 19u)
        return false;
    if (f[0] != 0x0Cu || f[2] != 0x41u || f[3] != 0x3Fu || f[4] != 0x1Fu ||
        f[9] != 0xA5u)      /* mode, address magic, function code */
        return false;

    const uint8_t m = f[10];
    if (m < 6u || m > KLW_RAW_MAX)
        return false;
    if ((uint16_t)f[1] + 2u != (uint16_t)m + 13u)
        return false;
    if ((uint16_t)m + 13u != (uint16_t)len)
        return false;

    const uint16_t rx = (uint16_t)(((uint16_t)f[m + 11u] << 8) | f[m + 12u]);
    if (crc16(f, (uint16_t)(m + 11u), 0x0000u) != rx)
        return false;

    klw_msg_t k;
    memset(&k, 0, sizeof k);
    k.loco   = bcd4(f[11], f[12]);
    k.cmd    = f[14];
    k.param  = bcd4(f[15], f[16]);
    k.len    = m;
    k.crc_ok = 1u;
    memcpy(k.raw, f + 11, m);

    klw_store(&k);
    return true;
}
#endif

/* ---- 31/32-bit sync, then 26-bit BCH codewords ------------------------ */
static void tdcs_framer_bit(tdcs_framer_t *f, uint8_t bit)
{
    f->sr = (f->sr << 1) | (bit & 1u);

    if (f->state == 0u) {
        /* TB/T 3052 says 31 bit, the TDCS_FFSK_params notes say 32 bit; try
         * both.  The 32-bit window of a 31-bit sync has the last preamble bit
         * (1) on top, so compare both widths and their complements. */
        const uint32_t w31 = f->sr & 0x7FFFFFFFu;
        const uint8_t e31n = pc32(w31 ^ TDCS_SYNC);
        const uint8_t e31i = pc32(w31 ^ TDCS_SYNC31_INV);
        const uint8_t e32n = pc32(f->sr ^ TDCS_SYNC);
        const uint8_t e32i = pc32(f->sr ^ TDCS_SYNC32_INV);

        uint8_t best = e31n, inv = 0u;
        if (e31i < best) { best = e31i; inv = 1u; }
        if (e32n < best) { best = e32n; inv = 0u; }
        if (e32i < best) { best = e32i; inv = 1u; }

        if (best <= 2u) {
#ifdef ENABLE_TCC_DEBUG_RAW
            if (rx_is_tcc()) {
                g.tccSync++;
                if (!g.popup)
                    tcc_sync_store();
            }
#endif
            f->inv   = inv;
            f->state = 1u;
            memset(&f->col, 0, sizeof f->col);
        }
        return;
    }

    tdcs_collector_t *c = &f->col;
    if (c->done) {
        f->state = 0u;
        return;
    }

    const uint8_t b = f->inv ? (uint8_t)!bit : bit;
    c->cw = (c->cw << 1) | b;
    if (++c->cw_bits < TDCS_CW_BITS)
        return;
    c->cw_bits = 0u;

#ifdef ENABLE_TCC_DEBUG_RAW
    const uint32_t raw_cw = c->cw;
#endif
    uint8_t err;
    const uint16_t data = bch_decode(c->cw, &err);
    (void)err;
    c->cw = 0u;

    if ((uint16_t)c->nbytes + 2u <= TDCS_FRAME_PAD) {
        c->frame[c->nbytes++] = (uint8_t)(data >> 8);
        c->frame[c->nbytes++] = (uint8_t)(data & 0xFFu);
    }
    c->cw_index++;

    if (c->cw_index == 1u) {
        /* The first codeword carries f[0] and f[1].  TDCS is 43; KLW is
         * 11 + m with m one of 6/11/15/17, i.e. 17/22/26/28.  TCC is
         * 11 + m with m 48..244, i.e. 59..255; its table 7 reply is the
         * 48-byte case, 59, which is also accepted on the TDCS channel. */
        const uint8_t fl = c->frame[1];
#ifdef ENABLE_TCC_DEBUG_RAW
        if (rx_is_tcc()) {
            /* Show f[0]/f[1] even when the length check below rejects it. */
            g.tccRaw[0] = c->frame[0];
            g.tccRaw[1] = c->frame[1];
            g.tccRawLen = 2u;
            g.tccCw = raw_cw;
            g.tccCwValid = true;
        }
#endif
        bool fl_ok;
#ifdef ENABLE_FEAT_F4HWN_TCC
        if (rx_is_tcc())
            fl_ok = (fl >= 59u && fl <= 249u);
        else
#endif
#ifdef ENABLE_FEAT_F4HWN_KLW
            fl_ok = (fl == 43u || fl == 17u || fl == 22u || fl == 26u ||
                     fl == 28u
#if defined(ENABLE_FEAT_F4HWN_TCC) || defined(ENABLE_FEAT_F4HWN_TDCS_ACK)
                     || fl == 59u
#endif
                    );
#else
            fl_ok = (fl == 43u
#if defined(ENABLE_FEAT_F4HWN_TCC) || defined(ENABLE_FEAT_F4HWN_TDCS_ACK)
                     || fl == 59u
#endif
                    );
#endif
        if (c->frame[0] != 0x0Cu || !fl_ok) {
            c->done = 1u;
            f->state = 0u;
            return;
        }
        c->total_cw = (uint8_t)(((uint16_t)fl + 3u) / 2u);
        if (c->total_cw < 2u || c->total_cw > TDCS_CW_COUNT) {
            c->done = 1u;
            f->state = 0u;
            return;
        }
    }

    if (c->cw_index >= c->total_cw) {
        c->done = 1u;
        f->state = 0u;
        /* The codeword stream is padded to an even byte count, so an odd frame
         * (TDCS 45, KLW 19/28) carries one 0x00 outside the CRC. Hand the
         * decoder the declared length, not the padded one: otherwise the KLW
         * 6-byte frame (19 bytes) fails its exact-length check. */
        tdcs_frame(c->frame, (uint16_t)c->frame[1] + 2u);
    }
}

#ifdef ENABLE_FEAT_F4HWN_APRS
/* ---- APRS: HDLC + AX.25 UI frame on the same bits ----------------------- */
/* The frame is an AX.25 UI frame: the address field ends at the SSID byte with
 * bit 0 set, then control 0x03 and PID 0xF0.  Rejects the noise burst that
 * passes the 16-bit FCS about once a day. */
static bool aprs_is_ui(const uint8_t *f, uint16_t n)
{
    const uint16_t end = (uint16_t)(n - 2u);
    uint16_t e = 13u;

    while (!(f[e] & 1u) && e + 7u < end)
        e += 7u;
    return (f[e] & 1u) && e + 2u < end && f[e + 1] == 0x03u && f[e + 2] == 0xF0u;
}

static bool aprs_call_char(uint8_t c)
{
    return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ';
}

/* "F4HWN-7" from one 7-byte AX.25 address. */
static char *aprs_call(char *o, const uint8_t *a)
{
    for (uint8_t i = 0; i < 6u; i++) {
        const char c = (char)(a[i] >> 1);
        if (c != ' ')
            *o++ = c;
    }
    const uint8_t ssid = (uint8_t)((a[6] >> 1) & 15u);
    if (ssid) {
        *o++ = '-';
        if (ssid >= 10u)
            *o++ = (char)('0' + ssid / 10u);
        *o++ = (char)('0' + ssid % 10u);
    }
    *o = '\0';
    return o;
}

static void alert(uint8_t setting);   /* the history section's LED / beep */

/* A good frame: keep the calls and the raw information field.  No history and
 * no parsing; the newest frame replaces the previous one. */
static void aprs_accept(const aprs_sl_t *m)
{
    const uint8_t *f = m->buf;
    const uint16_t n = m->n;
    uint16_t e = 13u;

    while (!(f[e] & 1u) && e + 7u < (uint16_t)(n - 2u))
        e += 7u;
    if (!(f[e] & 1u) || (uint16_t)(e + 3u) >= (uint16_t)(n - 2u))
        return;

    (void)aprs_call(g.aprsRec.src, f + 7u);   /* the second address is the source */
    (void)aprs_call(g.aprsRec.dst, f);

    const uint16_t start = (uint16_t)(e + 3u);
    uint16_t len = (uint16_t)(n - 2u - start);
    if (len > APRS_INFO_MAX - 1u)
        len = APRS_INFO_MAX - 1u;

    char *o = g.aprsRec.info;
    for (uint16_t i = 0; i < len; i++) {
        const uint8_t c = f[start + i];
        *o++ = (c < 0x20u || c > 0x7Eu) ? '.' : (char)c;
    }
    *o = '\0';

    g.aprsRec.len   = (uint8_t)len;
    g.aprsRec.type  = f[start];
    g.aprsRec.sec   = g.sec;
    g.aprsRec.rssi  = gRxVfo
                    ? (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band])
                    : 0;
    g.aprsRec.valid = true;

    /* Same as tdcs_store(): a decoded frame opens the shared window unless the
     * operator closed it or another protocol's window is already up.  This is
     * what makes APRS behave like TDCS instead of waiting for MSGBOX. */
    g.cur   = 0u;
    g.page  = 0u;
    g.dirty = true;
    alert(gRalAlert);
#ifdef ENABLE_FEAT_F4HWN_LBJ
    if (LBJ_PopupActive())
        return;
#endif
    if (g.popup && g.kind != 4u)
        return;
    if (!g.dismissed) {
        if (!g.popup)
            g.pinned = false;   /* opened by a report: TDCPOP applies */
        g.kind  = 4u;
        g.popup = true;
    }
    g.popSec = g.sec;
    BACKLIGHT_TurnOn();
}

/* HDLC after NRZI: flags, bit de-stuffing, the FCS and the UI check.  The
 * same routine as the APRS RX app's hdlcBit(), one call per slicer. */
__attribute__((noinline))
static void aprs_framer_bit(aprs_sl_t *m, uint8_t b)
{
    if (m->bits < 255u)
        m->bits++;
    m->sr = (uint8_t)((m->sr >> 1) | (b << 7));
    if (m->sr == 0x7Eu) {
        const bool ok = m->inframe && m->n >= APRS_FRAME_MIN &&
                        m->crc == 0xF0B8u && aprs_is_ui(m->buf, m->n);
        m->pre = m->bits == 8u;
        m->bits = 0u;
        if (ok)
            aprs_accept(m);
        m->inframe = 1u;
        m->hdr = 1u;
        m->n = 0u;
        m->crc = 0xFFFFu;
        m->ones = m->byte = m->nb = 0u;
        return;
    }
    if (b) {
        if (++m->ones > 6u) {
            m->ones = 7u;
            m->inframe = 0u;       /* abort / noise */
            return;
        }
    } else {
        if (m->ones == 5u) {
            m->ones = 0u;
            return;                /* stuffed zero */
        }
        m->ones = 0u;
    }
    if (!m->inframe)
        return;
    m->byte |= (uint8_t)(b << m->nb);
    if (++m->nb == 8u) {
        if (m->n < APRS_FRAME_MAX) {
            uint16_t c = m->crc ^ m->byte;   /* CRC-16/X.25, reflected 0x1021 */
            for (uint8_t i = 0; i < 8u; i++)
                c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0x8408u) : (uint16_t)(c >> 1);
            m->crc = c;
            if (m->n < 6u && ((m->byte & 1u) || !aprs_call_char((uint8_t)(m->byte >> 1))))
                m->hdr = 0u;
            m->buf[m->n++] = m->byte;
        } else {
            m->inframe = 0u;
        }
        m->byte = m->nb = 0u;
    }
}
#endif /* ENABLE_FEAT_F4HWN_APRS */

/* ---- LED --------------------------------------------------------------- */
/* The same announcement the LBJ window makes: four quick double flashes
 * (100 ms on / 100 off / 100 on / 500 off) when a report decodes, and the
 * carrier state otherwise.  The LED is taken over while the RX VFO is TDCS,
 * the way LBJ does it, so the radio's own blink cannot fight it. */
#define TDCS_LED_PHASES  16u

static const uint8_t TDCS_LED_TICKS[TDCS_LED_PHASES] = {
    10u, 10u, 10u, 50u,
    10u, 10u, 10u, 50u,
    10u, 10u, 10u, 50u,
    10u, 10u, 10u, 50u
};

static void ledBlinkStart(void)
{
    if (g.ledPhase)                  /* a report's repeats merge into one blink */
        return;
    g.ledPhase = TDCS_LED_PHASES;
    g.ledTick  = 0u;
    g.ledVfo   = gEeprom.RX_VFO;     /* latched: the A/B LED of the channel it came on */
}

/* One 10 ms step, from TDCS_Tick(). */
static void ledService(void)
{
    /* Not a TDCS channel, or keyed up (the red TX light is not ours): drop a
     * blink still running and leave the LED to the radio. */
    if (!TDCS_RxVfoIsTdcs() || gCurrentFunction == FUNCTION_TRANSMIT || gPttIsPressed) {
        if (g.ledPhase) {
            g.ledPhase = 0u;
            g.ledTick  = 0u;
            BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, false);
        }
        return;
    }

    if (!g.ledPhase) {
        /* Carrier: steady green while the squelch is open, red too on the B
         * channel. A decode blink takes over when a report lands, and the
         * carrier state comes back once the blink has run. */
        const bool carrier = g_SquelchLost;
        BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, carrier);
        BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, carrier && gEeprom.RX_VFO != 0u);
        return;
    }

    if (g.ledTick) {
        g.ledTick--;
        return;
    }

    /* Phases 16..1: the first is the LED on, the table says how long each one
     * lasts, and the idle branch above puts the LED back once they have run. */
    const bool on = (g.ledPhase & 1u) == 0u;
    BK4819_ToggleGpioOut(BK4819_GPIO6_PIN2_GREEN, on);
    BK4819_ToggleGpioOut(BK4819_GPIO5_PIN1_RED, on && g.ledVfo != 0u);
    g.ledTick = TDCS_LED_TICKS[TDCS_LED_PHASES - g.ledPhase];
    g.ledPhase--;
}

/* ---- history ----------------------------------------------------------- */
/* Announce a stored report the way that protocol's ALT item says: the LED,
 * the pager beep, or both. OFF announces nothing. */
static void alert(uint8_t setting)
{
    if (setting & ALERT_LED)
        ledBlinkStart();
    if (setting & ALERT_SOUND)
        RX_Alert_Sound();
}

static void tdcs_store(const tdcs_msg_t *m)
{
    int found = -1;
    for (uint8_t i = 0; i < g.tcount; i++) {
        if (g.trec[i].m.train_no == m->train_no &&
            g.trec[i].m.loco_no  == m->loco_no &&
            (uint16_t)(g.sec - g.trec[i].sec) <= TDCS_MERGE_SECS) {
            found = (int)i;
            break;
        }
    }

    if (found >= 0) {
        g.trec[found].m    = *m;
        g.trec[found].sec  = g.sec;
        g.trec[found].rssi = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band]);
    } else {
        if (g.tcount < TDCS_HISTORY)
            g.tcount++;
        for (uint8_t i = (uint8_t)(g.tcount - 1u); i > 0u; i--)
            g.trec[i] = g.trec[i - 1u];
        g.trec[0].m    = *m;
        g.trec[0].sec  = g.sec;
        g.trec[0].rssi = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band]);
    }

    /* The report just stored carries g.sec, so it is the newest entry of the
     * merged list: position 0. */
    merged_rebuild();
    if (hist_owns_window(0u)) {
        g.cur  = 0u;           /* newest first, and show it */
        g.page = 0u;
    }

    g.dirty = true;
    alert(gRalAlert);      /* a report decoded: LED / beep / both */

    /* LBJ and TDCS share the screen: whichever window is already up keeps it,
     * so the two cannot take turns covering each other.  The frame is still
     * stored, so it is there when the other window closes.  The same holds
     * between TDCS and KLW: a KLW window stays on the KLW report. */
    if (!g.dismissed) {
#ifdef ENABLE_FEAT_F4HWN_LBJ
        if (LBJ_PopupActive())
            return;
#endif
        if (!hist_owns_window(0u))
            return;
        if (!g.popup)
            g.pinned = false;      /* opened by a report: TDCPOP applies */
        g.kind  = 0u;
        g.popup = true;
    }
    g.popSec = g.sec;
    BACKLIGHT_TurnOn();
}

#ifdef ENABLE_FEAT_F4HWN_KLW
/* The end-of-train report, stored the same way. Two reports merge when they
 * come from the same locomotive with the same command inside the window. */
static void klw_store(const klw_msg_t *k)
{
    int found = -1;
    for (uint8_t i = 0; i < g.kcount; i++) {
        if (g.krec[i].k.loco == k->loco &&
            g.krec[i].k.cmd  == k->cmd &&
            (uint16_t)(g.sec - g.krec[i].sec) <= TDCS_MERGE_SECS) {
            found = (int)i;
            break;
        }
    }

    if (found >= 0) {
        g.krec[found].k    = *k;
        g.krec[found].sec  = g.sec;
        g.krec[found].rssi = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band]);
        if (hist_owns_window(1u)) {
            g.cur  = (uint8_t)found;
            g.page = 0u;
        }
    } else {
        if (g.kcount < TDCS_HISTORY)
            g.kcount++;
        for (uint8_t i = (uint8_t)(g.kcount - 1u); i > 0u; i--)
            g.krec[i] = g.krec[i - 1u];
        g.krec[0].k    = *k;
        g.krec[0].sec  = g.sec;
        g.krec[0].rssi = (int16_t)(BK4819_GetRSSI_dBm() + dBmCorrTable[gRxVfo->Band]);
        if (hist_owns_window(1u)) {
            g.cur  = 0u;
            g.page = 0u;
        }
    }

    g.dirty = true;
    alert(gEeprom.KLW_ALERT);

    if (!g.dismissed) {
#ifdef ENABLE_FEAT_F4HWN_LBJ
        if (LBJ_PopupActive())
            return;
#endif
        if (!hist_owns_window(1u))
            return;
        if (!g.popup)
            g.pinned = false;
        g.kind  = 1u;
        g.popup = true;
    }
    g.popSec = g.sec;
    BACKLIGHT_TurnOn();
}
#endif

/* ---- sampler start/stop ------------------------------------------------ */
/* A 790-bit burst can leave the last BCH codeword one bit short: the DPLL
 * phase wrap that would emit it falls just past the last sample.  The missing
 * bit is the last parity bit, so feeding a zero completes the codeword and the
 * BCH decoder corrects the parity; the CRC is still the final check. */
static void tdcs_flush(void)
{
    for (uint8_t i = 0; i < TDCS_SLICERS; i++) {
        if (g.fr[i].state) {
            tdcs_framer_bit(&g.fr[i], 0u);
            tdcs_framer_bit(&g.fr[i], 0u);
        }
    }
}

static void tdcs_start(void)
{
    memset(g.fr, 0, sizeof g.fr);
    memset(&g.dem, 0, sizeof g.dem);
    memset(g.sl, 0, sizeof g.sl);
    g.dem.dc = 2048 << 4;
    g.dem.pm = g.dem.ps = TDCS_PK_MIN;
    g.sl[0].wa = 2; g.sl[0].wb = 3;   /* favours space */
    g.sl[1].wa = 1; g.sl[1].wb = 1;
    g.sl[2].wa = 3; g.sl[2].wb = 2;   /* favours mark  */
    /* Timing diversity: the three slicers sample at different points in the
     * bit, so a codeword one of them mis-slices can still be clean on another.
     * The DPLL then tracks the transmitter's clock. */
    g.sl[0].phase = 0;
    g.sl[1].phase = 65536 / 3;
    g.sl[2].phase = (2 * 65536) / 3;
    for (uint8_t i = 0; i < TDCS_SLICERS; i++) {
        g.qh[i] = g.qt[i] = 0u;
    }

#ifdef ENABLE_TCC_DEBUG_RAW
    /* A new burst starts a new diagnostic run. */
    g.tccSync = g.tccFrames = g.tccCrc = 0;
    g.tccCwValid = false;
    g.tccRawLen = 0;
#endif

    if (PA4_StartEx(tdcs_sample, 9600u, false)) {
        g.ticks = 0u;
        g.lostTicks = 0u;
        g.on = true;
    }
}

void TDCS_StopSampler(void)
{
    if (g.on) {
        g.on = false;
        PA4_Stop();
    }
}

bool TDCS_Active(void)
{
    return g.on;
}

bool TDCS_RxVfoIsTdcs(void)
{
    return gRxVfo && (gRxVfo->Modulation == MODULATION_TDCS
#ifdef ENABLE_FEAT_F4HWN_KLW
                      || gRxVfo->Modulation == MODULATION_KLW
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
                      || gRxVfo->Modulation == MODULATION_TCC
#endif
                     );
}

#ifdef ENABLE_FEAT_F4HWN_APRS
/* APRS is decoded on every plain FM channel, by default and without a
 * setting.  The broadcast FM receiver is a different chip (BK1080) and does
 * not feed the BK4829 discriminator, so it is excluded. */
static bool aprs_rx_vfo(void)
{
    if (!gRxVfo || gRxVfo->Modulation != MODULATION_FM)
        return false;
#ifdef ENABLE_FMRADIO
    if (gFmRadioMode)
        return false;
#endif
    return true;
}
#endif

/* Either VFO is TDCS/KLW/TCC: dual watch switching the RX VFO must not close
 * the window the operator is reading. */
static bool tdcs_any_vfo(void)
{
    return gEeprom.VfoInfo[0].Modulation == MODULATION_TDCS ||
           gEeprom.VfoInfo[1].Modulation == MODULATION_TDCS
#ifdef ENABLE_FEAT_F4HWN_KLW
           || gEeprom.VfoInfo[0].Modulation == MODULATION_KLW ||
           gEeprom.VfoInfo[1].Modulation == MODULATION_KLW
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
           || gEeprom.VfoInfo[0].Modulation == MODULATION_TCC ||
           gEeprom.VfoInfo[1].Modulation == MODULATION_TCC
#endif
           ;
}

#ifdef ENABLE_FEAT_F4HWN_KLW
/* True when the receiver is on an end-of-train channel rather than a TDCS one. */
static bool rx_is_klw(void)
{
    return gRxVfo && gRxVfo->Modulation == MODULATION_KLW;
}
#endif

#ifdef ENABLE_FEAT_F4HWN_TCC
/* True when the receiver is on a dispatch-command channel. */
static bool rx_is_tcc(void)
{
    return gRxVfo && gRxVfo->Modulation == MODULATION_TCC;
}
#endif

/* ---- decode window ----------------------------------------------------- */
bool TDCS_PopupActive(void)
{
    return g.popup;
}

#ifdef ENABLE_FEAT_F4HWN_APRS
/* The shared window is showing the APRS frame (kind 4). */
bool APRS_PopupActive(void)
{
    return g.popup && g.kind == 4u;
}
#endif

/* The map QR page of the receipt window is up.  It is drawn over the status
 * line as well (its top four rows are the symbol's quiet zone), so the status
 * bar must not repaint over it. */
bool TDCS_QrActive(void)
{
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    if (g.ackQr)
        return true;
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
    if (g.tccQr)
        return true;
#endif
    return false;
}

void TDCS_ClosePopup(void)
{
    if (g.popup) {
        g.popup = false;
        g.dismissed = true;
#ifdef ENABLE_FEAT_F4HWN_TCC
        g.tccQr = false;
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
        g.ackQr = false;
#endif
        /* The window owns the whole screen: repaint the frame and the status
         * line together, or the battery/time row keeps whatever the window
         * left there until the next 2 s status tick. */
        gUpdateDisplay = true;
        gUpdateStatus  = true;
    }
}

/* Manually open the decode window (the TDCMSG menu item and the side key / M
 * Long action the operator can point at it): shows the newest report and stays
 * up until EXIT or PTT - TDCPOP does not apply to it (see g.pinned).  With
 * nothing decoded yet there is no window to show, so the open is refused and
 * the caller double beeps.  FM mode is refused for the same reason as LBJ: the
 * window is drawn over the main screen, so it could swallow the keypad without
 * ever being visible. */
static bool open_at_kind(uint8_t kind);

bool TDCS_OpenPopup(void)
{
    return open_at_kind(0u);
}

#ifdef ENABLE_FEAT_F4HWN_APRS
/* The newest APRS frame in the same shared window, opened by MSGBOX. */
bool APRS_OpenPopup(void)
{
    return open_at_kind(4u);
}
#endif

#ifdef ENABLE_FEAT_F4HWN_KLW
/* The end-of-train window: the same shared window, positioned on the newest
 * KLW report. Refused when there is none, so the caller can double beep. */
bool KLW_OpenPopup(void)
{
    return open_at_kind(1u);
}
#endif

#ifdef ENABLE_FEAT_F4HWN_TCC
/* The dispatch-command window: the same shared window, positioned on the
 * newest command. Refused when there is none. */
bool TCC_OpenPopup(void)
{
    return open_at_kind(2u);
}
#endif

#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
/* The confirmation/sign-off window: the same shared window, positioned on the
 * newest table 7 report. Refused when there is none. */
bool ACK_OpenPopup(void)
{
    return open_at_kind(2u);
}
#endif

/* Which protocol the open window is showing: 0 TDCS, 1 KLW, 2 ACK, 3 TCC,
 * 4 APRS. */
uint8_t TDCS_PopupKind(void)
{
    return hist_kind();
}

static bool open_at_kind(uint8_t kind)
{
#ifdef ENABLE_FMRADIO
    if (gFmRadioMode)
        return false;
#endif

#ifdef ENABLE_FEAT_F4HWN_APRS
    if (kind == 4u) {
        if (!g.aprsRec.valid)
            return false;
        g.kind      = 4u;
        g.cur       = 0u;
        g.page      = 0u;
        g.popup     = true;
        g.pinned    = true;   /* opened by hand: it never times out */
        g.dismissed = false;
        g.dirty     = true;
        return true;
    }
#endif

    /* The merged list is newest first, so the newest entry is position 0. */
#ifdef ENABLE_FEAT_F4HWN_TCC
    if (kind == 2u) {
        if (!g.tccValid)
            return false;
    } else
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    if (kind == 2u) {
        if (!g.acount)
            return false;
    } else
#endif
#ifdef ENABLE_FEAT_F4HWN_KLW
    if (kind == 1u) {
        if (!g.kcount)
            return false;
    } else
#endif
    if (!g.mcount)
        return false;

    g.kind      = (kind == 1u) ? 1u : 0u;   /* 0 = the merged TDCS/ACK list */
    g.cur       = 0u;
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    /* ACKMSG opens on the newest receipt, wherever it sits in the list. */
    if (kind == 2u)
        while (g.cur + 1u < g.mcount && M_KIND(g.mlist[g.cur]) != 2u)
            g.cur++;
#endif
    g.page      = 0u;
    g.popup     = true;
    g.pinned    = true;       /* opened by hand: it never times out */
    g.dismissed = false;      /* an explicit open overrides an earlier EXIT */
#ifdef ENABLE_FEAT_F4HWN_TCC
    g.tccQr     = false;
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    g.ackQr     = false;
#endif
    g.dirty     = true;
    return true;
}

/* The decode window: three pages of six fields, the labels in the same 8x8
 * device font the menus use and the values in the 6 px ASCII font.  Values are
 * formatted by hand - the firmware printf has no long-integer support, and a
 * %lu in this page was the first suspect when the full window crashed. */
static const char *sig_name(uint8_t v)
{
    switch (v) {
        case 0: return "始发车";
        case 1: return "编组站";
        case 2: return "出站";
        case 3: return "进站";
        case 4: return "通过";
        case 5: return "预告";
        case 6: return "容许";
        default: return NULL;
    }
}

static const char *sig_type_name(uint8_t v)
{
    switch (v) {
        case 2: return "出站";
        case 3: return "进站";
        case 4: return "通过";
        case 5: return "预告";
        case 6: return "容许";
        default: return NULL;
    }
}

/* Short labels: an 8x8 glyph takes 9 px, so five characters plus ": " still
 * leave more than half of the 128 px row for the value. */
static const char *const TDCS_LABEL[TDCS_FIELDS] = {
    "信号机", "信号种类", "本补客货", "车次种类", "车次",
    "机车类型", "类型扩充", "机车号", "公里标", "速度",
    "总重", "计长", "辆数", "车站号",
    "区段号", "实际交路", "司机号", "状态"
#ifdef ENABLE_LBJ_EXT_TABLES
    , "车次类型", ""
#endif
};

/* Display order: the field index shown in each row of each page.  The order in
 * the frame is not the order an operator reads: train and locomotive first,
 * then the consist, then the crew and the signal.  0xFF leaves the row blank. */
static const uint8_t TDCS_PAGE_MAP[TDCS_PAGES][TDCS_ROWS] = {
#ifdef ENABLE_LBJ_EXT_TABLES
    {  3,  4, 18,  5,  6,  7 },   /* 车次种类 车次 车次类型 机车类型 类型扩充 机车号 */
    {  9, 10, 11, 12, 13, 14 },   /* 速度 总重 计长 辆数 车站号 区段号 */
    { 15, 16, 17,  8, 19,  2 }    /* 实际交路 司机号 状态 公里标 信号机种类 本补客货 */
#else
    {  3,  4,  5,  6,  7,  8 },   /* 车次种类 车次 机车类型 类型扩充 机车号 公里标 */
    {  9, 10, 11, 12, 13, 14 },   /* 速度 总重 计长 辆数 车站号 区段号 */
    { 15, 16, 17,  0,  1,  2 }    /* 实际交路 司机号 状态 信号机 信号种类 本补客货 */
#endif
};

static void field_row(uint8_t row, const char *label, const char *value)
{
    char s[48];
    char *o = s;
    while (*label)
        *o++ = *label++;
    *o++ = ':';
    *o++ = ' ';
    while (*value)
        *o++ = *value++;
    *o = '\0';
    UI_PrintStringSmallCN(s, 0, row);
}

static void draw_field(uint8_t row, const tdcs_rec_t *r, uint8_t idx)
{
    const tdcs_msg_t *m = &r->m;
    char v[24];
    char *o;

    switch (idx) {
        case 0: {
            const char *n = sig_name(m->sig);
            if (!n) {
                o = put(v, "未知 ");
                o = putu(o, m->sig);
                *o = '\0';
                n = v;
            }
            field_row(row, TDCS_LABEL[idx], n);
            break;
        }
        case 1: {
            const char *n = sig_type_name(m->sig_type);
            if (!n) {
                o = put(v, "未知 ");
                o = putu(o, m->sig_type);
                *o = '\0';
                n = v;
            }
            field_row(row, TDCS_LABEL[idx], n);
            break;
        }
        case 2:
            o = put(v, (m->crew & 2u) ? "补机 " : "本务 ");
            o = put(o, (m->crew & 1u) ? "客车" : "货车");
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 3: {
            bool any = false;
            o = v;
            for (uint8_t i = 0; i < 4u; i++) {
                const uint8_t c = (uint8_t)m->cls[i];
                if (c == ' ')
                    continue;
                *o++ = (c >= 0x20u && c < 0x7Fu) ? (char)c : '.';
                any = true;
            }
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], any ? v : "--");
            break;
        }
        case 4:
            if (m->train_no > 9999999u) {
                field_row(row, TDCS_LABEL[idx], "-------");
            } else {
                o = putpad(v, m->train_no, 7u);
                *o = '\0';
                field_row(row, TDCS_LABEL[idx], v);
            }
            break;
        case 5: {
            /* The type byte uses the LBJ model code space: 240 is HXD1D.  Show
             * the name with the raw code in hex, and keep the old "240 (F0)"
             * for a code the table does not know.  A seven-character name drops
             * the hex - "HXD1D-J(F0)" would not fit the 128 px row. */
            const char *n = NULL;
#ifdef ENABLE_LBJ_EXT_TABLES
            char nmbuf[16];
            if (LBJ_TypeNameRead(m->loco_type, nmbuf, (uint8_t)sizeof nmbuf))
                n = nmbuf;
#elif defined(ENABLE_FEAT_F4HWN_LBJ)
            n = LBJ_TypeName(m->loco_type);
#endif
            o = v;
            if (n) {
                o = put(o, n);
                if (o - v <= 6) {
                    *o++ = '(';
                    o = puthex2(o, (uint8_t)m->loco_type);
                    *o++ = ')';
                }
            } else {
                o = putu(o, m->loco_type);
                o = put(o, " (");
                o = puthex2(o, (uint8_t)m->loco_type);
                *o++ = ')';
            }
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        }
        case 6:
            o = putu(v, m->loco_ext);
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 7:
            o = putu(v, m->loco_no);
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 8:
            if (!m->km_valid) {
                field_row(row, TDCS_LABEL[idx], "----");
            } else {
                o = v;
                if (m->km_neg)
                    *o++ = '-';
                *o++ = 'K';
                o = putu(o, m->km_abs / 1000u);
                *o++ = '+';
                o = putpad(o, m->km_abs % 1000u, 3u);
                *o++ = m->km_inc ? '^' : 'v';
                *o = '\0';
                field_row(row, TDCS_LABEL[idx], v);
            }
            break;
        case 9:
            o = putu(v, m->speed);
            o = put(o, "km/h");
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 10:
            o = putu(v, m->weight);
            *o++ = 't';
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 11: {
            /* The length field is in 11 m units, so the real length is 11x
             * the field. Show both: "9.6(105.6m)". */
            const uint32_t a = (uint32_t)m->length10 * 11u;   /* 0.1 m units */
            o = putu(v, m->length10 / 10u);
            *o++ = '.';
            o = putu(o, m->length10 % 10u);
            *o++ = '(';
            o = putu(o, a / 10u);
            *o++ = '.';
            o = putu(o, a % 10u);
            o = put(o, "m)");
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        }
        case 12:
            o = putu(v, m->cars);
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 13:
            o = putu(v, m->station);
            o = put(o, " 扩充 ");
            o = putu(o, m->station_ext);
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 14:
            o = putu(v, m->section);
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 15:
            o = putu(v, m->route);
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 16:
            o = putu(v, m->driver);
            o = put(o, " 扩充 ");
            o = putu(o, m->driver_ext);
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
        case 17:
            o = put(v, m->crc_ok ? "OK " : "ERR ");
            if (m->test)
                o = put(o, "测试 ");
            if (r->rssi < 0) {
                *o++ = '-';
                o = putu(o, (uint32_t)(-(int32_t)r->rssi));
            } else {
                o = putu(o, (uint32_t)r->rssi);
            }
            o = put(o, "dB");
            *o = '\0';
            field_row(row, TDCS_LABEL[idx], v);
            break;
#ifdef ENABLE_LBJ_EXT_TABLES
        case 18: {
            char nm[32];
            const char *n = LBJ_TrainTypeRead(m->cls, m->train_no, nm,
                                              (uint8_t)sizeof nm) ? nm : NULL;
            field_row(row, TDCS_LABEL[idx], n ? n : "N/A");
            break;
        }
        case 19: {
            const char *sn = sig_name(m->sig);
            const char *st = sig_type_name(m->sig_type);
            o = v;
            if (sn) {
                o = put(o, sn);
            } else {
                o = put(o, "未知 ");
                o = putu(o, m->sig);
            }
            *o++ = ' ';
            if (st) {
                o = put(o, st);
            } else {
                o = put(o, "未知 ");
                o = putu(o, m->sig_type);
            }
            *o = '\0';
            field_row(row, "信号机 种类", v);
            break;
        }
#endif
        default:
            break;
    }
}

#ifdef ENABLE_FEAT_F4HWN_KLW
/* TB/T 2973 table 13. */
static const char *klw_cmd_name(uint8_t c)
{
    switch (c) {
        case 0x24: return "排风";
        case 0x25: return "排风应答";
        case 0x91: return "查询风压";
        case 0x92: return "风压应答";
        case 0x83: return "消号";
        case 0x84: return "消号应答";
        case 0xB5: return "输入";
        case 0xB6: return "输入应答";
        case 0x30: return "风压报警";
        case 0x31: return "风压报警应答";
        case 0xB0: return "欠压报警";
        case 0xB1: return "欠压报警应答";
        case 0x5B: return "输号请求";
        default:   return NULL;
    }
}

static char *putbcd4(char *o, uint16_t v, uint8_t width)
{
    if (v == 0xFFFFu) {
        *o++ = '-'; *o++ = '-'; *o++ = '-'; *o++ = '-';
        return o;
    }
    if (width)
        return putpad(o, v, width);
    return putu(o, v);
}

static void draw_klw(const klw_rec_t *r)
{
    const klw_msg_t *k = &r->k;
    static const char HEX[] = "0123456789ABCDEF";
    char v[24];
    char *o;

    o = putbcd4(v, k->loco, 4u);
    *o = '\0';
    field_row(0, "机车号", v);

    o = put(v, "0x");
    *o++ = HEX[(k->cmd >> 4) & 0x0Fu];
    *o++ = HEX[k->cmd & 0x0Fu];
    const char *n = klw_cmd_name(k->cmd);
    *o++ = ' ';
    if (n)
        o = put(o, n);
    else
        *o++ = '?';            /* not in table 13: the code is all we know */
    *o = '\0';
    field_row(1, "命令", v);

    o = putbcd4(v, k->param, 0u);
    if (k->param != 0xFFFFu)
        o = put(o, "kPa");
    *o = '\0';
    field_row(2, "风压", v);

    int16_t db = r->rssi;
    o = v;
    if (db < 0) {
        *o++ = '-';
        db = (int16_t)-db;
    }
    o = putu(o, (uint32_t)db);
    o = put(o, "dBm");
    *o = '\0';
    field_row(3, "信号", v);

    o = putu(v, k->len);
    o = put(o, "B");
    *o = '\0';
    field_row(4, "信息长", v);
}

/* Page two of a KLW report: the information field exactly as received, six
 * bytes a line with the offset in front. It is what the decoder actually had
 * to work with, so a frame whose layout is not the six-byte one can be read
 * out without guessing. */
static void draw_klw_raw(const klw_rec_t *r)
{
    const klw_msg_t *k = &r->k;
    static const char HEX[] = "0123456789ABCDEF";
    char v[24];

    for (uint8_t row = 0; row < TDCS_ROWS; row++) {
        const uint8_t base = (uint8_t)(row * 6u);
        if (base >= k->len)
            break;

        char *o = v;
        *o++ = HEX[(base >> 4) & 0x0Fu];
        *o++ = HEX[base & 0x0Fu];
        *o++ = ':';
        for (uint8_t i = 0; i < 6u && (uint8_t)(base + i) < k->len; i++) {
            const uint8_t b = k->raw[base + i];
            *o++ = ' ';
            *o++ = HEX[(b >> 4) & 0x0Fu];
            *o++ = HEX[b & 0x0Fu];
        }
        *o = '\0';
        UI_PrintStringSmallNormal(v, 0, 0, row);
    }
}
#endif

#ifdef ENABLE_FEAT_F4HWN_TCC
/* ---- TCC window -------------------------------------------------------- */
/* The dispatch-command window: the train number and the distance to its last
 * signing position on the top row (the LBJ arrangement), two field pages, then
 * the body. The distance is the table 7 reply's 签收地点 measured from the
 * receiver position slot; a command without a reply shows "--km". The map QR
 * on * uses the same position. */

static char tcc_dig(uint8_t v)
{
    v &= 0x0Fu;
    return v > 9u ? '?' : (char)('0' + v);
}

static char *tcc_date(char *o, const uint8_t *d)
{
    *o++ = tcc_dig((uint8_t)(d[1] >> 4));
    *o++ = tcc_dig(d[1]);
    *o++ = '-';
    *o++ = tcc_dig((uint8_t)(d[2] >> 4));
    *o++ = tcc_dig(d[2]);
    return o;
}

static char *tcc_hm(char *o, const uint8_t *t)
{
    *o++ = tcc_dig((uint8_t)(t[0] >> 4));
    *o++ = tcc_dig(t[0]);
    *o++ = ':';
    *o++ = tcc_dig((uint8_t)(t[1] >> 4));
    *o++ = tcc_dig(t[1]);
    return o;
}

static char *tcc_hms(char *o, const uint8_t *t)
{
    o = tcc_hm(o, t);
    *o++ = ':';
    *o++ = tcc_dig((uint8_t)(t[2] >> 4));
    *o++ = tcc_dig(t[2]);
    return o;
}

static const char *tcc_func_name(uint8_t v)
{
    switch (v) {
        case 0x01: return "调度命令";
        case 0x02: return "路票";
        case 0x03: return "绿色许可证";
        case 0x04: return "红色许可证";
        case 0x05: return "出站跟踪调车通知书";
        case 0x07: return "列车进路预告";
        case 0x11: return "调车作业通知单";
        case 0x12: return "调车请求确认";
        case 0x20: return "出入库检测";
        default:   return NULL;
    }
}

static const char *tcc_ack_name(uint8_t t)
{
    switch (t) {
        case 0x81: return "自动确认";
        case 0x82: return "手动签收";
        case 0x91: return "调车请求";
        default:   return NULL;
    }
}

static void tcc_status(char *o, uint8_t st)
{
    bool any = false;

    if (st & 0x80u) { o = put(o, "签收 "); any = true; }
    if (st & 0x20u) { o = put(o, "打印 "); any = true; }
    if (st & 0x02u) { o = put(o, "非新 "); any = true; }
    if (st & 0x01u) { o = put(o, "补机 "); any = true; }
    if (!any) o = put(o, "新命令");
    *o = '\0';
}

/* One wrapped line of the body. GB2312 pairs advance 9 px, ASCII and spaces
 * 7 px, the same pitch UI_PrintStringSmallCN() draws at. 0D/0A break the line;
 * returns the offset just past what was taken. */
static uint16_t tcc_line(const char *t, uint16_t len, uint16_t ofs,
                         char *out, uint8_t cap)
{
    uint8_t x = 0u, n = 0u;

    while (ofs < len && (uint8_t)(n + 2u) < cap) {
        const uint8_t c = (uint8_t)t[ofs];
        if (c == 0x0Du || c == 0x0Au) {
            ofs++;
            if (c == 0x0Du && ofs < len && t[ofs] == 0x0A)
                ofs++;
            break;
        }

        uint8_t w, bytes;
        if (c >= 0xA1u && c <= 0xF7u && (uint16_t)(ofs + 1u) < len &&
            (uint8_t)t[ofs + 1u] >= 0xA1u && (uint8_t)t[ofs + 1u] <= 0xFEu) {
            w = 9u; bytes = 2u;
        } else if (c == ' ' || (c > ' ' && c < 127u)) {
            w = 7u; bytes = 1u;
        } else {
            ofs++;
            continue;
        }

        if ((unsigned)x + w > 128u)
            break;
        out[n++] = t[ofs++];
        if (bytes == 2u)
            out[n++] = t[ofs++];
        x = (uint8_t)(x + w);
    }
    out[n] = '\0';
    return ofs;
}

static uint8_t tcc_text_lines(void)
{
    uint16_t ofs = 0u;
    uint8_t lines = 0u;
    char line[48];

    while (ofs < g.tcc.textLen && lines < 250u) {
        const uint16_t next = tcc_line(g.tcc.text, g.tcc.textLen, ofs,
                                       line, (uint8_t)sizeof line);
        if (next == ofs)
            break;
        ofs = next;
        lines++;
    }
    return lines ? lines : 1u;
}

/* Two field pages, then five body rows per page. The debug build inserts a
 * RAW page between them and the body. */
static uint8_t tcc_pages(void)
{
#ifdef ENABLE_TCC_DEBUG_RAW
    const uint8_t base = 3u;
#else
    const uint8_t base = 2u;
#endif

    if (g.tcc.textLen == 0u)
        return base;
    return (uint8_t)(base + (uint8_t)((tcc_text_lines() + 4u) / 5u));
}

static void draw_tcc(void)
{
    if (g.tccQr) {
        LBJ_QR_Draw();
        return;
    }

    const tcc_rec_t *r = &g.tcc;
    char s[48], v[48];
    char *o;

    const uint8_t pages = tcc_pages();
    if (g.page >= pages)
        g.page = (uint8_t)(pages - 1u);

    UI_DisplayClear();

    /* row 0: the train number on the left, the distance on the right */
#ifdef ENABLE_TCC_DEBUG_RAW
    if (g.page == 2u) {
        o = s;
        o = put(o, "SYNC ");
        o = putu(o, g.tccSync);
        *o = '\0';
    } else
#endif
    {
        o = s;
        o = put(o, r->train[0] ? r->train : "----");
        *o = '\0';
    }
    UI_PrintStringSmallBold(s, 0, 0, 0);

    o = s;
    if (r->fix) {
        const int16_t d = LBJ_DistanceTenths(r->lat6, r->lon6);
        if (d < 0) {
            o = put(o, "--km");
        } else if (d > 9999) {
            o = put(o, ">999km");
        } else {
            o = putu(o, (uint32_t)d / 10u);
            *o++ = '.';
            *o++ = (char)('0' + (uint32_t)d % 10u);
            o = put(o, "km");
        }
        *o++ = '*';
    } else {
        o = put(o, "--km");
    }
    *o = '\0';
    UI_PrintStringSmallBold(s, (uint8_t)(128u - (uint8_t)(o - s) * 7u), 0, 0);

    if (g.page == 0u) {
        const char *fn = tcc_func_name(r->func);
        if (!fn) {
            o = v;
            o = put(o, "其他 ");
            o = puthex2(o, r->func);
            *o = '\0';
            fn = v;
        }
        field_row(1, "功能", fn);
        field_row(2, "机车", r->loco[0] ? r->loco : "--");

        o = v;
        o = tcc_date(o, r->date);
        *o++ = ' ';
        o = tcc_hm(o, r->time);
        *o = '\0';
        field_row(3, "发布", v);

        field_row(4, "编号", r->num[0] ? r->num : "--");

        o = v;
        o = putu(o, (uint32_t)(((uint16_t)r->placeHi << 8) | r->placeLo));
        *o = '\0';
        field_row(5, "处所", v);
    } else if (g.page == 1u) {
        field_row(1, "发令人", r->sender[0] ? r->sender : "--");

        o = v;
        tcc_status(o, r->status);
        field_row(2, "状态", v);

        o = v;
        o = putu(o, r->pkt);
        *o++ = '/';
        o = putu(o, r->total);
        *o = '\0';
        field_row(3, "包", v);

        if (r->haveAck) {
            const char *an = tcc_ack_name(r->ackType);
            o = v;
            o = put(o, an ? an : "回执");
            *o++ = ' ';
            o = tcc_hms(o, r->ackTime);
            *o = '\0';
        } else {
            o = put(v, "无");
            *o = '\0';
        }
        field_row(4, "回执", v);

        if (r->kmValid) {
            o = v;
            if (r->kmNeg) *o++ = '-';
            *o++ = 'K';
            o = putu(o, r->kmAbs / 1000u);
            *o++ = '+';
            o = putpad(o, r->kmAbs % 1000u, 3u);
            *o++ = r->kmInc ? '^' : 'v';
            *o = '\0';
        } else {
            o = put(v, "--");
            *o = '\0';
        }
        field_row(5, "公里", v);
    }
#ifdef ENABLE_TCC_DEBUG_RAW
    else if (g.page == 2u) {
        /* RAW page: counters, first codeword, decoded f[0]/f[1]/m, raw bytes. */
        o = v;
        o = put(o, "FRM ");
        o = putu(o, g.tccFrames);
        o = put(o, " CRC ");
        o = putu(o, g.tccCrc);
        o = put(o, g.tccCrcOk ? " OK" : " ERR");
        *o = '\0';
        UI_PrintStringSmallNormal(v, 0, 0, 1);

        o = v;
        o = put(o, "CW ");
        if (g.tccCwValid)
            o = puthex26(o, g.tccCw);
        else
            o = put(o, "-------");
        *o = '\0';
        UI_PrintStringSmallNormal(v, 0, 0, 2);

        o = v;
        if (g.tccRawLen >= 2u) {
            o = put(o, "F0 ");
            o = puthex2(o, g.tccRaw[0]);
            o = put(o, " F1 ");
            o = puthex2(o, g.tccRaw[1]);
        } else {
            o = put(o, "F0 -- F1 --");
        }
        o = put(o, " M ");
        if (g.tccRawLen > 10u)
            o = puthex2(o, g.tccRaw[10]);
        else
            o = put(o, "--");
        *o = '\0';
        UI_PrintStringSmallNormal(v, 0, 0, 3);

        for (uint8_t row = 0u; row < 2u; row++) {
            const uint8_t base = (uint8_t)(row * 5u);
            o = v;
            o = puthex2(o, base);
            *o++ = ':';
            for (uint8_t i = 0u; i < 5u; i++) {
                const uint8_t idx = (uint8_t)(base + i);
                *o++ = ' ';
                if (idx < g.tccRawLen)
                    o = puthex2(o, g.tccRaw[idx]);
                else {
                    *o++ = '-';
                    *o++ = '-';
                }
            }
            *o = '\0';
            UI_PrintStringSmallNormal(v, 0, 0, (uint8_t)(row + 4u));
        }
    }
#endif
    else {
        const uint8_t textBase =
#ifdef ENABLE_TCC_DEBUG_RAW
            3u;
#else
            2u;
#endif
        uint16_t ofs = 0u;
        uint8_t skip = (uint8_t)((g.page - textBase) * 5u);
        char line[48];

        while (skip--)
            ofs = tcc_line(r->text, r->textLen, ofs, line, (uint8_t)sizeof line);

        for (uint8_t row = 1u; row <= 5u && ofs < r->textLen; row++) {
            ofs = tcc_line(r->text, r->textLen, ofs, line, (uint8_t)sizeof line);
            if (line[0])
                UI_PrintStringSmallCN(line, 0, row);
        }
    }

    /* footer: position slot and page number on the left, age middle, EXIT right */
    o = s;
    const char a = LBJ_PosPrimaryLetter();
    if (a) {
        *o++ = a;
        *o++ = ' ';
    }
    *o++ = 'P';
    o = putu(o, (uint32_t)g.page + 1u);
    *o++ = '/';
    o = putu(o, tcc_pages());
    *o = '\0';
    UI_PrintStringSmallNormal(s, 0, 0, TDCS_FOOTER);

    o = putage(s, (uint16_t)(g.sec - r->sec));
    *o = '\0';
    UI_PrintStringSmallNormal(s, TDCS_AGE_X, 0, TDCS_FOOTER);

    UI_PrintStringSmallBold("EXIT", TDCS_EXIT_X, 0, TDCS_FOOTER);

    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}
#endif /* ENABLE_FEAT_F4HWN_TCC */

#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
static char ack_dig(uint8_t v)
{
    v &= 0x0Fu;
    return v > 9u ? '?' : (char)('0' + v);
}

static char *ack_hms(char *o, const uint8_t *t)
{
    *o++ = ack_dig((uint8_t)(t[0] >> 4));
    *o++ = ack_dig(t[0]);
    *o++ = ':';
    *o++ = ack_dig((uint8_t)(t[1] >> 4));
    *o++ = ack_dig(t[1]);
    *o++ = ':';
    *o++ = ack_dig((uint8_t)(t[2] >> 4));
    *o++ = ack_dig(t[2]);
    return o;
}

static const char *ack_name(uint8_t t)
{
    switch (t) {
        case 0x81: return "自动确认";
        case 0x82: return "手动签收";
        case 0x91: return "调车请求";
        default:   return NULL;
    }
}

/* The confirmation/sign-off window: the train and the distance to its signing
 * position on the top row, the fields below. Key 3 switches the receiver
 * position slot, * shows the map QR. */
static void draw_ack(void)
{
    if (g.ackQr) {
        LBJ_QR_Draw();
        return;
    }

    const ack_rec_t *r = &g.arec[M_IDX(g.mlist[g.cur])];
    char s[48], v[48];
    char *o;

    UI_DisplayClear();

    /* row 0: train number, distance to the signing position */
    o = s;
    o = put(o, r->train[0] ? r->train : "----");
    *o = '\0';
    UI_PrintStringSmallBold(s, 0, 0, 0);

    o = s;
    if (r->fix) {
        const int16_t d = LBJ_DistanceTenths(r->lat6, r->lon6);
        if (d < 0) {
            o = put(o, "--km");
        } else if (d > 9999) {
            o = put(o, ">999km");
        } else {
            o = putu(o, (uint32_t)d / 10u);
            *o++ = '.';
            *o++ = (char)('0' + (uint32_t)d % 10u);
            o = put(o, "km");
        }
        *o++ = '*';
    } else {
        o = put(o, "--km");
    }
    *o = '\0';
    UI_PrintStringSmallBold(s, (uint8_t)(128u - (uint8_t)(o - s) * 7u), 0, 0);

    /* row 1: what the reply is, and when it was signed.  "自动确认 12:34:56"
     * is 131 px with the label in front, three past the 128 px row, so the
     * name and the time sit next to each other: 124 px. */
    {
        const char *n = ack_name(r->type);
        o = v;
        o = put(o, n ? n : "回执");
        o = ack_hms(o, r->time);
        *o = '\0';
        field_row(1, "回执", v);
    }

    field_row(2, "机车", r->loco[0] ? r->loco : "--");
    field_row(3, "编号", r->num[0] ? r->num : "--");

    if (r->kmValid) {
        o = v;
        if (r->kmNeg) *o++ = '-';
        *o++ = 'K';
        o = putu(o, r->kmAbs / 1000u);
        *o++ = '+';
        o = putpad(o, r->kmAbs % 1000u, 3u);
        *o++ = r->kmInc ? '^' : 'v';
        *o = '\0';
    } else {
        o = put(v, "--");
        *o = '\0';
    }
    field_row(4, "公里", v);

    o = v;
    o = putu(o, (uint32_t)(((uint16_t)r->placeHi << 8) | r->placeLo));
    o = put(o, " 包 ");
    o = putu(o, r->pkt);
    *o = '\0';
    field_row(5, "处所", v);

    /* footer: history index + position slot, age, EXIT */
    o = s;
    o = putu(o, (uint32_t)g.cur + 1u);
    *o++ = '/';
    o = putu(o, hist_count());
    {
        const char a = LBJ_PosPrimaryLetter();
        if (a) {
            *o++ = ' ';
            *o++ = a;
        }
    }
    *o = '\0';
    UI_PrintStringSmallNormal(s, 0, 0, TDCS_FOOTER);

    o = putage(s, (uint16_t)(g.sec - r->sec));
    *o = '\0';
    UI_PrintStringSmallNormal(s, TDCS_AGE_X, 0, TDCS_FOOTER);

    UI_PrintStringSmallBold("EXIT", TDCS_EXIT_X, 0, TDCS_FOOTER);

    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}
#endif /* ENABLE_FEAT_F4HWN_TDCS_ACK */

#ifdef ENABLE_FEAT_F4HWN_APRS
/* The APRS page: the two calls, the data type and the raw information field.
 * No Mic-E or position decoding, no pages, no history. */
static void draw_aprs(void)
{
    const aprs_rec_t *r = &g.aprsRec;
    char s[24];
    char *o;

    UI_DisplayClear();

    /* Row 0: SRC>DST, clipped to 21 characters. */
    o = s;
    for (const char *p = r->src; *p && o < s + 9; p++)
        *o++ = *p;
    *o++ = '>';
    for (const char *p = r->dst; *p && o < s + 21; p++)
        *o++ = *p;
    *o = '\0';
    UI_PrintStringSmallNormal(s, 0, LCD_WIDTH - 1u, 0);

    /* Row 1: the APRS data-type byte and the age. */
    o = s;
    *o++ = (r->type >= 0x20u && r->type <= 0x7Eu) ? (char)r->type : '?';
    *o++ = ' ';
    o = putage(o, (uint16_t)(g.sec - r->sec));
    *o = '\0';
    UI_PrintStringSmallNormal(s, 0, LCD_WIDTH - 1u, 1);

    /* Rows 2..5: the information field, 18 characters per row, 6/9 pages. */
    const char *p = r->info;
    for (uint16_t skip = (uint16_t)g.page * 72u; skip && *p; skip--)
        p++;
    for (uint8_t row = 2u; row < 6u && *p; row++) {
        char line[19];
        uint8_t n = 0u;
        while (n < 18u && *p)
            line[n++] = *p++;
        line[n] = '\0';
        UI_PrintStringSmallNormal(line, 0, LCD_WIDTH - 1u, row);
    }

    if (hist_pages() > 1u) {
        sprintf(s, "%u/%u", (unsigned)(g.page + 1u), (unsigned)hist_pages());
        UI_PrintStringSmallNormal(s, 52, 80, 6);
    }
    UI_PrintStringSmallNormal("EXIT", 100, LCD_WIDTH - 1u, 6);
}
#endif

void TDCS_DrawPopup(void)
{
    const uint8_t n = hist_count();
    if (!n)
        return;

#ifdef ENABLE_FEAT_F4HWN_APRS
    if (g.kind == 4u) {
        if (g.page >= hist_pages())
            g.page = (uint8_t)(hist_pages() - 1u);
        draw_aprs();
        /* draw_aprs() only fills gFrameBuffer.  Without this the window is
         * live (and swallows every key) but never reaches the LCD: the radio
         * looks frozen and no popup is visible. */
        ST7565_BlitStatusLine();
        ST7565_BlitFullScreen();
        return;
    }
#endif

#ifdef ENABLE_FEAT_F4HWN_TCC
    if (g.kind == 2u) {
        draw_tcc();
        return;
    }
#endif

    if (g.cur >= n)
        g.cur = (uint8_t)(n - 1u);
    if (g.page >= hist_pages())
        g.page = (uint8_t)(hist_pages() - 1u);

#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    /* The merged list: a receipt has its own one-page layout. */
    if (g.kind != 1u && hist_kind() == 2u) {
        draw_ack();
        return;
    }
#endif

    char s[32];
    char *o;

    UI_DisplayClear();

#ifdef ENABLE_FEAT_F4HWN_KLW
    if (g.kind == 1u) {
        if (g.page == 0u)
            draw_klw(&g.krec[g.cur]);
        else
            draw_klw_raw(&g.krec[g.cur]);
    } else
#endif
    {
        const tdcs_rec_t *r = &g.trec[M_IDX(g.mlist[g.cur])];

        for (uint8_t i = 0; i < TDCS_ROWS; i++) {
            const uint8_t idx = TDCS_PAGE_MAP[g.page][i];
            if (idx >= TDCS_FIELDS)
                continue;
            draw_field(i, r, idx);
        }
    }

    /* page number, top right of the first field row */
    o = s;
    *o++ = 'P';
    o = putu(o, (uint32_t)g.page + 1u);
    *o++ = '/';
    o = putu(o, hist_pages());
    *o = '\0';
    UI_PrintStringSmallNormal(s, TDCS_PAGE_X, 0, 0);

    /* footer: history index hard left, the report's age in the middle, EXIT
     * hard right - the LBJ window's arrangement. The index and the count are
     * this protocol's own, not both histories together. */
    o = s;
    o = putu(o, (uint32_t)g.cur + 1u);
    *o++ = '/';
    o = putu(o, n);
    *o = '\0';
    UI_PrintStringSmallNormal(s, 0, 0, TDCS_FOOTER);

    if (hist_kind() == 0u && g.trec[M_IDX(g.mlist[g.cur])].m.test)
        UI_PrintStringSmallCN("测试", TDCS_TEST_X, TDCS_FOOTER);

    o = putage(s, (uint16_t)(g.sec - hist_sec()));
    *o = '\0';
    UI_PrintStringSmallNormal(s, TDCS_AGE_X, 0, TDCS_FOOTER);

    UI_PrintStringSmallBold("EXIT", TDCS_EXIT_X, 0, TDCS_FOOTER);

    ST7565_BlitStatusLine();
    ST7565_BlitFullScreen();
}

/* ---- keys -------------------------------------------------------------- */
bool TDCS_HandleKey(uint8_t key, bool pressed, bool held)
{
    if (key == KEY_PTT) {
        TDCS_ClosePopup();
        TDCS_StopSampler();
        return false;
    }
    if (!g.popup)
        return false;
    if (gScreenToDisplay != DISPLAY_MAIN)
        return false;

    /* The low-battery page is drawn under this window and its EXIT handler runs
     * after this hook.  Close the window and hand the key over, so one press
     * confirms the warning instead of being swallowed here. */
    if (gLowBattery && !gLowBatteryConfirmed) {
        TDCS_ClosePopup();
        return false;
    }

    if (!pressed || held)
        return true;

    g.popSec = g.sec;

#ifdef ENABLE_FEAT_F4HWN_TCC
    if (g.kind == 2u) {
        if (g.tccQr) {
            /* The code stays until the operator closes it; only a fresh STAR
             * or EXIT acts, every other key is swallowed. */
            if (key == KEY_STAR || key == KEY_EXIT) {
                g.tccQr = false;
                BACKLIGHT_TurnOn();
                gUpdateStatus = true;
                g.dirty = true;
            }
            return true;
        }
        if (key == KEY_3) {
            /* 9 pages the window, so the position slot switch is on 3. */
            if (LBJ_PosCyclePrimary())
                g.dirty = true;
            return true;
        }
        if (key == KEY_STAR) {
            if (g.tcc.fix && LBJ_QR_BuildInto(g.tcc.lat6, g.tcc.lon6)) {
                g.tccQr = true;
                BACKLIGHT_TurnOn();
                gBacklightCountdown_500ms = 0;   /* no timeout while the code is up */
                g.dirty = true;
            }
            return true;
        }
    }
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    if (g.kind != 1u && hist_kind() == 2u) {
        if (g.ackQr) {
            if (key == KEY_STAR || key == KEY_EXIT) {
                g.ackQr = false;
                BACKLIGHT_TurnOn();
                gUpdateStatus = true;
                g.dirty = true;
            }
            return true;
        }
        if (key == KEY_3) {
            if (LBJ_PosCyclePrimary())
                g.dirty = true;
            return true;
        }
        if (key == KEY_STAR) {
            const ack_rec_t *r = &g.arec[g.cur];
            if (r->fix && LBJ_QR_BuildInto(r->lat6, r->lon6)) {
                g.ackQr = true;
                BACKLIGHT_TurnOn();
                gBacklightCountdown_500ms = 0;
                g.dirty = true;
            }
            return true;
        }
    }
#endif

    if (key == KEY_EXIT) {
        TDCS_ClosePopup();
        return true;
    }
    if (key == KEY_UP || key == KEY_DOWN) {
        const uint8_t n = hist_count();
        if (n) {
            int t = (int)g.cur + ((key == KEY_UP) ? -1 : 1);
            if (t < 0) t = 0;
            if (t > (int)n - 1) t = (int)n - 1;
            if ((uint8_t)t != g.cur) {
                g.cur = (uint8_t)t;
                g.page = 0u;
                g.dirty = true;
            }
        }
        return true;
    }
    if (key == KEY_6) {
        if (g.page > 0u) {
            g.page--;
            g.dirty = true;
        }
        return true;
    }
    if (key == KEY_9) {
        if ((uint8_t)(g.page + 1u) < hist_pages()) {
            g.page++;
            g.dirty = true;
        }
        return true;
    }
    return true;
}

/* ---- 10 ms tick -------------------------------------------------------- */
void TDCS_Tick(void)
{
    if (++g.subSec >= 100u) {
        g.subSec = 0u;
        g.sec++;
    }

    uint8_t b;
#ifdef ENABLE_FEAT_F4HWN_APRS
    if (g.aprs) {
        /* All three slicers, like TDCS and the APRS RX app: NRZI is undone
         * here, on the level each slicer queued. */
        for (uint8_t i = 0; i < APRS_SLICERS; i++) {
            for (uint8_t k = 0; k < 64u && pop_bit(i, &b); k++) {
                const uint8_t bit = (b == g.asl[i].last) ? 1u : 0u;
                g.asl[i].last = b;
                aprs_framer_bit(&g.asl[i], bit);
            }
        }
    } else
#endif
    {
        for (uint8_t i = 0; i < TDCS_SLICERS; i++) {
            for (uint8_t k = 0; k < 64u && pop_bit(i, &b); k++)
                tdcs_framer_bit(&g.fr[i], b);
        }
    }

    ledService();
#ifdef ENABLE_FEAT_F4HWN_TCC
    if (g.tccQr)
        gBacklightCountdown_500ms = 0;   /* the QR page stays lit */
#endif
#ifdef ENABLE_FEAT_F4HWN_TDCS_ACK
    if (g.ackQr)
        gBacklightCountdown_500ms = 0;
#endif

    if (g.dismissed && !g_SquelchLost)
        g.dismissed = false;

    if (gCurrentFunction == FUNCTION_TRANSMIT || gPttIsPressed) {
        TDCS_ClosePopup();
        TDCS_StopSampler();
        return;
    }

    if (g.popup) {
        gBatterySaveCountdown_10ms = battery_save_count_10ms;
        if (gCurrentFunction == FUNCTION_POWER_SAVE)
            FUNCTION_Select(FUNCTION_FOREGROUND);
    }

    if (gCurrentFunction == FUNCTION_POWER_SAVE) {
        TDCS_StopSampler();
        return;
    }

#ifdef ENABLE_FEAT_F4HWN_APRS
    /* APRS on a plain FM channel: the same squelch-gated sampler, but the
     * HDLC framer instead of the BCH one.  There is no 60 s watchdog and no
     * flush - a partial HDLC frame is simply dropped. */
    if (aprs_rx_vfo()) {
        if (g.on) {
            if (!g_SquelchLost) {
                if (++g.lostTicks >= APRS_LOST_DEBOUNCE)
                    TDCS_StopSampler();
            } else {
                g.lostTicks = 0u;
            }
        } else if (g_SquelchLost) {
            g.aprs = 1u;
            memset(g.asl, 0, sizeof g.asl);   /* tdcs_start only clears g.fr */
            tdcs_start();
        }

        /* The same TDCPOP timeout as a TDCS report-opened window.  A window
         * opened by MSGBOX is pinned and never times out. */
        if (g.popup && !g.dismissed && !g.pinned) {
            static const uint8_t secs[] = { 0u, 3u, 5u, 10u, 60u };
            const uint8_t t = gRalPopupTime;
            if (t < 5u && secs[t] && (uint16_t)(g.sec - g.popSec) >= secs[t])
                TDCS_ClosePopup();
        }

        if (g.dirty) {
            g.dirty = false;
            g.popSec = g.sec;
            BACKLIGHT_TurnOn();
            gUpdateDisplay = true;
        }
        return;
    }
#endif

    if (!tdcs_any_vfo()) {
        TDCS_StopSampler();
        /* A window opened by hand is a history viewer: it stays up on any
         * channel, or the reports already decoded could not be read after
         * switching mode or frequency. Only a report-opened window closes when
         * the receiver leaves TDCS. */
        if (!g.popup || !g.pinned) {
            TDCS_ClosePopup();
            if (!g_SquelchLost) g.dismissed = false;
            return;
        }
        if (g.dirty) {
            g.dirty = false;
            g.popSec = g.sec;
            BACKLIGHT_TurnOn();
            gUpdateDisplay = true;
        }
        return;
    }

    /* Dual watch has the other VFO up: the window stays (the operator is
     * reading a report, not watching a channel), only the sampler stops. */
    if (!TDCS_RxVfoIsTdcs()) {
        TDCS_StopSampler();
        if (g.dirty) {
            g.dirty = false;
            g.popSec = g.sec;
            BACKLIGHT_TurnOn();
            gUpdateDisplay = true;
        }
        return;
    }

    if (g.on) {
        if (++g.ticks >= TDCS_MAX_TICKS) {
            TDCS_StopSampler();
            tdcs_flush();
        } else if (!g_SquelchLost) {
            if (++g.lostTicks >= TDCS_LOST_DEBOUNCE) {
                TDCS_StopSampler();
                tdcs_flush();
            }
        } else {
            g.lostTicks = 0u;
        }
    } else {
        if (g_SquelchLost) {
#ifdef ENABLE_FEAT_F4HWN_APRS
            g.aprs = 0u;
#endif
            tdcs_start();
        }
    }

    if (g.popup && !g.dismissed && !g.pinned) {
        static const uint8_t secs[] = { 0u, 3u, 5u, 10u, 60u };
        uint8_t t = gRalPopupTime;
#ifdef ENABLE_FEAT_F4HWN_KLW
        if (g.kind == 1u)
            t = gEeprom.KLW_POPUP_TIME;
#endif
#ifdef ENABLE_FEAT_F4HWN_TCC
        if (g.kind == 2u)
            t = gEeprom.TCC_POPUP_TIME;
#endif
        if (t < 5u && secs[t] && (uint16_t)(g.sec - g.popSec) >= secs[t])
            TDCS_ClosePopup();
    }

    if (g.dirty) {
        g.dirty = false;
        g.popSec = g.sec;
        BACKLIGHT_TurnOn();
        gUpdateDisplay = true;
    }
}
