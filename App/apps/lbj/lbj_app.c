/* Copyright 2026
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * LBJ RX (development build) - receives Chinese railway LBJ (POCSAG 1200 baud,
 * direct FSK, ~821.24 MHz) and shows the decoded LBJ-family messages (address
 * window 1233980..1234020; other POCSAG traffic is ignored). Reference:
 * Sdr-Is-Fun/RTL_SDR_LBJ_RECEIVER and APRS RX on this firmware.
 *
 * The BK4829 has no POCSAG/FM-data demodulator, so as EPIRB 406 / APRS RX do,
 * the RX audio reaches PA4 (voice DAC pin, held at mid-scale by the MCU DAC) and
 * is sampled on ADC channel 4 at 19.2 kHz (16 samples per 1200-baud bit), timed
 * from SysTick, continuously. The receiver is switched to RAW (RX HPF/LPF,
 * de-emphasis and AFC off): the de-emphasis would destroy the NRZ baseband.
 * Each sample goes through the model in test/model_rx.py: slow baseline tracker
 * (512 samples, slower than a run of 13 equal bits), low-pass biquad, a one-bit
 * matched-filter boxcar (weak-signal win), symmetric peak tracker with
 * hysteresis, proportional DPLL (65536/bit), then POCSAG sync (popcount <= 2) /
 * batch / BCH(31,21) with the parity bit checked / the LBJ BCD layout. A
 * codeword the BCH cannot correct is not dropped: its 20 bits are lost in place
 * and shown as '?', so the rest of the report survives (soft erasure, upstream).
 *
 * Keys: UP/DOWN pick the newer/older record (one step per press, no auto-repeat);
 * 1 speaker; 4 backlight always-on / timeout; EXIT quit. English only - there
 * is no language toggle. SUM-only for now. The bottom status
 * bar (tiny font) shows the key-state hints (4 backlight, 1 speaker) then x/y
 * (selected record / total, 1 = newest), drawn from launch (0/0). The strength
 * now sits on the address row as "-87dB" in the small (not bold) font, taken
 * report was received rather than polled. Nothing is written to the app config
 * any more, so every launch starts from the defaults (speaker off, English).
 * The PDU page and the M/S/W/F/B counter row are kept under #if 0 (they
 * overflowed the 4 KiB overlay); restore them together.
 *
 * For the new-generation LB alert the SUM page decodes the detail block:
 * 1234001/1234002 carry a standalone 15..64-char block (a shorter one is the
 * truncated detail, never a short block), or a merged 65-char report (15-char
 * short prefix + 50-char block); 1233999/1234000 carry the merged form.
 * Inside the block, [0:4] is 2 ASCII prefix chars, [4:7] the
 * 3-digit model code, [7:12] the loco number, [12:14] the end flag, [14:30]
 * the GB2312 route, [30:39]/[39:47] the coordinates as DDD MM MMMM (degrees
 * + minutes, plain decimal nibbles, no decimal point). They are shown as DMS
 * with the same validity check the upstream Android receiver applies; a bad
 * pair hides the row. The train/speed/km come from
 * a merged report's own short prefix, or from the most recent 1233999/1234000
 * short report. A detail report and its 1233999/1234000 base alert stay as
 * separate history entries. The model row always shows the English
 * abbreviation (DF4C/SS7E...); the GB2312 name table is gone from the assets.
 * The row labels (车次/速度/公里标/车型/线路) and the report kind (短报文/
 * 长报文/合并报文) are drawn from the app's own 8x8 glyph strips in the assets,
 * so the window looks the same on a CN-font firmware and on the original
 * F4HWN 8.0.0, whose small-font printer has no GB2312 path. The route row shows
 * 线路 + the pinyin initial of each GB2312 route character (level-1 is sorted
 * by pinyin, so a 23-entry boundary table in the assets is all it takes).
 * The coordinates row is a compile option (LBJ_COORDS), off by default.
 *
 * The train number is prefixed with the 2 ASCII train-class chars at [0:4]
 * (K/T/D/C...), each packed as 2 BCD nibbles like the route: they are sticky in
 * g.pref (as LBJ_Console's lbjClass), so a short report with no detail block
 * still carries the last prefix seen. The top status bar is left exactly as the
 * firmware's UI_DisplayStatus() draws it - the app draws no title (an app title
 * there was wiped by UI_DisplayStatus()'s own UI_StatusClear() before blit) and
 * no frequency, which also freed the overlay bytes this prefix needed.
 */

#include "lbj_app.h"
#include "lbj_dec.c"           /* the POCSAG/LBJ core (same translation unit) */

lbj_globals_t g;

/* ---- MCU registers (PY32F071, core and SysTick at 48 MHz, 10 ms period) ---- */
static inline volatile uint32_t *hw(uint32_t a){
    volatile uint32_t *p=(volatile uint32_t *)a;
    __asm__("" : "+l"(p));
    return p;
}
#define SYST_LOAD   (*(volatile uint32_t *)0xE000E014u)
#define SYST_VAL    (*(volatile uint32_t *)0xE000E018u)
#define ADC_SR      (hw(0x40012400u)[0x00/4])
#define ADC_CR2     (hw(0x40012400u)[0x08/4])
#define ADC_SMPR3   (hw(0x40012400u)[0x14/4])
#define ADC_SQR3    (hw(0x40012400u)[0x38/4])
#define ADC_DR      (hw(0x40012400u)[0x50/4])
#define GPIOA_MODER (*(volatile uint32_t *)0x50000000u)
#define DAC_CR      (hw(0x40007400u)[0x00/4])
#define DAC_SWTRIGR (hw(0x40007400u)[0x04/4])
#define DAC_DHR12R1 (hw(0x40007400u)[0x08/4])
#define RCC_APBENR1 (*(volatile uint32_t *)0x4002103Cu)
#define RCC_DACEN   (1u << 29)
#define DAC_CR_BIAS ((1u << 0) | (1u << 1) | (1u << 2) | (7u << 3))
#define BIAS_CODE   2048u
#define ADC_SR_EOC     (1u << 1)
#define ADC_CR2_START  ((1u << 22) | (1u << 20))
#define SMP8_POS       24u
#define SMP4_POS       12u
#define ADC_CH_PA4     4u
#define FS             19200u
#define CYC_PER_SAMPLE (48000000u / FS)
#define HOUSE_EVERY    960u    /* samples between key/screen slots (50 ms) */
#define BUSY_MAX       100u    /* serve keys anyway after 5 s inside a message */
#define LBJ_HOLD_RSSI_DBM (-105) /* a carrier this strong keeps the 50 ms
                                  * service slot away from the sampler: the
                                  * draw is ~11 ms and the sync word is
                                  * 26.7 ms, so a draw over the preamble
                                  * would feed dem_skip() a run of zeros and
                                  * lose the batch.  The redraw stays
                                  * pending. */

#define REG_2B  0x2Bu          /* RX HPF/LPF + de-emphasis + AFC (EPIRB 406 RAW) */
#define REG_73  0x73u
/* [C7] Pin registers: the frequency pair (BK4819_SetFrequency is nothing but
 * these two writes), the channel filter and the RX control register. 82123750 =
 * 821.2375 MHz in 10 Hz units, the same channel as the resident LBJ dual-watch. */
#define REG_30  0x30u          /* RX/TX control: VCO calib + PLL VCO + RX link */
#define REG_38  0x38u
#define REG_39  0x39u
#define REG_33  0x33u
#define REG_43  0x43u          /* RF/IF filter bandwidth (the VFO's CHANNEL_BANDWIDTH) */
/* BK4819_SetFilterBandwidth(BK4819_FILTER_BW_WIDE, true): 25 kHz and the same
 * width for weak signals, the filter the resident receiver uses for LBJ.  An
 * IQ recording of the real signal (5 s at 250 kHz, 821.25 MHz) puts the FSK
 * tones at +/-4.3 kHz - about 10 kHz of signal, not the +/-1.6 kHz the old
 * comment here claimed - so a 12.5 kHz filter leaves 1 kHz of margin and sits
 * right on the skirts.  Narrowing it decoded no better on that recording. */
#define REG43_LBJ 0x3628u
#define LBJ_FREQ_HZ10 82123750u

/* ---- demodulator (test/model_rx.py, class DemodInt; the C is a transcription) */
#define DC_SHIFT   9          /* ~512 samples = 26.7 ms, as upstream's >>8 at
                               * 9.6 kHz: slower than a run of 13 equal bits,
                               * so the baseline never chases the droop */
#define PK_SHIFT  10          /* ~1024 samples = 53 ms.  The old 8 (13.3 ms)
                               * followed the payload's 13-bit runs (10.8 ms)
                               * and lost margin on fading signals; the real
                               * 2026-11 recordings improved from 13/3 to
                               * 15/1 clean words on the strong page. */
#define PLL_STEP   4096        /* 65536 per bit / 16 samples per bit */
#define PLL_SHIFT  3           /* proportional DPLL: phase -= err >> 3, as
                                * upstream (no integral term: it only cost code
                                * and RAM, the model is identical without it) */
#define BOX        16u         /* 1-bit matched filter (samples per bit) */
#define M_B0       725         /* low-pass biquad 1500 Hz @ 19.2 kHz, Q14 */
#define M_B1       1451
#define M_A1     (-21674)
#define M_A2       8192

typedef struct {
    int32_t dc;
    int32_t x1, x2, y1, y2;
    int32_t hi, lo;
    int32_t ph;
    int32_t bsum;                  /* running sum of the last BOX samples */
    int16_t box[BOX];
    uint8_t last, bi;
} dem_t;

/* ---- decoded-message history ---- */
#define HISTORY   8u
#define BCDMAX    96u


#define RF_ERR  1u             /* [C6] not fully correctable: show '!'         */
#define RF_LBJ  2u             /* address belongs to the LBJ set               */



/* ---- tiny freestanding helpers ---- */
void *memset(void *d, int c, size_t n){ uint8_t *p=d; while(n) p[--n]=(uint8_t)c; return d; }
void *memcpy(void *d, const void *s, size_t n){ uint8_t *p=d; const uint8_t *q=s; while(n){--n;p[n]=q[n];} return d; }

/* ---- formatting (repeated subtraction: no division) ---- */
char *put(char *o,const char *s){ while(*s)*o++=*s++; return o; }
static unsigned sub(uint32_t *v,uint32_t d){ unsigned q=0; while(*v>=d){ *v-=d; q++; } return q; }
static const uint32_t P10U[]={1000000u,100000u,10000u,1000u,100u,10u,1u};
char *putu(char *o,uint32_t v){
    bool lead=false;
    for(uint8_t i=0;i<7u;i++){
        unsigned c=sub(&v,P10U[i]);
        if(c||lead||i==6u){ *o++=(char)('0'+c); lead=true; }
    }
    return o;
}
/* decimal value of up to n chars (non-digits ignored) */uint32_t digv(const char *p,uint8_t n){
    uint32_t v=0;
    for(uint8_t i=0;i<n;i++){ char c=p[i]; if(c>='0'&&c<='9') v=v*10u+(uint32_t)(c-'0'); }
    return v;
}
/* True when the n chars are digits plus the blanks a transmitter leaves in the
 * unused leading positions of a fixed-width number (the speed's hundreds, the
 * km post's thousands). A blank means 0 there, so it must not hide the value;
 * a '?' is a lost word and must still read as a dash, never a fake 0, and so
 * must an all-blank field (no number sent at all). The firmware's bcdpad(). */
bool bcdpad(const char *p,uint8_t n){
    bool any=false;
    for(uint8_t i=0;i<n;i++){ char c=p[i]; if(c==' ') continue; if(c<'0'||c>'9') return false; any=true; }
    return any;
}
#ifdef LBJ_COORDS   /* [C3] coordinates: a compile option, off by default */
/* One DMS coordinate field, read exactly as the upstream Android receiver
 * reads the detail block: dg degree nibbles then MM MMMM minutes - all plain
 * decimal nibbles with no decimal point (lon [30:39], lat [39:47]). Writes
 * "DDD-MM.M<E>" and returns the new end, or NULL when a nibble is not a
 * digit, the minutes are >= 60 or the longitude starts above 1, so a
 * corrupted block shows no coordinates at all instead of a plausible wrong
 * pair. Degrees and minutes are copied digit by digit, as upstream prints
 * them (leading zeros kept); the minutes keep a single decimal (0.1' = about
 * 185 m) because the address and the dB figure share the row now. */
static char *putdms(char *o,const char *p,uint8_t dg,char hemi){
    for(uint8_t i=0;i<dg+6u;i++) if(p[i]<'0'||p[i]>'9') return NULL;
    if(p[dg]>'5') return NULL;                  /* minutes must be < 60  */
    if(dg==3u && p[0]>'1') return NULL;         /* longitude <= 19x      */
    for(uint8_t i=0;i<dg;i++) *o++=p[i];        /* degrees, as upstream  */
    *o++='-'; *o++=p[dg]; *o++=p[dg+1u]; *o++='.';
    *o++=p[dg+2u];
    *o++=hemi;
    return o;
}
#endif  /* LBJ_COORDS */

#define ROWY(i) ((uint8_t)((i)*8u))

/* ---- PA4 bias (AC-coupled audio needs a mid-scale reference; EPIRB 406) ---- */
static void biasOn(uint32_t moder,uint32_t rcc){
    GPIOA_MODER=moder|(3u<<8);
    RCC_APBENR1=rcc|RCC_DACEN;
    DAC_CR=DAC_CR_BIAS;
    DAC_DHR12R1=BIAS_CODE;
    DAC_SWTRIGR=1u;
}
static void biasOff(uint32_t dac,uint32_t dhr,uint32_t rcc,uint32_t moder){
    DAC_CR=dac; DAC_DHR12R1=dhr; RCC_APBENR1=rcc; GPIOA_MODER=moder;
}
static void adcSelPA4(void){
    ADC_SMPR3=(g.savedSmpr3&~(7u<<SMP4_POS))|(((g.savedSmpr3>>SMP8_POS)&7u)<<SMP4_POS);
    ADC_SQR3=(g.savedSqr3&~0x1Fu)|ADC_CH_PA4;
}
static void adcRestore(void){ ADC_SQR3=g.savedSqr3; ADC_SMPR3=g.savedSmpr3; }
static uint16_t adcRead(void){
    ADC_CR2|=ADC_CR2_START;
    for(uint16_t n=0; !(ADC_SR&ADC_SR_EOC) && n<2000u; n++){}
    return (uint16_t)(ADC_DR&0x0FFFu);
}

/* ---- absolute cycle clock: ticks_ms * 48000 + position in the period ----
 * As SSTV and upstream POCSAG RX do: a blocking service (a full LCD blit is
 * ~11 ms) cannot lose a whole SysTick period the way a counter of SYST_VAL
 * differences can. The double read keeps the pair consistent across a period
 * wrap. Wraps every ~89 s (2^32 / 48 MHz) and the (int32_t)(now - next) gap
 * stays far under 44 s, so the signed comparison below stays valid. */
static uint32_t clkCyc(void){
    uint32_t t,v;
    do { t=g.A->ticks_ms(); v=SYST_VAL; } while(t!=g.A->ticks_ms());
    return t*48000u + (SYST_LOAD-v);
}

/* ---- one ADC sample through the model (DemodInt.sample) ---- */
static void dem_sample(dem_t *m,int32_t x){
    m->dc += (x - m->dc) >> DC_SHIFT;
    int32_t y = x - m->dc;
    int32_t o = (M_B0*y + M_B1*m->x1 + M_B0*m->x2 - M_A1*m->y1 - M_A2*m->y2) >> 14;
    m->x2=m->x1; m->x1=y; m->y2=m->y1; m->y1=o;
    /* One-bit matched filter: running sum of the last BOX samples. The sum is
     * BOX times the mean, but the slicer tracks its own peak-to-peak, so no
     * division is needed. Its null at the bit rate also rejects the data
     * harmonics (the weak-signal win). */
    m->bsum += o - m->box[m->bi];
    m->box[m->bi] = (int16_t)o;
    m->bi = (uint8_t)((m->bi + 1u) & (BOX - 1u));
    y = m->bsum;
    m->hi -= (m->hi - y) >> PK_SHIFT;
    if(y > m->hi) m->hi = y;
    m->lo += (y - m->lo) >> PK_SHIFT;
    if(y < m->lo) m->lo = y;
    /* Hysteresis slice (as the reference _d8): only flip beyond the mid +/- h
     * band, so noise near the threshold neither flips the bit nor kicks the
     * DPLL. */
    const int32_t mid = (m->hi + m->lo) >> 1;
    const int32_t h = (m->hi - m->lo) >> 6;
    uint8_t level = m->last;
    if(y > mid + h) level = 1u; else if(y < mid - h) level = 0u;
    if(level != m->last){
        int32_t err = m->ph;
        if(err > 32768) err -= 65536;
        m->ph -= err >> PLL_SHIFT;
        if(m->ph < 0) m->ph += 65536; else if(m->ph >= 65536) m->ph -= 65536;
    }
    m->last = level;
    int32_t p0 = m->ph;
    m->ph += PLL_STEP;
    if(p0 < 32768 && m->ph >= 32768) lbj_rx_bit(&g.rx, level);
    if(m->ph >= 65536) m->ph -= 65536;
}

/* One sample that was NOT read (the keys and the screen were served): the DPLL
 * phase runs on and the missing bit is taken as a zero, so a codeword keeps
 * its alignment across the slot (upstream Demod.skip). The filters and the
 * slicer state are left untouched, there is no ADC value for them. */
static void dem_skip(dem_t *m){
    int32_t p0 = m->ph;
    m->ph += PLL_STEP;
    if(p0 < 32768 && m->ph >= 32768) lbj_rx_bit(&g.rx, 0u);
    if(m->ph >= 65536) m->ph -= 65536;
}

/* ---- callbacks from the decoder core ---- */
/* LBJ address family receive window (matches the upstream receiver):
 * 1233980..1234020. Anything else is other POCSAG traffic and is dropped
 * before it can reach the history (note: the #if 0 PDU page used to show
 * every address - restore this filter's removal together with that page). */
static bool in_lbj(uint32_t a){ return (uint32_t)(a - 1233980u) <= 40u; }
/* The addresses the SUM page knows how to lay out: 1233999..1234002. */
static bool is_lbj(uint32_t a){ return (uint32_t)(a - 1233999u) <= 3u; }

/* ---- new-generation LB alert: the detail block -------------------------
 * 1234001/1234002: standalone detail of 15..64 chars at [0:len), or merged
 * after a 15-char short prefix ([15:65] of a 65-char report).
 * 1233999/1234000: only the merged form (len >= 65).
 * Inside the block: [0:4] 2 ASCII prefix chars, [4:7] 3-digit model code,
 * [7:12] loco number, [12:14] end flag, [14:30] GB2312 route, [30:39] and
 * [39:47] DDDMM.MMMM / DDMM.MMMM coordinates. */
#define DET_NIB    50u         /* detail block length (nibbles)   */
#define DET_MERGED 65u         /* 15-char short block + 50 detail */
#define DET_MIN    15u         /* shortest standalone detail      */

/* true when the record carries a decodable detail block. The address picks
 * the family: a page on 1234001/1234002 is a detail as soon as it carries
 * one, so a detail that lost its tail never reads as a short block. */
bool hasdet(uint32_t a,uint8_t len){
    if(!is_lbj(a)) return false;                 /* only 1233999..1234002 */
    if(a>=1234001u) return len>=DET_MIN;         /* 1234001/1234002: standalone or merged */
    return len>=DET_MERGED;                      /* 1233999/1234000: merged only */
}

/* 短报文 / 长报文 / 合并报文: the page kind, by address and length. */
uint8_t kind_id(const rec_t *r)
{
    if (hasdet(r->addr, r->len))
        return (r->len >= DET_MERGED) ? S_MERGED : S_LONG;
    return S_SHORT;
}

void lbj_emit_msg(const lbj_rx_t *r, const char *bcd, uint16_t len){
    if(!in_lbj(r->addr)) return;      /* keep the LBJ family only */
#ifdef LBJ_HIDE9
    /* Optional build: never keep a report whose train number starts with 9.
     * Mirrors puttrain(): the sticky prefix char comes first and only when
     * there is none does the short block's first non-blank digit show. A
     * standalone detail (15..64 chars) borrows the last short block. */
    {
        const char *p=(len>=DET_MIN&&len<DET_MERGED)?g.sess:bcd;
        char c=g.pref[0]?g.pref[0]:g.pref[1];
        if(!c) for(uint8_t i=0;i<6u;i++) if(p[i]!=' '){ c=p[i]; break; }
        if(c=='9') return;
    }
#endif
    g.A->backlight_on();              /* wake the screen on RX activity */
    g.ledPhase=4u;                    /* green LED: on/off/on/off, 100 ms a step */
    rec_t *rec=g.hist[HISTORY-1u];
    for(uint8_t k=HISTORY-1u;k;k--) g.hist[k]=g.hist[k-1u];
    g.hist[0]=rec;
    rec->addr=r->addr;
    rec->func=r->func;
    /* [C6] the BCH verdict of this report: RF_ERR = not fully correctable (the
     * row ends with '!'), rec->cor = a codeword was repaired (ends with '*'). */
    rec->flags=(uint8_t)(r->err?RF_ERR:0u);
    rec->cor=r->cor;
    rec->rssi=(int16_t)g.A->rssi_dbm();     /* [C2] the strength right now */
    /* rec->flags (RF_LBJ) is only read by the #if 0 PDU page. */
    /* rec->flags=(uint8_t)((r->err?RF_ERR:0u) | (is_lbj(r->addr)?RF_LBJ:0u)); */
    rec->len=(uint8_t)(len>BCDMAX?BCDMAX:len);
    for(uint8_t i=0;i<rec->len;i++) rec->bcd[i]=bcd[i];
    if((r->addr==1233999u||r->addr==1234000u) && len>=15u){   /* remember the short block */
        for(uint8_t i=0;i<15u;i++) g.sess[i]=bcd[i];
        g.sessValid=true;
    }
    if(g.count<HISTORY) g.count++;
    g.cur=0;
    g.redraw=1u;
}

/* ---- display ---- */
#if 0   /* DEBUG: shared counter row (M/S/W/F/B). Disabled to fit the 4 KiB
         * overlay; restore together with the PDU page below AND the counter
         * fields in lbj_rx_t (lbj_dec.h) plus their increments in lbj_dec.c. */
static void counters(uint8_t y){
    char *o=str;
    *o++='M'; o=putu(o,g.rx.msgs);
    *o++=' '; *o++='S'; o=putu(o,g.rx.syncs);
    *o++=' '; *o++='W'; o=putu(o,g.rx.words);
    *o++=' '; *o++='F'; o=putu(o,g.rx.fix);
    *o++=' '; *o++='B'; o=putu(o,g.rx.bad);
    tiny(y,o);
}
#endif
/* bcd char -> raw 4-bit value (inverse of the decoder's BCD alphabet). */
uint8_t nib(char c){
    if(c>='0'&&c<='9') return (uint8_t)(c-'0');
    switch(c){
        case '*': return 10u; case 'U': return 11u; case ' ': return 12u;
        case '-': return 13u; case ')': return 14u; case '(': return 15u;
        default:  return 0u;
    }
}



/* SUM page: the firmware's popup layout, row for row.
 *   row0 train + direction + the BCH verdict       row1 "SPD xx km/h"
 *   row2 "KM xxxxx.x"   row3 model + registration  row4 route
 *   row5 "<addr> -87dB"
 * 1234001/1234002 (detail): model/route from the detail block, speed and km
 * from the short prefix. 1233999/1234000 (short): no detail block at all, so
 * rows 3/4 get the firmware's dashes. A merged 65-char report carries its own
 * short prefix; a standalone detail (15..64 chars) borrows the most recent
 * short report kept in g.sess. */

#if 0   /* DEBUG: the PDU page (all messages + address/func/LBJ/BCH + raw BCD).
         * Disabled to fit the 4 KiB overlay; the app is SUM-only for now.
         * Restore with the counters row above and the key-3 page switch. */
/* All decoded messages, any address (page 1); the debug info lives here. */
__attribute__((noinline))
static void drawPdus(char *s){
    if(!g.count){ if(g.A->ticks_ms()&512u) tiny(ROWY(1),put(str,s+T_WAIT)); counters(ROWY(6)); return; }
    uint8_t shown=0;
    for(uint8_t i=g.top;i<g.count && shown<3u;i++,shown++){
        const rec_t *rec=g.hist[i];
        const char *b=rec->bcd;
        char *o=str;
        *o++='A'; o=putu(o,rec->addr);
        *o++=' '; *o++='F'; *o++=(char)('0'+rec->func);
        *o++=' '; o=put(o,(rec->flags&RF_LBJ)?s+T_LBJ:s+T_NOLBJ);
        *o++=' '; *o++=(rec->flags&RF_ERR)?'!':'+';
        tiny(ROWY((uint8_t)(shown*2u)),o);
        o=str; uint8_t n=(uint8_t)(rec->len<32u?rec->len:32u);
        for(uint8_t k=0;k<n;k++) *o++=safe((uint8_t)b[k]);
        tiny(ROWY((uint8_t)(shown*2u+1u)),o);
    }
    counters(ROWY(6));
}
#endif

__attribute__((noinline))
static void draw(void){
    const app_api_t *A=g.A;
    char s[UI_SIZE] __attribute__((aligned(4)));
    A->asset_read(0,s,UI_SIZE);
    A->display_clear();
    /* The status bar is left exactly as UI_DisplayStatus() draws it: its first
     * action is UI_StatusClear(), so an app-drawn title there would be wiped
     * before blit (it was). draw_battery() is that call; no frequency either. */
    A->draw_battery();
    /* The rows live in the leaves: load, call, load the next one. Only one
     * leaf is resident at a time, which is what keeps root + leaf <= 4 KiB. */
    if(g.count){
        A->leaf_load(LEAF_SUM);
        lbj_draw_sum(s);
        A->leaf_load(LEAF_DET);
        lbj_draw_rows(s);
        lbj_draw_footer(s);
    } else {
        A->leaf_load(LEAF_DET);
        lbj_draw_footer(s);
    }

    A->blit_status();
    A->blit_full();
}

/* ---- input ---- */
static void handleKeys(void){
    const app_api_t *A=g.A;
    uint8_t key=A->get_key();
    /* One step per press: acting on the raw held key every house slot would
     * auto-repeat at ~20/s and skip records. Only a new key does anything, and
     * after release (prevKey=INVALID) nothing moves until the next press. */
    if(key==APP_KEY_INVALID||key==g.prevKey){ g.prevKey=key; return; }
    g.prevKey=key;
    int d=A->nav_dir(key);
    if(d){
        /* SUM only: one step per press through the record history. */
        int t=(int)g.cur+d;
        if(t<0) t=0;
        if(t>=(int)g.count) t=(int)g.count-1;
        if(t<0) t=0;
        if((uint8_t)t!=g.cur){ g.cur=(uint8_t)t; g.redraw=1u; }
        return;
    }
    g.redraw=1u;
    switch(key){
        case APP_KEY_EXIT: g.running=false; break;
        case APP_KEY_1:    g.spk=!g.spk; A->audio_path(g.spk); break;
        /* Key 2 is unused: there is no clear-history shortcut. */
        /* case APP_KEY_3: g.page^=1u; g.top=0; g.cur=0; break;  PDU page off */
#ifndef LBJ_NO_BL
        case APP_KEY_4:    g.blAlways=!g.blAlways;
                           A->backlight_on();   /* re-arm now; house() holds it on when ON */
                           break;
#endif
        default: break;
    }
}

/* ---- keys and screen, between frames ---- */
static void house(void){
    const app_api_t *A=g.A;
    handleKeys();
    if(!g.running) return;
    /* [C2] no live RSSI any more: the strength is captured once, when a report
     * is received, and drawn on the address row. This also drops the 0.5 s full
     * screen redraw that the live value used to trigger.
    // g.rssi=A->rssi_dbm();
    // uint32_t now=A->ticks_ms();
    // if((uint32_t)(now-g.rssiMs)>=500u){ g.rssiMs=now; g.redraw=1u; }
     */
#ifndef LBJ_NO_BL
    if(g.blAlways) A->backlight_on();   /* re-arm BLTime every slot so it never expires */
#endif
    /* The fade only advances inside BACKLIGHT_Update(), which this service
     * drives: without it a dark panel would never light up after key 4 or a
     * decode wake-up (TurnOn just sets the target brightness). */
    A->backlight_update();
    if(!g.redraw) return;
    g.redraw=0;
    adcRestore();
    A->battery_sample();
    adcSelPA4();
    draw();
}

__attribute__((noinline))
static void listen(void){
    dem_t dm;                       /* on the stack: .bss counts toward the 4 KiB */
    memset(&dm,0,sizeof dm);
    dm.dc=BIAS_CODE; dm.hi=200; dm.lo=-200;   /* bsum is DC-free */

    adcSelPA4();
    uint32_t next=clkCyc();
    uint16_t cnt=0;
    uint16_t ledCnt=0;
    g.redraw=1u;
    while(g.running){
        while((int32_t)(clkCyc()-next)<0){}
        next+=CYC_PER_SAMPLE;
        dem_sample(&dm,adcRead());
        /* Green-LED double-blink: one step every 1920 samples (100 ms), i.e.
         * on 100 / off 100 / on 100 / off 100 - the same 100 ms "on" width the
         * radio's own A/B (RX-end) blink uses. The BK4819 GPIO6 write costs
         * ~40 us (< one sample period), so the sampler is not disturbed. */
        if(++ledCnt>=1920u){ ledCnt=0; if(g.ledPhase){ g.A->led((g.ledPhase&1u)==0u); g.ledPhase--; } }
        if(++cnt<HOUSE_EVERY) continue;
        cnt=0;
        if((g.rx.inmsg || g.A->rssi_dbm() > LBJ_HOLD_RSSI_DBM) &&
           ++g.busyFor<BUSY_MAX) continue;   /* keep sampling a message/carrier */
        g.busyFor=0;
        house();
        /* The samples the slot took were not read: run the bit clocks over them
         * and read the missing bits as zeros, so a batch keeps its codeword
         * alignment (upstream Demod.skip). */
        while((int32_t)(clkCyc()-next)>=0){
            next+=CYC_PER_SAMPLE;
            dem_skip(&dm);
        }
    }
    adcRestore();
}

__attribute__((section(".text.entry"),used))
void app_main(const app_api_t *api){
    rec_t recs[HISTORY];
    rec_t *hist[HISTORY];
    char text[40];
    uint16_t syn1[31];          /* BCH single-bit syndromes, built once */
    for(uint8_t k=0;k<HISTORY;k++) hist[k]=&recs[k];
    for(uint8_t p=0;p<31u;p++) syn1[p]=bch_syn(1u<<p);
    bch_syn1=syn1;
    g.A=api;
    g.hist=hist;
    g.text=text;
    g.prevKey=APP_KEY_INVALID;
    g.savedSqr3=ADC_SQR3; g.savedSmpr3=ADC_SMPR3;
    const uint32_t savedModer=GPIOA_MODER, savedDac=DAC_CR;
    const uint32_t savedRcc=RCC_APBENR1, savedDhr=DAC_DHR12R1;
    biasOn(savedModer,savedRcc);
    api->backlight_on();

    /* [C1] the speaker/display settings are no longer saved or loaded: the
     * overlay used to keep {bit0 speaker, bit1 English} in its app config
     * bytes. Every launch now starts from the defaults below - speaker off,
     * English display - and nothing is written back on exit. */
    // uint8_t cfg=0;
    // api->cfg_load(&cfg,1);
    // g.spk=(cfg&1u)!=0u;
    g.spk=false;
    g.page=0;

    /* RAW RX: HPF/LPF, de-emphasis and AFC off (EPIRB 406); the loader restores
     * the registers through RADIO_SetupRegisters on exit. */
    api->bk_write(REG_2B,(uint16_t)((api->bk_read(REG_2B)|0x0700u)&~0x0007u));
    api->bk_write(REG_73,(uint16_t)(api->bk_read(REG_73)|0x0010u));
    /* Pin REG_48 AF gain to 63/15 for the PA4 decoder; the loader's exit
     * RADIO_SetupRegisters() restores the user's SetVol/calibration. */
    api->bk_write(0x48u, 0xB3FFu);
#ifdef LBJ_PIN_FREQ
    /* [C7] Pin the receiver to the LBJ channel. The loader left RX on the user's
     * VFO, and the hardware comes back from the untouched gRxVfo->pRX->Frequency
     * through RADIO_SetupRegisters on exit - the same contract the RAW writes
     * above rely on, so there is nothing to restore here.
     *
     * This is the register set the firmware's own "change frequency while
     * running" code uses (app/spectrum.c SetF, app/chFrScanner.c ScanFastTune,
     * apps/epirb406 tune): the frequency pair, the 25 kHz IF filter, and REG_30
     * to 0 and back. The RAW bits above only bypass the audio-domain filters,
     * REG_43 keeps whatever the VFO menu asked for - which is a voice setting
     * when the VFO was not prepared for LBJ, so force it like AISRX does.
     * REG_30 is the important one: 0 and back makes the synthesizer recalibrate
     * and relock on the new frequency (ENABLE_VCO_CALIB lives in that register).
     * Outside an app that happens on every power-save wake-up (functions.c
     * FUNCTION_Select -> BK4819_Conditional_RX_TurnOn_and_GPIO6_Enable ->
     * BK4819_RX_TurnOn), so the resident receiver gets it for free - while an
     * overlay owns the foreground loop there is no wake-up to ride on. */
    api->bk_write(REG_38,(uint16_t)(LBJ_FREQ_HZ10 & 0xFFFFu));
    api->bk_write(REG_39,(uint16_t)(LBJ_FREQ_HZ10 >> 16));
    api->bk_write(REG_43,REG43_LBJ);
    /* K10: force the UHF antenna path (REG_33 bit 3 = UHF LNA, bit 2 = VHF
     * LNA). Writing the frequency pair does not select it, so an app launched
     * from a VHF channel would sit on 821 MHz with the VHF LNA and hear
     * nothing. The loader restores the VFO's own path on exit. */
    api->bk_write(REG_33,(uint16_t)((api->bk_read(REG_33)|0x08u)&~0x04u));
    const uint16_t r30 = api->bk_read(REG_30);
    api->bk_write(REG_30,0);
    api->bk_write(REG_30,r30);
#endif
    api->audio_path(g.spk);
    api->set_af(APP_AF_FM);
    api->delay_ms(50);

    g.running=true;
    listen();

    biasOff(savedDac,savedDhr,savedRcc,savedModer);
    api->led(false);           /* do not leave the green LED stuck mid-blink */
    api->set_af(APP_AF_MUTE);
    api->audio_path(false);
    /* [C1] cfg_save removed together with cfg_load. */
    // cfg=(uint8_t)((g.spk?1u:0u)|(g.en?2u:0u));
    // api->cfg_save(&cfg,1);
}
