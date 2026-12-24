/* Copyright 2026 Armel F4HWN
 * https://github.com/armel
 * Copyright 2026 Johan Denoyer (F4WAT) - https://github.com/jdenoy
 * Derived in part from Armel F4HWN's Broadcast FM app and F4WAT's si4732test.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License. (Apache-2.0)
 */

/*
 * Shared radio engine for the Broadcast leaves. One parameterised FM/AM code
 * path (the few differences branch on g.ctx.is_am): band limits, tuning and
 * the non-blocking manual scan, all working on the active-page context g.ctx.
 * Each leaf includes this header;
 * --gc-sections keeps only the functions that leaf actually calls, so the FM
 * engine is written once and never duplicated between an FM and an AM leaf.
 * The low-level Si4732 driver (si_cmd, power, mute) and the key loop live in
 * the root, not here.
 */

#ifndef BROADCAST_ENGINE_H
#define BROADCAST_ENGINE_H

#include "broadcast_app.h"

#define BR_SCAN_SETTLE 100u          /* ms the BK1080 needs before its lock reads true */

/* Si4732 datasheet AM bands: LW 153-279, MW 520-1710, SW 2300-26100 kHz. */
static const uint16_t amLo[3]   = {153u, 520u, 2300u};
static const uint16_t amHi[3]   = {279u, 1710u, 26100u};
/* AM tuning / scan step in kHz, user-cycled with A/B (1 -> 5 -> 9 -> 10). The
 * selection index (0..3) is persisted in am_band bits 4-5, so the band stays in
 * the low nibble and the store stays 16 bytes. */
static const uint8_t amStepKHz[4] = {1u, 5u, 9u, 10u};
#define AM_BAND(b)     ((uint8_t)((b)&0x0Fu))          /* band out of am_band       */
#define AM_STEPSEL(b)  ((uint8_t)((b)>>4))             /* step index out of am_band */

/* v rounded down to the AM raster, a multiple of the step (the 9 kHz channels
 * are 531, 540 ... and the 10 kHz ones 530, 540 ...), by subtraction: no
 * divide routine in the root. A few ms at worst (SW, 1 kHz). */
static __attribute__((noinline, unused)) uint16_t amFloor(uint16_t v, uint16_t s)
{
    uint16_t r=v;
    while(r>=s) r=(uint16_t)(r-s);
    return (uint16_t)(v-r);
}

/* ---- active-page context <-> store ---- */
/* AM limits on the raster of the step, so that tuning, wrapping and scanning
 * stay on the channels. */
static __attribute__((noinline, unused)) void ctx_limits(void)
{
    if(g.ctx.is_am){
        uint16_t s=amStepKHz[AM_STEPSEL(g.store.am_band)];
        g.ctx.step=s; g.ctx.nband=3u;
        g.ctx.lo=amFloor((uint16_t)(amLo[g.ctx.band]+s-1u),s);
        g.ctx.hi=amFloor(amHi[g.ctx.band],s);
    } else {
        g.ctx.lo=BR_FM_LO; g.ctx.hi=BR_FM_HI;
        g.ctx.step=1u; g.ctx.nband=1u;
    }
}
static inline void ctx_load(uint8_t page)
{
    if(page==PAGE_AM){
        g.ctx.is_am=true;
        g.ctx.band=AM_BAND(g.store.am_band);
        g.ctx.freq=g.store.am_freq_playing; g.ctx.sel_freq=g.store.am_sel_freq;
    } else {
        g.ctx.is_am=false;
        g.ctx.band=0u;
        g.ctx.freq=g.store.fm_freq_playing; g.ctx.sel_freq=g.store.fm_sel_freq;
    }
    ctx_limits();
}
static inline void ctx_save(void)
{
    if(g.ctx.is_am){
        g.store.am_band=(uint8_t)((g.store.am_band&0xF0u)|AM_BAND(g.ctx.band)); /* keep the step nibble */
        g.store.am_freq_playing=g.ctx.freq; g.store.am_sel_freq=g.ctx.sel_freq;
    } else {
        g.store.fm_freq_playing=g.ctx.freq; g.store.fm_sel_freq=g.ctx.sel_freq;
    }
}

/* ---- Si4732 tuning (FM_TUNE_FREQ 0x20 in 10 kHz units; AM_TUNE_FREQ 0x40 in
 * kHz), wait for the tune to complete, then TUNE_STATUS with INTACK whose VALID
 * bit drives the scan. Both use the root's si_cmd. ---- */
static inline void si_tune_fm(uint16_t f)
{
    uint8_t c[5], r[2], gis=0x14;
    f=(uint16_t)(f*10u);
    c[0]=0x20; c[1]=0; c[2]=(uint8_t)(f>>8); c[3]=(uint8_t)f; c[4]=0;   /* ANTCAP auto */
    g.siValid=false;
    if(!si_cmd(c,5,NULL,0)) return;
    for(uint8_t t=0;t<100u;t++){ if(!si_cmd(&gis,1,r,1)) return; if(r[0]&0x01u) break; A->delay_ms(2); }
    c[0]=0x22; c[1]=0x01;
    if(si_cmd(c,2,r,2)) g.siValid=(r[1]&0x01u)!=0;
}
static inline void si_tune_am(uint16_t f)
{
    uint8_t c[6], r[2], gis=0x14;
    c[0]=0x40; c[1]=0; c[2]=(uint8_t)(f>>8); c[3]=(uint8_t)f; c[4]=0;
    c[5]=(uint8_t)(f>1799u);                                            /* ANTCAP: forced on SW */
    g.siValid=false;
    if(!si_cmd(c,6,NULL,0)) return;
    for(uint8_t t=0;t<100u;t++){ if(!si_cmd(&gis,1,r,1)) return; if(r[0]&0x01u) break; A->delay_ms(2); }
    c[0]=0x42; c[1]=0x01;
    if(si_cmd(c,2,r,2)) g.siValid=(r[1]&0x01u)!=0;
}
/* BK4829 VHF preamp (REG_33): FM via the Si4732 needs it (fm_enter leaves it
 * on); AM clears it and restores on leave. */
static inline void vhf_lna(bool on)
{
    uint16_t r=A->bk_read(0x33);
    if(on){ r|=0x04u; r&=~0x08u; } else r&=~0x04u;
    A->bk_write(0x33,r);
}

/* ---- the active receiver, mode-agnostic ---- */
static inline void radio_tune(void)
{
    if(g.ctx.is_am){ if(g.siOn) si_tune_am(g.ctx.freq); return; }
    g.psMask=0; g.rtAB=0;                                   /* a new station: no RDS yet */
    if(g.store.fm_rx){ if(g.siOn) si_tune_fm(g.ctx.freq); }
    else A->fm_set_freq(g.ctx.freq,0u);
}
static inline void radio_mute(bool m)
{
    if(g.ctx.is_am || g.store.fm_rx){ if(g.siOn) si_mute(m); }
    else A->fm_mute(m);
}
static inline bool radio_locked(void)
{
    if(g.ctx.is_am)    return g.siValid;
    if(g.store.fm_rx)  return g.siValid;
    return A->fm_valid(g.ctx.freq,BR_FM_LO)==0;
}

/* BK1080 <-> Si4732 for the FM page; kept in the store, persisted on exit. */
static inline void swapRx(void)
{
    if(!g.siOk) return;
    if(g.store.fm_rx){ si_power_down(); g.store.fm_rx=0; }
    else {
        A->fm_mute(true);
        if(si_power_up(0)) g.store.fm_rx=1;
        else { si_power_down(); g.siOk=false; }
    }
    if(!g.store.fm_rx) A->fm_mute(false);
    radio_tune();
}
static inline void swapKey(void){ if(g.scanState || g.ctx.is_am) return; swapRx(); }

/* ---- frequency wrap for the manual scan ---- */
static inline uint16_t wrapf(int32_t f){ if(f<g.ctx.lo) return g.ctx.hi; if(f>g.ctx.hi) return g.ctx.lo; return (uint16_t)f; }

/* ---- non-blocking manual scan ---- */
static inline void settle(void){ g.scanTimer=g.siOn?0u:BR_SCAN_SETTLE; }   /* Si4732 tune already waited */
static inline void scanTuneNext(void)
{
    radio_mute(true);
    g.ctx.freq=wrapf((int32_t)g.ctx.freq + (int32_t)g.ctx.step*g.scanState);
    radio_tune(); settle();
}
static inline void stopScan(void)
{
    g.scanState=0;
    radio_tune(); radio_mute(false);
}
static inline void scanStep(void)
{
    if(radio_locked()){
        g.scanState=0;
        g.ctx.sel_freq=g.ctx.freq;
        radio_mute(false); return;
    }
    scanTuneNext();
}
static inline void startManual(int8_t dir)
{
    if(g.scanState){ stopScan(); return; }
    g.scanState=dir; scanTuneNext();
}

/* ---- AM VFO entry in kHz: tune to it once it is in the band and no further
 * digit could keep it there (always so on LW and MW; on SW, 2300-2610 could
 * still become 23000-26100), or on MENU (force). Returns the value typed. ---- */
static __attribute__((noinline, unused)) uint32_t amEntry(bool force)
{
    uint32_t v=0;
    for(uint8_t i=0;i<g.inIdx;i++) v=v*10u+g.inBox[i];
    if(v>=g.ctx.lo && v<=g.ctx.hi && (force || g.inIdx>=5u || v*10u>g.ctx.hi)){
        g.ctx.sel_freq=(uint16_t)v; g.ctx.freq=(uint16_t)v; radio_tune(); g.inIdx=0;
    }
    return v;
}

/* ---- digit entry: MHz (FM VFO), kHz (AM VFO) ---- */
static inline void digit(uint8_t d)
{
    if(g.scanState) return;
    if(g.ctx.is_am){                                            /* AM VFO: kHz */
        if(g.inIdx<5) g.inBox[g.inIdx++]=d;
        if(amEntry(false)>g.ctx.hi || g.inIdx>=5u){ g.inBox[0]=d; g.inIdx=1; }  /* past it: restart */
        return;
    }
    /* FM VFO: 4 digits, with the leading-digit>1 zero-pad trick */
    g.inBox[g.inIdx++]=d;
    if(g.inIdx==1 && g.inBox[0]>1){ g.inBox[1]=g.inBox[0]; g.inBox[0]=0; g.inIdx=2; }
    else if(g.inIdx>3){
        uint16_t f=(uint16_t)(g.inBox[0]*1000+g.inBox[1]*100+g.inBox[2]*10+g.inBox[3]); g.inIdx=0;
        if(f>=g.ctx.lo && f<=g.ctx.hi){ g.ctx.sel_freq=f; g.ctx.freq=f; radio_tune(); }
    }
}

/* ---- MENU: on AM, tune to a typed frequency that is still ambiguous ---- */
static inline void menu(void)
{
    if(g.ctx.is_am && g.inIdx){ amEntry(true); g.inIdx=0; }
}

/* ---- UP/DOWN: tune the VFO ---- */
static inline void upDown(int8_t step)
{
    /* direction change while scanning is routed to the scan leaf, not here */
    g.ctx.sel_freq=wrapf((int32_t)g.ctx.sel_freq + (int32_t)step*g.ctx.step);
    g.ctx.freq=g.ctx.sel_freq; radio_tune();
}
static inline void cycleBand(void)
{
    g.ctx.band=(uint8_t)((g.ctx.band+1u)%g.ctx.nband);
    ctx_limits();
    if(g.ctx.freq<g.ctx.lo||g.ctx.freq>g.ctx.hi){ g.ctx.freq=g.ctx.lo; g.ctx.sel_freq=g.ctx.lo; }
    radio_tune();
}
/* F+key / long-press. BAND / F+1 (AM band only), A/B / F+2 (FM receiver swap
 * or AM step) are routed by the root to the life leaf; STAR is routed to the
 * scan leaf. */
static inline void func(uint8_t key)
{
    if(key==APP_KEY_0) g.running=false;
}

#endif /* BROADCAST_ENGINE_H */
