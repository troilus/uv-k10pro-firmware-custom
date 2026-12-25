/* LBJ RX leaf LEAF_SUM: rows 0-2 of the summary page (车次 / 速度 / 公里标).
 *
 * Loaded into the overlay window by the root's draw() right before it is
 * called; it may call the root's helpers and the API, never another leaf
 * (app.ld links the leaves NOCROSSREFS). */
#include "lbj_app.h"
#include "cn_labels.h"

/* Formatting helpers used by this leaf only. They live here, not in the root,
 * so the resident part stays inside the 4 KiB overlay minus the leaf window. */

__attribute__((noinline))
void lbj_draw_sum(char *s)
{
    const app_api_t *A=g.A;
    const rec_t *rec=g.hist[g.cur];
    const char *b=rec->bcd;
    const bool det=hasdet(rec->addr,rec->len);
    const bool merged=det && (rec->len>=DET_MERGED);
    const uint8_t start=(uint8_t)(merged?(rec->len-DET_NIB):0u);
    const char *d=b+start;                    /* the 50-char (or shorter) block */
    const char *sb=merged?b:(det?g.sess:b);   /* the short prefix for train/spd */
    /* Train digits, speed and km only exist when a full 15-char short prefix
     * is there - the same gate the firmware's format() uses. */
    const bool have=merged||(det?g.sessValid:(rec->len>=15u));
    char *o;

    if(det) decode_pref(d);                    /* sticky train prefix, [0:4] */

    /* row0: train + direction, then the BCH verdict: nothing when the report
     * arrived clean, '*' when a codeword was repaired, '!' when it could not be
     * repaired at all. [C6] */
    o=str; o=puttrain(o,sb,s,rec->func,have);
    if(rec->flags&RF_ERR) *o++='!';
    else if(rec->cor)     *o++='*';
    *o='\0';
    cn_draw(0,0,S_TRAIN);
    A->print_bold(str,32,0,0);

    /* row1: speed. A speed that was not decoded is a dash, never a fake 0. */
    o=str;
    if(have) o=putspd(o,sb+6u); else *o++='-';
    o=put(o,s+T_KMH); *o='\0';
    cn_draw(1,0,S_SPD);
    A->print_bold(str,32,0,1);

    /* row2: position km, same rule as the speed: a 5-char field that was lost
     * or never sent is a dash (never a fake 0000.0), while the blanks a
     * transmitter leaves in the unused thousands are zeros (bcdpad). */
    o=str;
    if(have && bcdpad(sb+10u,5u)) o=putkm(o,sb+10u); else *o++='-';
    *o='\0';
    cn_draw(2,0,S_KM);
    A->print_bold(str,41,0,2);
}

/* 3 chars -> decimal, or a dash when the field was not decoded at all. */
char *putspd(char *o,const char *p){
    if(!bcdpad(p,3u)){ *o++='-'; return o; }
    return putu(o,digv(p,3u));
}
/* 5 BCD chars -> DDDD.D (blank / non-digit -> 0) */
char *putkm(char *o,const char *p){
    for(uint8_t i=0;i<4u;i++){ char c=p[i]; *o++=(c>='0'&&c<='9')?c:'0'; }
    *o++='.';
    char c=p[4]; *o++=(c>='0'&&c<='9')?c:'0';
    return o;
}

/* The detail block's [0:4] holds 2 ASCII train-prefix chars (e.g. "K "), each
 * as 2 BCD nibbles - exactly how the route field is packed. Decode them into
 * the sticky g.pref, printable bytes only, non-printables (and the usual blank
 * pad) dropped, so "K " becomes "K". Sticky like LBJ_Console's lbjClass: a
 * short report has no detail block, yet still shows the last prefix seen. */
void decode_pref(const char *d){
    /* The overlay has no room for the resident decoder's '?'-skipping packed
     * version; keep the compact one.  A lost word simply drops that prefix
     * character, it never turns into a wrong one. */
    for(uint8_t i=0;i<2u;i++){
        uint8_t v=(uint8_t)((nib(d[i*2u])<<4)|nib(d[i*2u+1u]));
        g.pref[i]=(v>0x20u&&v<0x7Fu)?(char)v:0;   /* drop NUL/space and controls */
    }
    g.pref[2]='\0';
}
/* Append "<train> <dir>" from the short block sb (6 chars); used by both the
 * short and the 1234002 layouts. The sticky train prefix (K/T/D/C...) decoded
 * from the last detail block goes in front, as LBJ_Console's fullTrainNumber. */
char *puttrain(char *o,const char *sb,const char *s,uint8_t func,bool have){
    if(g.pref[0]) *o++=g.pref[0];
    if(g.pref[1]) *o++=g.pref[1];
    if(!have){ *o++='-'; *o++='-'; }
    else for(uint8_t i=0;i<6u;i++) if(sb[i]!=' ') *o++=sb[i];
    *o++=' ';
    return put(o,(func==1u)?s+T_DN:((func==3u)?s+T_UP:s+T_UNK));
}
