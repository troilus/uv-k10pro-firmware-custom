/* LBJ RX leaf LEAF_DET: rows 3-5 (车型 / 线路 / 报文类型 + dB) and the status
 * row.  Loaded into the overlay window by the root's draw() right before it is
 * called; it may call the root's helpers and the API, never another leaf
 * (app.ld links the leaves NOCROSSREFS). */
#include "lbj_app.h"
#include "cn_labels.h"

/* Helpers used by this leaf only; see leaf_sum.c for why they are here. */

__attribute__((noinline))
void lbj_draw_rows(char *s)
{
    (void)s;
    const app_api_t *A=g.A;
    const rec_t *rec=g.hist[g.cur];
    const char *b=rec->bcd;
    const bool det=hasdet(rec->addr,rec->len);
    const bool merged=det && (rec->len>=DET_MERGED);
    const uint8_t start=(uint8_t)(merged?(rec->len-DET_NIB):0u);
    const char *d=b+start;
    char *o;

    /* row3: model abbreviation + the 8-char code/number registration, or the
     * firmware's dashes when the report carries no detail block. The 3-digit
     * model code is [4:7] (the 2 ASCII prefix chars are at [0:4]); [4:12] as a
     * whole is the registration. */
    o=str;
    if(det){
        char nb[TY_EN_STRIDE];
        int idx=type_index((uint16_t)digv(d+4u,3u));
        if(idx<0) o=put(o,"--");
        else {
            /* [C5] the English abbreviation only: the GB2312 name table is
             * gone from the assets (a.table("TY_NAME", ...) in gen_assets). */
            A->asset_read((uint16_t)(TY_EN+(uint16_t)idx*TY_EN_STRIDE),nb,TY_EN_STRIDE);
            o=put(o,nb);
        }
        *o++=' ';
        for(uint8_t i=4u;i<12u;i++) *o++=d[i];   /* the 8-char registration */
    } else o=putdash(o,7u);
    *o='\0';
    cn_draw(3,0,S_TYPE);
    A->print_bold(str,32,0,3);

    /* row4: 线路 + the pinyin initial of each GB2312 route character, read
     * from the boundary table in the assets; "-" when the report carries no
     * detail block. All ASCII, so it renders on any firmware. */
    {
        uint16_t bnd[23];
        A->asset_read(INIT_BOUND,bnd,sizeof bnd);
        o=str;
        if(det){
            for(uint8_t m=0;m<4u;m++){
                const uint8_t k=(uint8_t)(14u+4u*m);
                const uint8_t hi=(uint8_t)((nib(d[k])<<4)|nib(d[k+1u]));
                const uint8_t lo=(uint8_t)((nib(d[k+2u])<<4)|nib(d[k+3u]));
                if(!hi||!lo) break;
                *o++=cn_initial(bnd,hi,lo);
            }
        } else *o++='-';
        *o='\0';
        cn_draw(4,0,S_LINE);
        A->print_bold(str,32,0,4);
    }

    /* row5: the report kind where the address used to be, then the strength
     * captured at reception: "合并报文 -87dB". */
    {
        o=str;
        int32_t r=rec->rssi;
        if(r<0){ *o++='-'; r=-r; }
        o=putu(o,(uint32_t)r); o=put(o,"dB"); *o='\0';
        cn_draw(5,0,kind_id(rec));
        A->print_normal(str,43,0,5);
    }

}

void lbj_draw_footer(char *s)
{
    const app_api_t *A=g.A;
    char *o;

    /* There is no language toggle any more (the app is English-only), so no
     * "5EN/ZH" hint, and no live RSSI either: the strength sits on the kind
     * row, captured once at reception. */
#ifdef LBJ_NO_BL
    /* No key-4 backlight hold in this build: the bar carries only the speaker
     * state and the position. */
    o=str; o=put(o,s+T_SPK); o=put(o,s+(g.spk?T_ON:T_OFF));
#else
    o=str; o=put(o,s+T_BL); o=put(o,s+(g.blAlways?T_ON:T_OFF));
    *o++=' '; o=put(o,s+T_SPK); o=put(o,s+(g.spk?T_ON:T_OFF));
#endif
    *o++=' ';
    o=putu(o, g.count ? (uint32_t)g.cur+1u : 0u);
    *o++='/';
    o=putu(o,g.count);
    *o='\0';
    A->print_tiny(str,0,ROWY(6),false,true);
}

/* [C5 route] GB2312 level-1 (0xB0A1..0xD7F9) is sorted by pinyin, so the first
 * letter of a route character is a range lookup in this 23-entry boundary
 * table (Pinyin has no initial for I/U/V, hence 23 letters and not 26). The
 * table itself lives in the assets blob, not in the overlay: asset_read() drops
 * it into a stack buffer, so the 46 B never touch the 4 KiB code budget. */
char cn_initial(const uint16_t *bnd,uint8_t hi,uint8_t lo){
    if(hi<0xB0u||hi>0xD7u)
        return '?';                                   /* level-2 or symbol */
    const uint16_t idx=(uint16_t)((uint16_t)(hi-0xB0u)*94u+(lo-0xA1u));
    uint8_t k=0;
    for(uint8_t i=1u;i<23u;i++){
        if(idx<bnd[i]) break;
        k=i;
    }
    return "ABCDEFGHJKLMNOPQRSTWXYZ"[k];
}

/* n dashes: the rows a report carries no data for (the firmware's putdash) */
char *putdash(char *o,uint8_t n){ while(n--) *o++='-'; return o; }

/* Binary search the sorted u16 model-code asset; returns the index or -1. */
int type_index(uint16_t code){
    int lo=0, hi=(int)TY_COUNT-1;
    while(lo<=hi){
        int mid=(lo+hi)>>1;
        uint16_t c=0;
        g.A->asset_read((uint16_t)(TY_CODE+(uint16_t)mid*2u),&c,2u);
        if(c==code) return mid;
        if(c<code) lo=mid+1; else hi=mid-1;
    }
    return -1;
}
