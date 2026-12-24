#include "rx_event.h"

/* 160 bytes hold a whole short+detail pair (2 x 77) with a little slack: a
 * burst produces at most a couple of records and the host polls 5 times a
 * second.  Fusion's RAM is the tight constraint here, so the size is the two
 * records plus one byte of headroom; a record that does not fit is dropped
 * and counted (RX_EVENT_TakeDrops). */
#define RX_EV_BUF   160u

static uint8_t  s_buf[RX_EV_BUF];
static uint16_t s_head;
static uint16_t s_tail;
static uint16_t s_count;
static uint8_t  s_drops;
static volatile bool s_pushPending;

static uint16_t ev_free(void)
{
    return (uint16_t)(RX_EV_BUF - 1u - s_count);
}

static void ev_put(uint8_t v)
{
    s_buf[s_head] = v;
    if (++s_head >= RX_EV_BUF)
        s_head = 0;
    s_count++;
}

static void ev_drop(void)
{
    if (s_drops != 0xFFu)
        s_drops++;
}

/* Weak hook: the BLE host layer emits an unsolicited 0x0744 frame with this
 * exact record, so the phone app receives pages as they decode. A firmware
 * without BLE leaves it unresolved. */
__attribute__((weak)) void RX_EVENT_OnRecord(const uint8_t *rec, uint8_t len);

void RX_EVENT_Lbj(uint32_t addr, uint8_t func, const char *bcd, uint8_t len)
{
    if (len > RX_EVENT_BCD_MAX)
        len = (uint8_t)RX_EVENT_BCD_MAX;

    const uint8_t plen = (uint8_t)(5u + len);
    if (ev_free() < (uint16_t)(2u + plen)) {
        ev_drop();
        return;
    }

    uint8_t rec[2u + RX_EVENT_BCD_MAX + 5u];
    rec[0] = RX_EVENT_LBJ;
    rec[1] = plen;
    rec[2] = (uint8_t)(addr & 0xFFu);
    rec[3] = (uint8_t)((addr >> 8) & 0xFFu);
    rec[4] = (uint8_t)((addr >> 16) & 0xFFu);
    rec[5] = (uint8_t)((addr >> 24) & 0xFFu);
    rec[6] = func;
    for (uint8_t i = 0; i < len; i++)
        rec[7u + i] = (uint8_t)bcd[i];

    for (uint8_t i = 0; i < (uint8_t)(2u + plen); i++)
        ev_put(rec[i]);

    s_pushPending = true;
    if (RX_EVENT_OnRecord)
        RX_EVENT_OnRecord(rec, (uint8_t)(2u + plen));
}

void RX_EVENT_Tdcs(const uint8_t *frame, uint8_t len)
{
    if (len > RX_EVENT_CAP)
        len = (uint8_t)RX_EVENT_CAP;
    if (ev_free() < (uint16_t)(2u + len)) {
        ev_drop();
        return;
    }

    uint8_t rec[2u + RX_EVENT_CAP];
    rec[0] = RX_EVENT_TDCS;
    rec[1] = len;
    for (uint8_t i = 0; i < len; i++)
        rec[2u + i] = frame[i];

    for (uint8_t i = 0; i < (uint8_t)(2u + len); i++)
        ev_put(rec[i]);

    s_pushPending = true;
    if (RX_EVENT_OnRecord)
        RX_EVENT_OnRecord(rec, (uint8_t)(2u + len));
}

uint8_t RX_EVENT_Read(uint8_t *out, uint8_t cap)
{
    uint8_t n = 0;

    while (s_count >= 2u) {
        const uint8_t plen = s_buf[(uint16_t)((s_tail + 1u) % RX_EV_BUF)];
        const uint16_t total = (uint16_t)(2u + plen);

        if (s_count < total)
            break;                      /* partial record: never happens */
        if ((uint16_t)(n + total) > cap)
            break;                      /* next poll takes it */

        for (uint16_t i = 0; i < total; i++) {
            out[n++] = s_buf[s_tail];
            if (++s_tail >= RX_EV_BUF)
                s_tail = 0;
            s_count--;
        }
    }

    return n;
}

uint8_t RX_EVENT_TakeDrops(void)
{
    const uint8_t d = s_drops;
    s_drops = 0;
    return d;
}

bool RX_EVENT_ConsumePush(void)
{
    const bool pending = s_pushPending;
    s_pushPending = false;
    return pending;
}

void RX_EVENT_NotifyPush(void)
{
    s_pushPending = true;
}

uint8_t RX_EVENT_Peek(uint8_t *out, uint8_t cap)
{
    if (s_count < 2u)
        return 0;

    const uint8_t  plen  = s_buf[(uint16_t)((s_tail + 1u) % RX_EV_BUF)];
    const uint16_t total = (uint16_t)(2u + plen);
    if (total > cap || s_count < total)
        return 0;

    for (uint16_t i = 0; i < total; i++)
        out[i] = s_buf[(uint16_t)((s_tail + i) % RX_EV_BUF)];
    return (uint8_t)total;
}

void RX_EVENT_Skip(uint8_t n)
{
    while (n-- && s_count)
    {
        s_tail++;
        if (s_tail >= RX_EV_BUF)
            s_tail = 0;
        s_count--;
    }
}
