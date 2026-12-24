/* Raw decoded pages for the RAIL TNC web page.
 *
 * The resident LBJ/TDCS decoders do all the radio work (PA4 sampling, BCH,
 * CRC, history and popup).  This module only carries a copy of each decoded
 * page to the host: one small ring buffer, bytes in, bytes out.  Nothing is
 * parsed here - the browser re-runs the field parser and shows its own
 * tables, so a page that reaches the popup reaches the page too.
 */
#ifndef RX_EVENT_H
#define RX_EVENT_H

#include <stdbool.h>
#include <stdint.h>

#define RX_EVENT_LBJ   1u   /* payload: addr(4) func(1) BCD chars           */
#define RX_EVENT_TDCS  2u   /* payload: the 45-byte A-class frame           */

/* Longest BCD page the resident keeps: LBJ_CWMAX (14) x 5 characters.
 * One record is at most 2 + 5 + 70 = 77 bytes, so a reply carries one. */
#define RX_EVENT_BCD_MAX 70u

/* Bytes one reply body can carry (uart.c MAX_REPLY_SIZE 144 - 4 status). */
#define RX_EVENT_CAP   140u

/* One push frame carries a single record: a long LBJ page is 77 bytes, two
 * TDCS frames (2 x 47) do not fit, so each decoded page goes out on its own. */
#define RX_EVENT_PUSH_CAP 77u

void    RX_EVENT_Lbj(uint32_t addr, uint8_t func, const char *bcd, uint8_t len);
void    RX_EVENT_Tdcs(const uint8_t *frame, uint8_t len);

/* Copy whole queued records into out (up to cap bytes), oldest first.
 * Returns the number of bytes written; a record that does not fit stays
 * queued, so the caller can poll again. */
uint8_t RX_EVENT_Read(uint8_t *out, uint8_t cap);

/* Records dropped because the ring was full, cleared by the read. */
uint8_t RX_EVENT_TakeDrops(void);

/* Weak hook fired on each decoded record (rec = [type][len][payload]). The
 * BLE host layer overrides it to emit an unsolicited 0x0744 frame. */
void RX_EVENT_OnRecord(const uint8_t *rec, uint8_t len);

/* A page was queued since the last call: the push tick may read one record. */
bool    RX_EVENT_ConsumePush(void);
void    RX_EVENT_NotifyPush(void);

/* Copy the oldest record without removing it (0 = nothing / does not fit),
 * and drop `n` bytes after the push actually started. */
uint8_t RX_EVENT_Peek(uint8_t *out, uint8_t cap);
void    RX_EVENT_Skip(uint8_t n);

#endif
