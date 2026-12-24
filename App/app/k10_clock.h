#ifndef APP_K10_CLOCK_H
#define APP_K10_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t year;
    uint8_t  month, day, hour, min, sec;
} k10_tm_t;

void     K10_Clock_Init(void);              /* keep a running RTC, else start LSE */
void     K10_Clock_Tick500ms(void);         /* GPS sync and minute-boundary redraw */
uint32_t K10_Clock_Utc(void);               /* Unix seconds, 0 if no RTC */
bool     K10_Clock_Valid(void);
uint32_t K10_Clock_Local(void);
void     K10_Clock_SetUtc(uint32_t t);
void     K10_Clock_FromHost(uint32_t t);    /* handshake timestamp (Unix seconds) */
void     K10_Clock_Split(uint32_t t, k10_tm_t *tm);

#endif
