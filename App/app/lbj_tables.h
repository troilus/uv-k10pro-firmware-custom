/* External-flash LBJ tables: train categories and locomotive models.
 *
 * Written by the web page "刷写字库" (train-types.bin at 0x1B0000,
 * loco-models.bin at 0x1B1000).  See _offline/build_tables.py in the web
 * repository for the binary layout.  Only the external-font builds carry this
 * module; the embedded-font builds keep their in-image tables.
 */
#ifndef APP_LBJ_TABLES_H
#define APP_LBJ_TABLES_H

#include <stdbool.h>
#include <stdint.h>

#define LBJ_TRAIN_TABLE_BASE 0x1B0000u
#define LBJ_MODEL_TABLE_BASE 0x1B1000u

/* Read the ASCII model name for LBJ/TDCS model code c into out.  Returns
 * false when the external table is missing/invalid or the code is unknown. */
bool LBJ_TypeNameRead(uint16_t c, char *out, uint8_t cap);

/* Look up the Chinese train category for prefix + number.  prefix may be the
 * 2-char LBJ prefix or the TDCS 4-char class field; train_no is the numeric
 * train number.  Returns false when the table is missing/invalid or there is
 * no matching rule. */
bool LBJ_TrainTypeRead(const char *prefix, uint32_t train_no,
                       char *out, uint8_t cap);

#endif /* APP_LBJ_TABLES_H */
