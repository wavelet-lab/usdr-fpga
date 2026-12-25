/* Types and functions shared by all filter tables that firc.py --c-lib generates.
 *
 * A generated pair BASE.h / BASE.c holds only data: the tables of one RTL build and one grade
 * selection. Compile this file's firc_generic.c once, with any number of generated pairs.
 */
#ifndef FIRC_GENERIC_H
#define FIRC_GENERIC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* How a filter stands against the default requirements: DC gain 1, passband flat over
 * +-0.4 of the low sample rate, at least 90.7 dB from 0.6 of the low rate up. */
enum firc_grade {
    FIRC_GRADE_STD  = 0,   /* meets them */
    FIRC_GRADE_REJ  = 1,   /* keeps the rejection, gives up passband flatness */
    FIRC_GRADE_FLAT = 2    /* keeps the passband flat, gives up rejection */
};

struct firc_filter {
    uint16_t ratio;        /* decimation or interpolation ratio, 1 for the bypass */
    uint16_t clk_ratio;    /* tile clock / input sample rate the program is compiled for */
    uint8_t grade;         /* enum firc_grade */
    uint8_t tiles;         /* DSP tiles the program uses */
    uint16_t size;         /* bytes in data */
    const uint8_t *data;   /* RLE-compressed configuration stream */
    const char *name;      /* configuration name in the filter data file */
};

/* Entry for a ratio in a table of n entries sorted by ratio, NULL if the ratio is not there. */
const struct firc_filter *firc_find(const struct firc_filter *tab, size_t n, unsigned ratio);

/* Decode the configuration stream of a filter into out: the bytes to shift into the filter,
 * first byte first. Returns the number of bytes written, or -1 if out_size is too small or
 * the data is damaged. For an entry of a generated table the result is that table's
 * *_STREAM_SIZE.
 *
 * Format of data, a sequence of blocks:
 *     0x80 | n, b0 .. b(n-1)    n literal bytes,      n = 1 .. 127
 *     n, b                      byte b, n + 1 times,  n = 0 .. 127
 */
int firc_decode(const struct firc_filter *f, uint8_t *out, size_t out_size);

#ifdef __cplusplus
}
#endif

#endif
