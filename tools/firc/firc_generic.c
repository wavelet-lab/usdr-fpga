/* Functions shared by all filter tables that firc.py --c-lib generates; see firc_generic.h. */
#include "firc_generic.h"

const struct firc_filter *firc_find(const struct firc_filter *tab, size_t n, unsigned ratio)
{
    size_t lo = 0, hi = n;

    if (!tab)
        return NULL;
    while (lo < hi) {
        size_t mid = lo + (hi - lo) / 2;

        if (tab[mid].ratio == ratio)
            return &tab[mid];
        if (tab[mid].ratio < ratio)
            lo = mid + 1;
        else
            hi = mid;
    }
    return NULL;
}

int firc_decode(const struct firc_filter *f, uint8_t *out, size_t out_size)
{
    size_t i = 0, o = 0;

    if (!f || !f->data || !out)
        return -1;
    while (i < f->size) {
        uint8_t cmd = f->data[i++];
        size_t n = cmd & 0x7f;

        if (cmd & 0x80) {                 /* n literal bytes */
            if (n == 0 || n > f->size - i || n > out_size - o)
                return -1;
            while (n--)
                out[o++] = f->data[i++];
        } else {                          /* one byte n + 1 times */
            if (i >= f->size || n + 1 > out_size - o)
                return -1;
            for (n++; n; n--)
                out[o++] = f->data[i];
            i++;
        }
    }
    return (int)o;
}
