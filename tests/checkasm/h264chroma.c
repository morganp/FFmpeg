/*
 * Copyright (c) Lynne
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with FFmpeg; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 */

#include <string.h>
#include <stdint.h>
#include "checkasm.h"
#include "libavcodec/h264chroma.h"
#include "libavutil/common.h"
#include "libavutil/intreadwrite.h"
#include "libavutil/mem_internal.h"

#define SIZEOF_PIXEL ((bit_depth + 7) / 8)

#define BUF_SIZE (16 * 18 * 2)

/* mode 0: random pixels, 1: only 0 and the maximum, 2: only the maximum */
static void fill_pixels(uint8_t *buf, int bit_depth, int mode)
{
    unsigned mask = (1 << bit_depth) - 1;

    for (int i = 0; i < BUF_SIZE / SIZEOF_PIXEL; i++) {
        unsigned v = mode == 2 ? mask : mode ? (rnd() & 1) * mask : rnd() & mask;
        if (bit_depth == 8)
            buf[i] = v;
        else
            AV_WN16A(&buf[2 * i], v);
    }
}

static void check_chroma_mc(void)
{
    H264ChromaContext h;
    DECLARE_ALIGNED_4(uint8_t, src) [BUF_SIZE];
    DECLARE_ALIGNED_16(uint8_t, dst0)[BUF_SIZE];
    DECLARE_ALIGNED_16(uint8_t, dst1)[BUF_SIZE];

    declare_func(void, uint8_t *dst, const uint8_t *src,
                 ptrdiff_t stride, int h, int x, int y);

    for (int bit_depth = 8; bit_depth <= 10; bit_depth++) {
        ff_h264chroma_init(&h, bit_depth);
        for (int size = 0; size < 3; size++) {
            int block_size = 8 >> size;

#define CHECK_CHROMA_MC(name)                                                                             \
            do {                                                                                          \
                if (check_func(h.name## _pixels_tab[size], #name "_mc%d_%d", 1 << (3-size), bit_depth)) { \
                    for (int i = 0; i < 3 * 64; i++) {                                                    \
                        int x = i & 7, y = (i >> 3) & 7;                                                  \
                        /* chroma blocks are half, once or twice as high as wide */                       \
                        int shift  = rnd() % 3;                                                           \
                        int height = FFMAX(block_size * 2 >> shift, 2);                                   \
                        fill_pixels(src,  bit_depth, i >> 6);                                             \
                        fill_pixels(dst0, bit_depth, i >> 6 & rnd());                                     \
                        memcpy(dst1, dst0, BUF_SIZE);                                                     \
                        call_ref(dst0, src, 16 * SIZEOF_PIXEL, height, x, y);                             \
                        call_new(dst1, src, 16 * SIZEOF_PIXEL, height, x, y);                             \
                        if (memcmp(dst0, dst1, BUF_SIZE)) {                                               \
                            fprintf(stderr, #name "_%d: h:%i, x:%i, y:%i\n", bit_depth, height, x, y);    \
                            fail();                                                                       \
                            break;                                                                        \
                        }                                                                                 \
                    }                                                                                     \
                    for (int x = 0; x < 2; x++)                                                           \
                        for (int y = 0; y < 2; y++)                                                       \
                            bench_new(dst1, src, 16 * SIZEOF_PIXEL, block_size, x, y);                    \
                }                                                                                         \
            } while (0)

            CHECK_CHROMA_MC(put_h264_chroma);
            CHECK_CHROMA_MC(avg_h264_chroma);
        }
    }
}

void checkasm_check_h264chroma(void)
{
    check_chroma_mc();
    report("chroma_mc");
}
