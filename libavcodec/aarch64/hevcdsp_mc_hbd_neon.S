/* -*-arm64-*-
 * vim: syntax=arm64asm
 *
 * HEVC motion compensation for 10 and 12 bit samples
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include "libavutil/aarch64/asm.S"

#define MAX_PB_SIZE 64

/*
 * Every function handles all block widths. A block is processed in columns of
 * 8 samples, then one column of 4 and one of 2 if the width needs them. The
 * vertical filters keep their input rows in a rolling register window, so the
 * two dimensional filters need no intermediate buffer.
 *
 * The filter sums of 12 bit samples and of 14 bit intermediates need 32 bits.
 * For 10 bit samples the first filter pass runs in 16 bits instead: all
 * filters sum to 64, so 64 times the centre sample, or 32 times each of the two
 * centre samples for the symmetric filters, can be taken out of the sum. What
 * remains is at most 28 * 1023 in magnitude. The part taken out is a multiple
 * of 4, so it can be added back, scaled, after the shift by 2:
 *   sum >> 2 == (residual >> 2) + 16 * centre
 *
 * The height must be even, which holds for every HEVC prediction block.
 *
 * Registers, after the prologue has normalised the arguments:
 *   x0  dst           x1  dst stride
 *   x2  src           x3  src stride
 *   x4  src2 (bi)     x13 src2 stride
 *   w5  height        w8  remaining width
 *   x9, x10, x11, w12 dst, src, src2 and height within one column
 *   v0  horizontal filter         v1  vertical filter
 *   v2-v6, v7                     temporaries, src2 row
 *   v16-v23                       window of input rows
 *   v24 wx (uni_w) or wx1 (bi_w)  v25 wx0
 *   v28, v29                      centre sample factors of the 16 bit filters
 *   v26 offset, v27 shift         v30 zero, v31 maximum sample value
 */

const qpel_filters_hbd, align=4
        .short  0,  0,   0,  0,  0,   0,  0,  0
        .short -1,  4, -10, 58, 17,  -5,  1,  0
        .short -1,  4, -11, 40, 40, -11,  4, -1
        .short  0,  1,  -5, 17, 58, -10,  4, -1
endconst

const epel_filters_hbd, align=4
        .short  0,  0,  0,  0
        .short -2, 58, 10, -2
        .short -4, 54, 16, -2
        .short -6, 46, 28, -4
        .short -4, 36, 36, -4
        .short -4, 28, 46, -6
        .short -2, 16, 54, -4
        .short -2, 10, 58, -2
endconst

// Filters without the centre part, then the factors for the two centre samples
const qpel_filters_residual, align=4
        .short  0,  0,   0,  0,  0,   0,  0,  0,  0,  0, 0, 0, 0, 0, 0, 0
        .short -1,  4, -10, -6, 17,  -5,  1,  0, 16,  0, 0, 0, 0, 0, 0, 0
        .short -1,  4, -11,  8,  8, -11,  4, -1,  8,  8, 0, 0, 0, 0, 0, 0
        .short  0,  1,  -5, 17, -6, -10,  4, -1,  0, 16, 0, 0, 0, 0, 0, 0
endconst

const epel_filters_residual, align=4
        .short  0,   0,   0,  0,  0,  0, 0, 0
        .short -2,  -6,  10, -2, 16,  0, 0, 0
        .short -4, -10,  16, -2, 16,  0, 0, 0
        .short -6, -18,  28, -4, 16,  0, 0, 0
        .short -4,   4,   4, -4,  8,  8, 0, 0
        .short -4,  28, -18, -6,  0, 16, 0, 0
        .short -2,  16, -10, -4,  0, 16, 0, 0
        .short -2,  10,  -6, -2,  0, 16, 0, 0
endconst

// Load the filter for the first pass, which reads samples
.macro load_filter_first tap, bd, reg, idx
.if \bd == 10
.if \tap == 8
        movrel          x14, qpel_filters_residual
        add             x14, x14, \idx, lsl #5
        ld1             {\reg\().8h}, [x14], #16
.else
        movrel          x14, epel_filters_residual
        add             x14, x14, \idx, lsl #4
        ld1             {\reg\().4h}, [x14], #8
.endif
        ld2r            {v28.8h, v29.8h}, [x14]
.else
        load_filter     \tap, \reg, \idx
.endif
.endm

// Load the filter with index \idx into \reg, clobbers x14
.macro load_filter tap, reg, idx
.if \tap == 8
        movrel          x14, qpel_filters_hbd
        add             x14, x14, \idx, lsl #4
        ld1             {\reg\().8h}, [x14]
.else
        movrel          x14, epel_filters_hbd
        add             x14, x14, \idx, lsl #3
        ld1             {\reg\().4h}, [x14]
.endif
.endm

// Load or store \w samples of 16 bits, with post increment by \stride
.macro load_px w, reg, ptr, stride
.if \w == 8
        ld1             {\reg\().8h}, [\ptr], \stride
.elseif \w == 4
        ld1             {\reg\().4h}, [\ptr], \stride
.else
        ld1             {\reg\().s}[0], [\ptr], \stride
.endif
.endm

.macro store_px w, reg, ptr, stride
.if \w == 8
        st1             {\reg\().8h}, [\ptr], \stride
.elseif \w == 4
        st1             {\reg\().4h}, [\ptr], \stride
.else
        st1             {\reg\().s}[0], [\ptr], \stride
.endif
.endm

.macro mul_first w, src, coef
        smull           v5.4s, \src\().4h, \coef
.if \w == 8
        smull2          v6.4s, \src\().8h, \coef
.endif
.endm

.macro mul_acc w, src, coef
        smlal           v5.4s, \src\().4h, \coef
.if \w == 8
        smlal2          v6.4s, \src\().8h, \coef
.endif
.endm

// 32 bit horizontal filter sums of the row at x10 into v5 (and v6)
.macro sum_h w, tap
.if \tap == 8
.if \w == 8
        ldp             q2, q3, [x10]
.else
        ldr             q2, [x10]
        ldr             d3, [x10, #16]
.endif
.elseif \w == 8
        ldr             q2, [x10]
        ldr             d3, [x10, #16]
.else
        ldr             q2, [x10]
.endif
        add             x10, x10, x3
        mul_first       \w, v2, v0.h[0]
        ext             v4.16b, v2.16b, v3.16b, #2
        mul_acc         \w, v4, v0.h[1]
        ext             v4.16b, v2.16b, v3.16b, #4
        mul_acc         \w, v4, v0.h[2]
        ext             v4.16b, v2.16b, v3.16b, #6
        mul_acc         \w, v4, v0.h[3]
.if \tap == 8
        ext             v4.16b, v2.16b, v3.16b, #8
        mul_acc         \w, v4, v0.h[4]
        ext             v4.16b, v2.16b, v3.16b, #10
        mul_acc         \w, v4, v0.h[5]
        ext             v4.16b, v2.16b, v3.16b, #12
        mul_acc         \w, v4, v0.h[6]
        ext             v4.16b, v2.16b, v3.16b, #14
        mul_acc         \w, v4, v0.h[7]
.endif
.endm

// Horizontal filter of the row at x10 in 16 bits, 14 bit samples into v5
.macro filter16_h w, tap
.if \tap == 8 && \w == 8
        ldp             q2, q3, [x10]
.else
        ldr             q2, [x10]
.if \tap == 8 || \w == 8
        ldr             d3, [x10, #16]
.endif
.endif
        add             x10, x10, x3
        mul             v5.8h, v2.8h, v0.h[0]
.if \tap == 8
        ext             v4.16b, v2.16b, v3.16b, #2
        mla             v5.8h, v4.8h, v0.h[1]
        ext             v4.16b, v2.16b, v3.16b, #4
        mla             v5.8h, v4.8h, v0.h[2]
        ext             v6.16b, v2.16b, v3.16b, #6
        mla             v5.8h, v6.8h, v0.h[3]
        ext             v7.16b, v2.16b, v3.16b, #8
        mla             v5.8h, v7.8h, v0.h[4]
        ext             v4.16b, v2.16b, v3.16b, #10
        mla             v5.8h, v4.8h, v0.h[5]
        ext             v4.16b, v2.16b, v3.16b, #12
        mla             v5.8h, v4.8h, v0.h[6]
        ext             v4.16b, v2.16b, v3.16b, #14
        mla             v5.8h, v4.8h, v0.h[7]
.else
        ext             v6.16b, v2.16b, v3.16b, #2
        mla             v5.8h, v6.8h, v0.h[1]
        ext             v7.16b, v2.16b, v3.16b, #4
        mla             v5.8h, v7.8h, v0.h[2]
        ext             v4.16b, v2.16b, v3.16b, #6
        mla             v5.8h, v4.8h, v0.h[3]
.endif
        sshr            v5.8h, v5.8h, #2
        mla             v5.8h, v6.8h, v28.8h
        mla             v5.8h, v7.8h, v29.8h
.endm

// Vertical filter of the given rows in 16 bits, 14 bit samples into v5
.macro filter16_v s0, s1, s2, s3, s4, s5, s6, s7
        mul             v5.8h, \s0\().8h, v1.h[0]
        mla             v5.8h, \s1\().8h, v1.h[1]
        mla             v5.8h, \s2\().8h, v1.h[2]
        mla             v5.8h, \s3\().8h, v1.h[3]
.ifnb \s4
        mla             v5.8h, \s4\().8h, v1.h[4]
        mla             v5.8h, \s5\().8h, v1.h[5]
        mla             v5.8h, \s6\().8h, v1.h[6]
        mla             v5.8h, \s7\().8h, v1.h[7]
        sshr            v5.8h, v5.8h, #2
        mla             v5.8h, \s3\().8h, v28.8h
        mla             v5.8h, \s4\().8h, v29.8h
.else
        sshr            v5.8h, v5.8h, #2
        mla             v5.8h, \s1\().8h, v28.8h
        mla             v5.8h, \s2\().8h, v29.8h
.endif
.endm

// 32 bit vertical filter sums of the given rows into v5 (and v6)
.macro sum_v w, s0, s1, s2, s3, s4, s5, s6, s7
        mul_first       \w, \s0, v1.h[0]
        mul_acc         \w, \s1, v1.h[1]
        mul_acc         \w, \s2, v1.h[2]
        mul_acc         \w, \s3, v1.h[3]
.ifnb \s4
        mul_acc         \w, \s4, v1.h[4]
        mul_acc         \w, \s5, v1.h[5]
        mul_acc         \w, \s6, v1.h[6]
        mul_acc         \w, \s7, v1.h[7]
.endif
.endm

.macro narrow w, dst, shift
        shrn            \dst\().4h, v5.4s, #\shift
.if \w == 8
        shrn2           \dst\().8h, v6.4s, #\shift
.endif
.endm

// Fetch the next input row of a vertical filter
.macro next_row w, dir, tap, bd, reg
.ifc \dir, hv
.if \bd == 10
        filter16_h      \w, \tap
        mov             \reg\().16b, v5.16b
.else
        sum_h           \w, \tap
        narrow          \w, \reg, (\bd-8)
.endif
.else
        load_px         \w, \reg, x10, x3
.endif
.endm

// Weight the 14 bit samples in v5, and for bi_w src2 in v7, and store
.macro weight_store w, type
        mov             v2.16b, v26.16b
        smlal           v2.4s, v5.4h, v24.4h
.if \w == 8
        mov             v3.16b, v26.16b
        smlal2          v3.4s, v5.8h, v24.8h
.endif
.ifc \type, bi_w
        smlal           v2.4s, v7.4h, v25.4h
.if \w == 8
        smlal2          v3.4s, v7.8h, v25.8h
.endif
.endif
        sshl            v2.4s, v2.4s, v27.4s
.if \w == 8
        sshl            v3.4s, v3.4s, v27.4s
.endif
        sqxtun          v2.4h, v2.4s
.if \w == 8
        sqxtun2         v2.8h, v3.4s
.endif
        umin            v2.8h, v2.8h, v31.8h
        store_px        \w, v2, x9, x1
.endm

// Finish one row from the 32 bit filter sums in v5 (and v6).
// \shift is the shift that takes the sums to 14 bit samples. Rounding shifts
// that follow a truncating one are merged with it, which gives the same result.
.macro finish_row w, type, shift, bd
.ifc \type, put
        narrow          \w, v5, \shift
        store_px        \w, v5, x9, x1
.endif
.ifc \type, uni
        sqrshrun        v5.4h, v5.4s, #(\shift + 14 - \bd)
.if \w == 8
        sqrshrun2       v5.8h, v6.4s, #(\shift + 14 - \bd)
.endif
        umin            v5.8h, v5.8h, v31.8h
        store_px        \w, v5, x9, x1
.endif
.ifc \type, bi
        load_px         \w, v7, x11, x13
        sshll           v2.4s, v7.4h, #\shift
        add             v5.4s, v5.4s, v2.4s
.if \w == 8
        sshll2          v3.4s, v7.8h, #\shift
        add             v6.4s, v6.4s, v3.4s
.endif
        sqrshrun        v5.4h, v5.4s, #(\shift + 15 - \bd)
.if \w == 8
        sqrshrun2       v5.8h, v6.4s, #(\shift + 15 - \bd)
.endif
        umin            v5.8h, v5.8h, v31.8h
        store_px        \w, v5, x9, x1
.endif
.ifc \type, uni_w
        narrow          \w, v5, \shift
        weight_store    \w, \type
.endif
.ifc \type, bi_w
        load_px         \w, v7, x11, x13
        narrow          \w, v5, \shift
        weight_store    \w, \type
.endif
.endm

// Finish one row from 14 bit samples in v5
.macro finish_row16 w, type, bd
.ifc \type, put
        store_px        \w, v5, x9, x1
.endif
.ifc \type, uni
        srshr           v5.8h, v5.8h, #(14 - \bd)
        smax            v5.8h, v5.8h, v30.8h
        smin            v5.8h, v5.8h, v31.8h
        store_px        \w, v5, x9, x1
.endif
.ifc \type, bi
        load_px         \w, v7, x11, x13
        // A saturated sum is out of the sample range, so it still clips right
        sqadd           v5.8h, v5.8h, v7.8h
        srshr           v5.8h, v5.8h, #(15 - \bd)
        smax            v5.8h, v5.8h, v30.8h
        smin            v5.8h, v5.8h, v31.8h
        store_px        \w, v5, x9, x1
.endif
.ifc \type, uni_w
        weight_store    \w, \type
.endif
.ifc \type, bi_w
        load_px         \w, v7, x11, x13
        weight_store    \w, \type
.endif
.endm

.macro h_row w, type, tap, bd
.if \bd == 10
        filter16_h      \w, \tap
        finish_row16    \w, \type, \bd
.else
        sum_h           \w, \tap
        finish_row      \w, \type, (\bd-8), \bd
.endif
.endm

// Apply a two operand instruction to v16-v19, with the same second operand
.macro op_x4 op, arg
        \op             v16.8h, v16.8h, \arg
        \op             v17.8h, v17.8h, \arg
        \op             v18.8h, v18.8h, \arg
        \op             v19.8h, v19.8h, \arg
.endm

// 32 samples per row without a filter, for the types put and bi
.macro pel_row32 type, bd
        ld1             {v16.8h, v17.8h, v18.8h, v19.8h}, [x10], x3
.ifc \type, put
        op_x4           shl, #(14-\bd)
.else
        ld1             {v4.8h, v5.8h, v6.8h, v7.8h}, [x11], x13
        sshr            v4.8h, v4.8h, #(14 - \bd)
        sshr            v5.8h, v5.8h, #(14 - \bd)
        sshr            v6.8h, v6.8h, #(14 - \bd)
        sshr            v7.8h, v7.8h, #(14 - \bd)
        srhadd          v16.8h, v16.8h, v4.8h
        srhadd          v17.8h, v17.8h, v5.8h
        srhadd          v18.8h, v18.8h, v6.8h
        srhadd          v19.8h, v19.8h, v7.8h
        op_x4           smax, v30.8h
        op_x4           smin, v31.8h
.endif
        st1             {v16.8h, v17.8h, v18.8h, v19.8h}, [x9], x1
.endm

// One unfiltered row
.macro pel_row w, type, bd
        load_px         \w, v5, x10, x3
.ifc \type, bi
        // ((s << n) + s2 + (1 << n)) >> (n + 1) == (s + (s2 >> n) + 1) >> 1
        load_px         \w, v7, x11, x13
        sshr            v7.8h, v7.8h, #(14 - \bd)
        srhadd          v5.8h, v5.8h, v7.8h
        smax            v5.8h, v5.8h, v30.8h
        smin            v5.8h, v5.8h, v31.8h
        store_px        \w, v5, x9, x1
.else
        shl             v5.8h, v5.8h, #(14 - \bd)
.ifc \type, put
        store_px        \w, v5, x9, x1
.else
.ifc \type, bi_w
        load_px         \w, v7, x11, x13
.endif
        weight_store    \w, \type
.endif
.endif
.endm

.macro v_row w, type, dir, tap, bd, shift, s0, s1, s2, s3, s4, s5, s6, s7
.if \tap == 8
        next_row        \w, \dir, \tap, \bd, \s7
.else
        next_row        \w, \dir, \tap, \bd, \s3
.endif
.if \bd == 10 && \shift != 6
        filter16_v      \s0, \s1, \s2, \s3, \s4, \s5, \s6, \s7
        finish_row16    \w, \type, \bd
.else
        sum_v           \w, \s0, \s1, \s2, \s3, \s4, \s5, \s6, \s7
        finish_row      \w, \type, \shift, \bd
.endif
.endm

.macro v_column w, type, dir, tap, bd, shift
.if \tap == 8
.irp reg, v16, v17, v18, v19, v20, v21, v22
        next_row        \w, \dir, \tap, \bd, \reg
.endr
2:
        v_row           \w, \type, \dir, \tap, \bd, \shift, v16, v17, v18, v19, v20, v21, v22, v23
        subs            w12, w12, #2
        v_row           \w, \type, \dir, \tap, \bd, \shift, v17, v18, v19, v20, v21, v22, v23, v16
        b.eq            3f
        v_row           \w, \type, \dir, \tap, \bd, \shift, v18, v19, v20, v21, v22, v23, v16, v17
        subs            w12, w12, #2
        v_row           \w, \type, \dir, \tap, \bd, \shift, v19, v20, v21, v22, v23, v16, v17, v18
        b.eq            3f
        v_row           \w, \type, \dir, \tap, \bd, \shift, v20, v21, v22, v23, v16, v17, v18, v19
        subs            w12, w12, #2
        v_row           \w, \type, \dir, \tap, \bd, \shift, v21, v22, v23, v16, v17, v18, v19, v20
        b.eq            3f
        v_row           \w, \type, \dir, \tap, \bd, \shift, v22, v23, v16, v17, v18, v19, v20, v21
        subs            w12, w12, #2
        v_row           \w, \type, \dir, \tap, \bd, \shift, v23, v16, v17, v18, v19, v20, v21, v22
        b.ne            2b
.else
.irp reg, v16, v17, v18
        next_row        \w, \dir, \tap, \bd, \reg
.endr
2:
        v_row           \w, \type, \dir, \tap, \bd, \shift, v16, v17, v18, v19
        subs            w12, w12, #2
        v_row           \w, \type, \dir, \tap, \bd, \shift, v17, v18, v19, v16
        b.eq            3f
        v_row           \w, \type, \dir, \tap, \bd, \shift, v18, v19, v16, v17
        subs            w12, w12, #2
        v_row           \w, \type, \dir, \tap, \bd, \shift, v19, v16, v17, v18
        b.ne            2b
.endif
3:
.endm

.macro column w, type, dir, tap, bd
        mov             x9,  x0
        mov             x10, x2
        mov             x11, x4
        mov             w12, w5
.ifc \dir, pel
2:
        pel_row         \w, \type, \bd
        subs            w12, w12, #2
        pel_row         \w, \type, \bd
        b.ne            2b
.endif
.ifc \dir, h
2:
        h_row           \w, \type, \tap, \bd
        subs            w12, w12, #2
        h_row           \w, \type, \tap, \bd
        b.ne            2b
.endif
.ifc \dir, v
        v_column        \w, \type, \dir, \tap, \bd, (\bd-8)
.endif
.ifc \dir, hv
        v_column        \w, \type, \dir, \tap, \bd, 6
.endif
.endm

// Move the arguments to their common registers and load the constants.
// Leaves mx in x6 and my in x7.
.macro prologue type, bd
.ifc \type, put
        // dst, src, srcstride, height, mx, my, width
        mov             w8, w6
        mov             x7, x5
        mov             x6, x4
        mov             w5, w3
        mov             x3, x2
        mov             x2, x1
        mov             x1, #(MAX_PB_SIZE * 2)
.endif
.ifc \type, uni
        // dst, dststride, src, srcstride, height, mx, my, width
        mov             w8, w7
        mov             x7, x6
        mov             x6, x5
        mov             w5, w4
.endif
.ifc \type, bi
        // dst, dststride, src, srcstride, src2, height, mx, my, width
        ldr             w8, [sp]
.endif
.ifc \type, uni_w
        // dst, dststride, src, srcstride, height, denom, wx, ox, mx, my, width
        dup             v24.8h, w6
        add             w9, w5, #(14 - \bd)             // shift
        lsl             w10, w7, #(\bd - 8)             // ox
        mov             w5, w4
        ldp             x6, x7, [sp]
        ldr             w8, [sp, #16]
        lsl             w10, w10, w9
        sub             w11, w9, #1
        mov             w12, #1
        lsl             w12, w12, w11
        add             w10, w10, w12
        neg             w9, w9
        dup             v26.4s, w10
        dup             v27.4s, w9
.endif
.ifc \type, bi_w
        // dst, dststride, src, srcstride, src2, height, denom, wx0,
        // wx1, ox, mx, my, width
        dup             v25.8h, w7
        add             w9, w6, #(14 - \bd)             // log2Wd
#ifdef __APPLE__
        ldp             w12, w10, [sp]
        ldp             x6, x7, [sp, #8]
        ldr             w8, [sp, #24]
#else
        ldr             w12, [sp]
        ldr             w10, [sp, #8]
        ldp             x6, x7, [sp, #16]
        ldr             w8, [sp, #32]
#endif
        dup             v24.8h, w12
        lsl             w10, w10, #(\bd - 8)
        add             w10, w10, #1
        lsl             w10, w10, w9
        mvn             w9, w9                          // -(log2Wd + 1)
        dup             v26.4s, w10
        dup             v27.4s, w9
.endif
.ifnc \type, put
        movi            v30.8h, #0
        mvni            v31.8h, #((0xffff << (\bd - 8)) & 0xff), lsl #8
.endif
        mov             x13, #(MAX_PB_SIZE * 2)
.endm

.macro mc_func name, type, dir, tap, bd, wide=0
function ff_hevc_put_hevc_\name\()_\bd\()_neon, export=1
        prologue        \type, \bd
.ifc \dir, h
        load_filter_first \tap, \bd, v0, x6
        sub             x2, x2, #(\tap - 2)
.endif
.ifc \dir, v
        load_filter_first \tap, \bd, v1, x7
.endif
.ifc \dir, hv
        load_filter_first \tap, \bd, v0, x6
        load_filter     \tap, v1, x7
        sub             x2, x2, #(\tap - 2)
.endif
.ifnc \dir, pel
.ifnc \dir, h
        sub             x2, x2, x3
.if \tap == 8
        sub             x2, x2, x3, lsl #1
.endif
.endif
.endif
.if \wide
        subs            w8, w8, #32
        b.lt            7f
8:
        mov             x9,  x0
        mov             x10, x2
        mov             x11, x4
        mov             w12, w5
2:
        pel_row32       \type, \bd
        subs            w12, w12, #2
        pel_row32       \type, \bd
        b.ne            2b
        add             x0, x0, #64
        add             x2, x2, #64
        add             x4, x4, #64
        subs            w8, w8, #32
        b.ge            8b
7:
        adds            w8, w8, #32
        b.eq            6f
.endif
        subs            w8, w8, #8
        b.lt            4f
1:
        column          8, \type, \dir, \tap, \bd
        add             x0, x0, #16
        add             x2, x2, #16
        add             x4, x4, #16
        subs            w8, w8, #8
        b.ge            1b
4:
        // The low three bits of w8 are still those of the width
        tbz             w8, #2, 5f
        column          4, \type, \dir, \tap, \bd
        add             x0, x0, #8
        add             x2, x2, #8
        add             x4, x4, #8
5:
        tbz             w8, #1, 6f
        column          2, \type, \dir, \tap, \bd
6:
        ret
endfunc
.endm

.macro mc_funcs bd
        mc_func         pel_pixels,       put,   pel, 0, \bd, 1
        mc_func         pel_uni_w_pixels, uni_w, pel, 0, \bd
        mc_func         pel_bi_pixels,    bi,    pel, 0, \bd, 1
        mc_func         pel_bi_w_pixels,  bi_w,  pel, 0, \bd
.irp dir, h, v, hv
        mc_func         qpel_\dir,        put,   \dir, 8, \bd
        mc_func         qpel_uni_\dir,    uni,   \dir, 8, \bd
        mc_func         qpel_uni_w_\dir,  uni_w, \dir, 8, \bd
        mc_func         qpel_bi_\dir,     bi,    \dir, 8, \bd
        mc_func         qpel_bi_w_\dir,   bi_w,  \dir, 8, \bd
        mc_func         epel_\dir,        put,   \dir, 4, \bd
        mc_func         epel_uni_\dir,    uni,   \dir, 4, \bd
        mc_func         epel_uni_w_\dir,  uni_w, \dir, 4, \bd
        mc_func         epel_bi_\dir,     bi,    \dir, 4, \bd
        mc_func         epel_bi_w_\dir,   bi_w,  \dir, 4, \bd
.endr
.endm

        mc_funcs        10
        mc_funcs        12
