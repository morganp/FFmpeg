/*
 * Copyright (c) 2008 Mans Rullgard <mans@mansr.com>
 * Copyright (c) 2013 Janne Grunau <janne-libav@jannau.net>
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
#include "neon.S"

function ff_h264_idct_add_neon, export=1
.L_ff_h264_idct_add_neon:
        AARCH64_VALID_CALL_TARGET
        ld1             {v0.4h, v1.4h, v2.4h, v3.4h},  [x1]
        movi            v30.8h, #0

        add             v4.4h,  v0.4h,  v2.4h
        sshr            v16.4h, v1.4h,  #1
        st1             {v30.8h},    [x1], #16
        sshr            v17.4h, v3.4h,  #1
        st1             {v30.8h},    [x1], #16
        sub             v5.4h,  v0.4h,  v2.4h
        sub             v6.4h,  v16.4h, v3.4h
        add             v7.4h,  v1.4h,  v17.4h
        add             v0.4h,  v4.4h,  v7.4h
        add             v1.4h,  v5.4h,  v6.4h
        sub             v2.4h,  v5.4h,  v6.4h
        sub             v3.4h,  v4.4h,  v7.4h

        transpose_4x4H  v0, v1, v2, v3, v4, v5, v6, v7

        add             v4.4h,  v0.4h,  v2.4h
        ld1             {v18.s}[0], [x0], x2
        sshr            v16.4h,  v3.4h,  #1
        sshr            v17.4h,  v1.4h,  #1
        ld1             {v18.s}[1], [x0], x2
        sub             v5.4h,  v0.4h,  v2.4h
        ld1             {v19.s}[1], [x0], x2
        add             v6.4h,  v16.4h, v1.4h
        ins             v4.d[1],  v5.d[0]
        sub             v7.4h,  v17.4h, v3.4h
        ld1             {v19.s}[0], [x0], x2
        ins             v6.d[1],  v7.d[0]
        sub             x0,  x0,  x2, lsl #2
        add             v0.8h,  v4.8h,  v6.8h
        sub             v1.8h,  v4.8h,  v6.8h

        srshr           v0.8h,  v0.8h,  #6
        srshr           v1.8h,  v1.8h,  #6

        uaddw           v0.8h,  v0.8h,  v18.8b
        uaddw           v1.8h,  v1.8h,  v19.8b

        sqxtun          v0.8b, v0.8h
        sqxtun          v1.8b, v1.8h

        st1             {v0.s}[0],  [x0], x2
        st1             {v0.s}[1],  [x0], x2
        st1             {v1.s}[1],  [x0], x2
        st1             {v1.s}[0],  [x0], x2

        sub             x1,  x1,  #32
        ret
endfunc

function ff_h264_idct_dc_add_neon, export=1
.L_ff_h264_idct_dc_add_neon:
        AARCH64_VALID_CALL_TARGET
        mov             w3,       #0
        ld1r            {v2.8h},  [x1]
        strh            w3,       [x1]
        srshr           v2.8h,  v2.8h,  #6
        ld1             {v0.s}[0],  [x0], x2
        ld1             {v0.s}[1],  [x0], x2
        uaddw           v3.8h,  v2.8h,  v0.8b
        ld1             {v1.s}[0],  [x0], x2
        ld1             {v1.s}[1],  [x0], x2
        uaddw           v4.8h,  v2.8h,  v1.8b
        sqxtun          v0.8b,  v3.8h
        sqxtun          v1.8b,  v4.8h
        sub             x0,  x0,  x2, lsl #2
        st1             {v0.s}[0],  [x0], x2
        st1             {v0.s}[1],  [x0], x2
        st1             {v1.s}[0],  [x0], x2
        st1             {v1.s}[1],  [x0], x2
        ret
endfunc

function ff_h264_idct_add16_neon, export=1
        mov             x12, x30
        mov             x6,  x0         // dest
        mov             x5,  x1         // block_offset
        mov             x1,  x2         // block
        mov             x9,  x3         // stride
        movrel          x7,  scan8
        mov             x10, #16
        movrel          x13, .L_ff_h264_idct_dc_add_neon
        movrel          x14, .L_ff_h264_idct_add_neon
1:      mov             x2,  x9
        ldrb            w3,  [x7], #1
        ldrsw           x0,  [x5], #4
        ldrb            w3,  [x4,  w3,  uxtw]
        subs            w3,  w3,  #1
        b.lt            2f
        ldrsh           w3,  [x1]
        add             x0,  x0,  x6
        ccmp            w3,  #0,  #4,  eq
        csel            x15, x13, x14, ne
        blr             x15
2:      subs            x10, x10, #1
        add             x1,  x1,  #32
        b.ne            1b
        ret             x12
endfunc

function ff_h264_idct_add16intra_neon, export=1
        mov             x12, x30
        mov             x6,  x0         // dest
        mov             x5,  x1         // block_offset
        mov             x1,  x2         // block
        mov             x9,  x3         // stride
        movrel          x7,  scan8
        mov             x10, #16
        movrel          x13, .L_ff_h264_idct_dc_add_neon
        movrel          x14, .L_ff_h264_idct_add_neon
1:      mov             x2,  x9
        ldrb            w3,  [x7], #1
        ldrsw           x0,  [x5], #4
        ldrb            w3,  [x4,  w3,  uxtw]
        add             x0,  x0,  x6
        cmp             w3,  #0
        ldrsh           w3,  [x1]
        csel            x15, x13, x14, eq
        ccmp            w3,  #0,  #0,  eq
        b.eq            2f
        blr             x15
2:      subs            x10, x10, #1
        add             x1,  x1,  #32
        b.ne            1b
        ret             x12
endfunc

function ff_h264_idct_add8_neon, export=1
        stp             x19, x20, [sp, #-0x40]!
        mov             x12, x30
        ldp             x6,  x15, [x0]          // dest[0], dest[1]
        add             x5,  x1,  #16*4         // block_offset
        add             x9,  x2,  #16*32        // block
        mov             x19, x3                 // stride
        movrel          x13, .L_ff_h264_idct_dc_add_neon
        movrel          x14, .L_ff_h264_idct_add_neon
        movrel          x7,  scan8, 16
        mov             x10, #0
        mov             x11, #16
1:      mov             x2,  x19
        ldrb            w3,  [x7, x10]          // scan8[i]
        ldrsw           x0,  [x5, x10, lsl #2]  // block_offset[i]
        ldrb            w3,  [x4, w3,  uxtw]    // nnzc[ scan8[i] ]
        add             x0,  x0,  x6            // block_offset[i] + dst[j-1]
        add             x1,  x9,  x10, lsl #5   // block + i * 16
        cmp             w3,  #0
        ldrsh           w3,  [x1]               // block[i*16]
        csel            x20, x13, x14, eq
        ccmp            w3,  #0,  #0,  eq
        b.eq            2f
        blr             x20
2:      add             x10, x10, #1
        cmp             x10, #4
        csel            x10, x11, x10, eq     // mov x10, #16
        csel            x6,  x15, x6,  eq
        cmp             x10, #20
        b.lt            1b
        ldp             x19, x20, [sp], #0x40
        ret             x12
endfunc

.macro  idct8x8_cols    pass
  .if \pass == 0
        va      .req    v18
        vb      .req    v30
        sshr            v18.8h, v26.8h, #1
        add             v16.8h, v24.8h, v28.8h
        ld1             {v30.8h, v31.8h}, [x1]
        st1             {v19.8h}, [x1],  #16
        st1             {v19.8h}, [x1],  #16
        sub             v17.8h,  v24.8h, v28.8h
        sshr            v19.8h,  v30.8h, #1
        sub             v18.8h,  v18.8h,  v30.8h
        add             v19.8h,  v19.8h,  v26.8h
  .else
        va      .req    v30
        vb      .req    v18
        sshr            v30.8h, v26.8h, #1
        sshr            v19.8h, v18.8h, #1
        add             v16.8h, v24.8h, v28.8h
        sub             v17.8h, v24.8h, v28.8h
        sub             v30.8h, v30.8h, v18.8h
        add             v19.8h, v19.8h, v26.8h
  .endif
        add             v26.8h, v17.8h, va.8h
        sub             v28.8h, v17.8h, va.8h
        add             v24.8h, v16.8h, v19.8h
        sub             vb.8h,  v16.8h, v19.8h
        sub             v16.8h, v29.8h, v27.8h
        add             v17.8h, v31.8h, v25.8h
        sub             va.8h,  v31.8h, v25.8h
        add             v19.8h, v29.8h, v27.8h
        sub             v16.8h, v16.8h, v31.8h
        sub             v17.8h, v17.8h, v27.8h
        add             va.8h,  va.8h,  v29.8h
        add             v19.8h, v19.8h, v25.8h
        sshr            v25.8h, v25.8h, #1
        sshr            v27.8h, v27.8h, #1
        sshr            v29.8h, v29.8h, #1
        sshr            v31.8h, v31.8h, #1
        sub             v16.8h, v16.8h, v31.8h
        sub             v17.8h, v17.8h, v27.8h
        add             va.8h,  va.8h,  v29.8h
        add             v19.8h, v19.8h, v25.8h
        sshr            v25.8h, v16.8h, #2
        sshr            v27.8h, v17.8h, #2
        sshr            v29.8h, va.8h,  #2
        sshr            v31.8h, v19.8h, #2
        sub             v19.8h, v19.8h, v25.8h
        sub             va.8h,  v27.8h, va.8h
        add             v17.8h, v17.8h, v29.8h
        add             v16.8h, v16.8h, v31.8h
  .if \pass == 0
        sub             v31.8h, v24.8h, v19.8h
        add             v24.8h, v24.8h, v19.8h
        add             v25.8h, v26.8h, v18.8h
        sub             v18.8h, v26.8h, v18.8h
        add             v26.8h, v28.8h, v17.8h
        add             v27.8h, v30.8h, v16.8h
        sub             v29.8h, v28.8h, v17.8h
        sub             v28.8h, v30.8h, v16.8h
  .else
        sub             v31.8h, v24.8h, v19.8h
        add             v24.8h, v24.8h, v19.8h
        add             v25.8h, v26.8h, v30.8h
        sub             v30.8h, v26.8h, v30.8h
        add             v26.8h, v28.8h, v17.8h
        sub             v29.8h, v28.8h, v17.8h
        add             v27.8h, v18.8h, v16.8h
        sub             v28.8h, v18.8h, v16.8h
  .endif
        .unreq          va
        .unreq          vb
.endm

function ff_h264_idct8_add_neon, export=1
.L_ff_h264_idct8_add_neon:
        AARCH64_VALID_CALL_TARGET
        movi            v19.8h,   #0
        ld1             {v24.8h, v25.8h}, [x1]
        st1             {v19.8h},  [x1],   #16
        st1             {v19.8h},  [x1],   #16
        ld1             {v26.8h, v27.8h}, [x1]
        st1             {v19.8h},  [x1],   #16
        st1             {v19.8h},  [x1],   #16
        ld1             {v28.8h, v29.8h}, [x1]
        st1             {v19.8h},  [x1],   #16
        st1             {v19.8h},  [x1],   #16

        idct8x8_cols    0
        transpose_8x8H  v24, v25, v26, v27, v28, v29, v18, v31, v6, v7
        idct8x8_cols    1

        mov             x3,  x0
        srshr           v24.8h, v24.8h, #6
        ld1             {v0.8b},     [x0], x2
        srshr           v25.8h, v25.8h, #6
        ld1             {v1.8b},     [x0], x2
        srshr           v26.8h, v26.8h, #6
        ld1             {v2.8b},     [x0], x2
        srshr           v27.8h, v27.8h, #6
        ld1             {v3.8b},     [x0], x2
        srshr           v28.8h, v28.8h, #6
        ld1             {v4.8b},     [x0], x2
        srshr           v29.8h, v29.8h, #6
        ld1             {v5.8b},     [x0], x2
        srshr           v30.8h, v30.8h, #6
        ld1             {v6.8b},     [x0], x2
        srshr           v31.8h, v31.8h, #6
        ld1             {v7.8b},     [x0], x2
        uaddw           v24.8h, v24.8h, v0.8b
        uaddw           v25.8h, v25.8h, v1.8b
        uaddw           v26.8h, v26.8h, v2.8b
        sqxtun          v0.8b,  v24.8h
        uaddw           v27.8h, v27.8h, v3.8b
        sqxtun          v1.8b,  v25.8h
        uaddw           v28.8h, v28.8h, v4.8b
        sqxtun          v2.8b,  v26.8h
        st1             {v0.8b},     [x3], x2
        uaddw           v29.8h, v29.8h, v5.8b
        sqxtun          v3.8b,  v27.8h
        st1             {v1.8b},     [x3], x2
        uaddw           v30.8h, v30.8h, v6.8b
        sqxtun          v4.8b,  v28.8h
        st1             {v2.8b},     [x3], x2
        uaddw           v31.8h, v31.8h, v7.8b
        sqxtun          v5.8b,  v29.8h
        st1             {v3.8b},     [x3], x2
        sqxtun          v6.8b,  v30.8h
        sqxtun          v7.8b,  v31.8h
        st1             {v4.8b},     [x3], x2
        st1             {v5.8b},     [x3], x2
        st1             {v6.8b},     [x3], x2
        st1             {v7.8b},     [x3], x2

        sub             x1,  x1,  #128
        ret
endfunc

function ff_h264_idct8_dc_add_neon, export=1
.L_ff_h264_idct8_dc_add_neon:
        AARCH64_VALID_CALL_TARGET
        mov             w3,       #0
        ld1r            {v31.8h}, [x1]
        strh            w3,       [x1]
        ld1             {v0.8b},  [x0], x2
        srshr           v31.8h, v31.8h, #6
        ld1             {v1.8b},     [x0], x2
        ld1             {v2.8b},     [x0], x2
        uaddw           v24.8h, v31.8h, v0.8b
        ld1             {v3.8b},     [x0], x2
        uaddw           v25.8h, v31.8h, v1.8b
        ld1             {v4.8b},     [x0], x2
        uaddw           v26.8h, v31.8h, v2.8b
        ld1             {v5.8b},     [x0], x2
        uaddw           v27.8h, v31.8h, v3.8b
        ld1             {v6.8b},     [x0], x2
        uaddw           v28.8h, v31.8h, v4.8b
        ld1             {v7.8b},     [x0], x2
        uaddw           v29.8h, v31.8h, v5.8b
        uaddw           v30.8h, v31.8h, v6.8b
        uaddw           v31.8h, v31.8h, v7.8b
        sqxtun          v0.8b,  v24.8h
        sqxtun          v1.8b,  v25.8h
        sqxtun          v2.8b,  v26.8h
        sqxtun          v3.8b,  v27.8h
        sub             x0,  x0,  x2, lsl #3
        st1             {v0.8b},     [x0], x2
        sqxtun          v4.8b,  v28.8h
        st1             {v1.8b},     [x0], x2
        sqxtun          v5.8b,  v29.8h
        st1             {v2.8b},     [x0], x2
        sqxtun          v6.8b,  v30.8h
        st1             {v3.8b},     [x0], x2
        sqxtun          v7.8b,  v31.8h
        st1             {v4.8b},     [x0], x2
        st1             {v5.8b},     [x0], x2
        st1             {v6.8b},     [x0], x2
        st1             {v7.8b},     [x0], x2
        ret
endfunc

function ff_h264_idct8_add4_neon, export=1
        mov             x12, x30
        mov             x6,  x0
        mov             x5,  x1
        mov             x1,  x2
        mov             x2,  x3
        movrel          x7,  scan8
        mov             w10, #16
        movrel          x13, .L_ff_h264_idct8_dc_add_neon
        movrel          x14, .L_ff_h264_idct8_add_neon
1:      ldrb            w9,  [x7], #4
        ldrsw           x0,  [x5], #16
        ldrb            w9,  [x4, w9, uxtw]
        subs            w9,  w9,  #1
        b.lt            2f
        ldrsh           w11,  [x1]
        add             x0,  x6,  x0
        ccmp            w11, #0,  #4,  eq
        csel            x15, x13, x14, ne
        blr             x15
2:      subs            w10, w10, #4
        add             x1,  x1,  #128
        b.ne            1b
        ret             x12
endfunc

/*
 * 10 bit IDCT. Coefficients are 32 bits. The residual saturates to 16 bits,
 * which cannot change the result after clipping.
 */

// Add the residual in \r to the samples in \d and clip, v0 = 0, v1 = 1023
.macro  idct_add_clip_10 r, d
        sqadd           \r\().8h, \r\().8h, \d\().8h
        smax            \r\().8h, \r\().8h, v0.8h
        smin            \r\().8h, \r\().8h, v1.8h
.endm

.macro  idct4_1d_10     r0, r1, r2, r3
        add             v4.4s,  \r0\().4s, \r2\().4s
        sshr            v6.4s,  \r1\().4s, #1
        sshr            v7.4s,  \r3\().4s, #1
        sub             v5.4s,  \r0\().4s, \r2\().4s
        sub             v6.4s,  v6.4s,  \r3\().4s
        add             v7.4s,  \r1\().4s, v7.4s
        add             \r0\().4s, v4.4s, v7.4s
        add             \r1\().4s, v5.4s, v6.4s
        sub             \r2\().4s, v5.4s, v6.4s
        sub             \r3\().4s, v4.4s, v7.4s
.endm

.macro  transpose_4x4S_10 r0, r1, r2, r3
        trn1            v4.4s,  \r0\().4s, \r1\().4s
        trn2            v5.4s,  \r0\().4s, \r1\().4s
        trn1            v6.4s,  \r2\().4s, \r3\().4s
        trn2            v7.4s,  \r2\().4s, \r3\().4s
        trn1            \r0\().2d, v4.2d, v6.2d
        trn1            \r1\().2d, v5.2d, v7.2d
        trn2            \r2\().2d, v4.2d, v6.2d
        trn2            \r3\().2d, v5.2d, v7.2d
.endm

// Clobbers x3, v0-v7, v16-v19 and advances x0, leaves x1 unchanged
function ff_h264_idct_add_neon_10, export=1
.L_ff_h264_idct_add_neon_10:
        ld1             {v16.4s, v17.4s, v18.4s, v19.4s}, [x1]
        mov             w3,  #32
        movi            v0.2d,  #0
        fmov            s2,  w3
        movi            v1.2d,  #0
        add             v16.4s, v16.4s, v2.4s
        stp             q0,  q1,  [x1]
        stp             q0,  q1,  [x1, #32]

        idct4_1d_10     v16, v17, v18, v19
        transpose_4x4S_10 v16, v17, v18, v19
        idct4_1d_10     v16, v17, v18, v19

        mov             x3,  x0
        ld1             {v2.d}[0], [x0], x2
        sqshrn          v16.4h, v16.4s, #6
        ld1             {v2.d}[1], [x0], x2
        sqshrn          v18.4h, v18.4s, #6
        ld1             {v3.d}[0], [x0], x2
        sqshrn2         v16.8h, v17.4s, #6
        ld1             {v3.d}[1], [x0], x2
        sqshrn2         v18.8h, v19.4s, #6
        mvni            v1.8h,  #0xFC, lsl #8           // 1023 for clipping
        idct_add_clip_10 v16, v2
        idct_add_clip_10 v18, v3
        st1             {v16.d}[0], [x3], x2
        st1             {v16.d}[1], [x3], x2
        st1             {v18.d}[0], [x3], x2
        st1             {v18.d}[1], [x3], x2
        ret
endfunc

// Load the rounded DC into the low half of v2, clear it, set up v0 and v1
.macro  idct_dc_10
        ld1r            {v2.4s}, [x1]
        str             wzr, [x1]
        movi            v0.8h,  #0
        mvni            v1.8h,  #0xFC, lsl #8           // 1023 for clipping
        srshr           v2.4s,  v2.4s,  #6
        sqxtn           v2.4h,  v2.4s
.endm

function ff_h264_idct_dc_add_neon_10, export=1
.L_ff_h264_idct_dc_add_neon_10:
        idct_dc_10
        add             x3,  x0,  x2, lsl #1
        ldr             d3,  [x0]
        ldr             d4,  [x0, x2]
        ldr             d5,  [x3]
        ldr             d6,  [x3, x2]
        idct_add_clip_10 v3, v2
        idct_add_clip_10 v4, v2
        idct_add_clip_10 v5, v2
        idct_add_clip_10 v6, v2
        str             d3,  [x0]
        str             d4,  [x0, x2]
        str             d5,  [x3]
        str             d6,  [x3, x2]
        ret
endfunc

function ff_h264_idct8_dc_add_neon_10, export=1
.L_ff_h264_idct8_dc_add_neon_10:
        idct_dc_10
        dup             v2.2d,  v2.d[0]
        mov             x3,  x0
        mov             w1,  #2
1:
        ld1             {v4.8h}, [x0], x2
        ld1             {v5.8h}, [x0], x2
        ld1             {v6.8h}, [x0], x2
        ld1             {v7.8h}, [x0], x2
        subs            w1,  w1,  #1
        idct_add_clip_10 v4, v2
        idct_add_clip_10 v5, v2
        idct_add_clip_10 v6, v2
        idct_add_clip_10 v7, v2
        st1             {v4.8h}, [x3], x2
        st1             {v5.8h}, [x3], x2
        st1             {v6.8h}, [x3], x2
        st1             {v7.8h}, [x3], x2
        b.ne            1b
        ret
endfunc

.macro  idct8_1d_10     r0, r1, r2, r3, r4, r5, r6, r7
        add             v0.4s,  \r0\().4s, \r4\().4s    // a0
        sub             v1.4s,  \r0\().4s, \r4\().4s    // a2
        sshr            v2.4s,  \r2\().4s, #1
        sshr            v3.4s,  \r6\().4s, #1
        sub             v2.4s,  v2.4s,  \r6\().4s        // a4
        add             v3.4s,  v3.4s,  \r2\().4s        // a6
        add             \r0\().4s, v0.4s, v3.4s          // b0
        sub             \r6\().4s, v0.4s, v3.4s          // b6
        add             \r2\().4s, v1.4s, v2.4s          // b2
        sub             \r4\().4s, v1.4s, v2.4s          // b4

        sub             v0.4s,  \r5\().4s, \r3\().4s
        add             v1.4s,  \r1\().4s, \r7\().4s
        sub             v2.4s,  \r7\().4s, \r1\().4s
        add             v3.4s,  \r3\().4s, \r5\().4s
        sub             v0.4s,  v0.4s,  \r7\().4s
        sub             v1.4s,  v1.4s,  \r3\().4s
        add             v2.4s,  v2.4s,  \r5\().4s
        add             v3.4s,  v3.4s,  \r1\().4s
        sshr            v4.4s,  \r7\().4s, #1
        sshr            v5.4s,  \r3\().4s, #1
        sshr            v6.4s,  \r5\().4s, #1
        sshr            v7.4s,  \r1\().4s, #1
        sub             v0.4s,  v0.4s,  v4.4s            // a1
        sub             v1.4s,  v1.4s,  v5.4s            // a3
        add             v2.4s,  v2.4s,  v6.4s            // a5
        add             v3.4s,  v3.4s,  v7.4s            // a7

        sshr            v4.4s,  v3.4s,  #2
        sshr            v5.4s,  v2.4s,  #2
        sshr            v6.4s,  v1.4s,  #2
        sshr            v7.4s,  v0.4s,  #2
        add             v4.4s,  v4.4s,  v0.4s            // b1
        add             v5.4s,  v5.4s,  v1.4s            // b3
        sub             v6.4s,  v6.4s,  v2.4s            // b5
        sub             v7.4s,  v3.4s,  v7.4s            // b7

        sub             \r7\().4s, \r0\().4s, v7.4s
        add             \r0\().4s, \r0\().4s, v7.4s
        add             \r1\().4s, \r2\().4s, v6.4s
        sub             v0.4s,       \r2\().4s, v6.4s
        add             \r2\().4s, \r4\().4s, v5.4s
        sub             \r5\().4s, \r4\().4s, v5.4s
        add             \r3\().4s, \r6\().4s, v4.4s
        sub             \r4\().4s, \r6\().4s, v4.4s
        mov             \r6\().16b, v0.16b
.endm

// Clobbers x3, v0-v7, v16-v31 and advances x0, leaves x1 unchanged
function ff_h264_idct8_add_neon_10, export=1
.L_ff_h264_idct8_add_neon_10:
        mov             x3,  x1
        // Even registers hold columns 0 to 3, odd registers columns 4 to 7
        ld1             {v16.4s, v17.4s, v18.4s, v19.4s}, [x3], #64
        ld1             {v20.4s, v21.4s, v22.4s, v23.4s}, [x3], #64
        ld1             {v24.4s, v25.4s, v26.4s, v27.4s}, [x3], #64
        ld1             {v28.4s, v29.4s, v30.4s, v31.4s}, [x3]
        mov             w3,  #32
        movi            v0.2d,  #0
        fmov            s2,  w3
        movi            v1.2d,  #0
        add             v16.4s, v16.4s, v2.4s
  .irp i, 0, 32, 64, 96, 128, 160, 192, 224
        stp             q0,  q1,  [x1, #\i]
  .endr

        idct8_1d_10     v16, v18, v20, v22, v24, v26, v28, v30
        idct8_1d_10     v17, v19, v21, v23, v25, v27, v29, v31
        transpose_4x4S_10 v16, v18, v20, v22
        transpose_4x4S_10 v17, v19, v21, v23
        transpose_4x4S_10 v24, v26, v28, v30
        transpose_4x4S_10 v25, v27, v29, v31
        idct8_1d_10     v16, v18, v20, v22, v17, v19, v21, v23
        idct8_1d_10     v24, v26, v28, v30, v25, v27, v29, v31

        // Rows 0 to 7 in v16, v18, v20, v22, v17, v19, v21, v23
        sqshrn          v16.4h, v16.4s, #6
        sqshrn          v18.4h, v18.4s, #6
        sqshrn          v20.4h, v20.4s, #6
        sqshrn          v22.4h, v22.4s, #6
        sqshrn          v17.4h, v17.4s, #6
        sqshrn          v19.4h, v19.4s, #6
        sqshrn          v21.4h, v21.4s, #6
        sqshrn          v23.4h, v23.4s, #6
        sqshrn2         v16.8h, v24.4s, #6
        sqshrn2         v18.8h, v26.4s, #6
        sqshrn2         v20.8h, v28.4s, #6
        sqshrn2         v22.8h, v30.4s, #6
        sqshrn2         v17.8h, v25.4s, #6
        sqshrn2         v19.8h, v27.4s, #6
        sqshrn2         v21.8h, v29.4s, #6
        sqshrn2         v23.8h, v31.4s, #6

        mov             x3,  x0
        movi            v0.8h,  #0
        mvni            v1.8h,  #0xFC, lsl #8           // 1023 for clipping
  .irp i, 24, 25, 26, 27, 28, 29, 30, 31
        ld1             {v\i\().8h}, [x0], x2
  .endr
        idct_add_clip_10 v16, v24
        idct_add_clip_10 v18, v25
        idct_add_clip_10 v20, v26
        idct_add_clip_10 v22, v27
        idct_add_clip_10 v17, v28
        idct_add_clip_10 v19, v29
        idct_add_clip_10 v21, v30
        idct_add_clip_10 v23, v31
  .irp i, 16, 18, 20, 22, 17, 19, 21, 23
        st1             {v\i\().8h}, [x3], x2
  .endr
        ret
endfunc

function ff_h264_idct_add16_neon_10, export=1
        mov             x12, x30
        mov             x6,  x0                         // dest
        mov             x5,  x1                         // block_offset
        mov             x9,  x2                         // block
        mov             x2,  x3                         // stride
        movrel          x7,  scan8
        mov             w10, #16
1:      ldrb            w3,  [x7], #1
        ldrsw           x0,  [x5], #4
        ldrb            w3,  [x4, w3, uxtw]             // nnzc[scan8[i]]
        cbz             w3,  3f
        ldr             w8,  [x9]
        add             x0,  x0,  x6
        mov             x1,  x9
        cmp             w3,  #1
        ccmp            w8,  #0,  #4,  eq
        b.ne            2f
        bl              .L_ff_h264_idct_add_neon_10
        b               3f
2:      bl              .L_ff_h264_idct_dc_add_neon_10
3:      subs            w10, w10, #1
        add             x9,  x9,  #64
        b.ne            1b
        ret             x12
endfunc

// Blocks with a separately coded DC: w10 blocks at x9, the offsets at x5 and
// the scan8 entries at x7 are consumed, x6 is the destination, x2 the stride
function idct_add_intra_neon_10
        mov             x11, x30
1:      ldrb            w3,  [x7], #1
        ldrsw           x0,  [x5], #4
        ldrb            w3,  [x4, w3, uxtw]             // nnzc[scan8[i]]
        ldr             w8,  [x9]
        add             x0,  x0,  x6
        mov             x1,  x9
        cbnz            w3,  2f
        cbz             w8,  3f
        bl              .L_ff_h264_idct_dc_add_neon_10
        b               3f
2:      bl              .L_ff_h264_idct_add_neon_10
3:      subs            w10, w10, #1
        add             x9,  x9,  #64
        b.ne            1b
        ret             x11
endfunc

function ff_h264_idct_add16intra_neon_10, export=1
        mov             x6,  x0
        mov             x5,  x1
        mov             x9,  x2
        mov             x2,  x3
        movrel          x7,  scan8
        mov             w10, #16
        b               idct_add_intra_neon_10
endfunc

.macro  idct_add8_10    name, chroma422
function ff_h264_idct_\name\()_neon_10, export=1
        mov             x12, x30
        ldp             x6,  x13, [x0]                  // dest[0], dest[1]
        mov             x14, x1                         // block_offset
        mov             x15, x2                         // block
        mov             x2,  x3                         // stride
  .irp plane, 1, 2
        movrel          x7,  scan8, 16 * \plane
        add             x5,  x14, #16 * 4 * \plane
        add             x9,  x15, #16 * 64 * \plane
        mov             w10, #4
        bl              idct_add_intra_neon_10
    .if \chroma422
        // x9 is at block 4 now, the other two arrays skip 4 entries
        add             x7,  x7,  #4
        add             x5,  x5,  #4 * 4
        mov             w10, #4
        bl              idct_add_intra_neon_10
    .endif
        mov             x6,  x13
  .endr
        ret             x12
endfunc
.endm

        idct_add8_10    add8,     0
        idct_add8_10    add8_422, 1

function ff_h264_idct8_add4_neon_10, export=1
        mov             x12, x30
        mov             x6,  x0
        mov             x5,  x1
        mov             x9,  x2
        mov             x2,  x3
        movrel          x7,  scan8
        mov             w10, #4
1:      ldrb            w3,  [x7], #4
        ldrsw           x0,  [x5], #16
        ldrb            w3,  [x4, w3, uxtw]
        cbz             w3,  3f
        ldr             w8,  [x9]
        add             x0,  x0,  x6
        mov             x1,  x9
        cmp             w3,  #1
        ccmp            w8,  #0,  #4,  eq
        b.ne            2f
        bl              .L_ff_h264_idct8_add_neon_10
        b               3f
2:      bl              .L_ff_h264_idct8_dc_add_neon_10
3:      subs            w10, w10, #1
        add             x9,  x9,  #256
        b.ne            1b
        ret             x12
endfunc

const   scan8
        .byte           4+ 1*8, 5+ 1*8, 4+ 2*8, 5+ 2*8
        .byte           6+ 1*8, 7+ 1*8, 6+ 2*8, 7+ 2*8
        .byte           4+ 3*8, 5+ 3*8, 4+ 4*8, 5+ 4*8
        .byte           6+ 3*8, 7+ 3*8, 6+ 4*8, 7+ 4*8
        .byte           4+ 6*8, 5+ 6*8, 4+ 7*8, 5+ 7*8
        .byte           6+ 6*8, 7+ 6*8, 6+ 7*8, 7+ 7*8
        .byte           4+ 8*8, 5+ 8*8, 4+ 9*8, 5+ 9*8
        .byte           6+ 8*8, 7+ 8*8, 6+ 9*8, 7+ 9*8
        .byte           4+11*8, 5+11*8, 4+12*8, 5+12*8
        .byte           6+11*8, 7+11*8, 6+12*8, 7+12*8
        .byte           4+13*8, 5+13*8, 4+14*8, 5+14*8
        .byte           6+13*8, 7+13*8, 6+14*8, 7+14*8
endconst
