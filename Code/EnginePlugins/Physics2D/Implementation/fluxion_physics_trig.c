/* SPDX-License-Identifier: (MIT OR Apache-2.0) AND MIT */
/* Sine, cosine and arc tangent of a float, the core's own, so an angle turns
 * into the same rotation on every machine and every C library: these are
 * musl's sinf, cosf, atanf and atan2f (as Zig's compiler-rt and standard
 * library carry them), which is what the Zig version of this library ran.
 *
 * Ported from musl, https://git.musl-libc.org/cgit/musl/tree/src/math/
 * Copyright © 2005-2020 Rich Felker, et al.
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to
 * deal in the Software without restriction, including without limitation the
 * rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
 * sell copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions: The above copyright
 * notice and this permission notice shall be included in all copies or
 * substantial portions of the Software. THE SOFTWARE IS PROVIDED "AS IS",
 * WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED.
 *
 * musl's float kernels come from FreeBSD's msun: Copyright (C) 1993 by Sun
 * Microsystems, Inc. All rights reserved. Developed at SunPro, a Sun
 * Microsystems, Inc. business. Permission to use, copy, modify, and distribute
 * this software is freely granted, provided that this notice is preserved. */

#include <string.h>
#include "fluxion_physics_internal.h"

static uint32_t bits_of(float x) {
    uint32_t u;
    memcpy(&u, &x, 4);
    return u;
}

static float sin_kernel(double x) {
    const double S1 = -0x15555554cbac77.0p-55, S2 = 0x111110896efbb2.0p-59;
    const double S3 = -0x1a00f9e2cae774.0p-65, S4 = 0x16cd878c3b46a7.0p-71;
    double z = x * x, w = z * z, r = S3 + z * S4, s = z * x;
    return (float)((x + s * (S1 + z * S2)) + s * w * r);
}

static float cos_kernel(double x) {
    const double C0 = -0x1ffffffd0c5e81.0p-54, C1 = 0x155553e1053a42.0p-57;
    const double C2 = -0x16c087e80f1e27.0p-62, C3 = 0x199342e0ee5069.0p-68;
    double z = x * x, w = z * z, r = C2 + z * C3;
    return (float)(((1.0 + z * C0) + w * C1) + (w * z) * r);
}

/* x less a multiple n of pi/2, into [-pi/4, pi/4]; n back. Past 2^28 pi/2
 * (an angle no step reaches: there one float spans more than a turn) the C
 * library's fmod does it. */
static int reduce(float x, double *y) {
    const double toint = 1.5 / 2.220446049250313e-16, pio4 = 0x1.921fb6p-1;
    const double invpio2 = 6.36619772367581382433e-01;
    const double pio2_1 = 1.57079631090164184570e+00, pio2_1t = 1.58932547735281966916e-08;
    if ((bits_of(x) & 0x7fffffff) < 0x4dc90fdb) {
        double fn = (double)x * invpio2 + toint - toint;
        int n = (int)fn;
        *y = x - fn * pio2_1 - fn * pio2_1t;
        if (*y < -pio4) {
            n--, fn--;
            *y = x - fn * pio2_1 - fn * pio2_1t;
        } else if (*y > pio4) {
            n++, fn++;
            *y = x - fn * pio2_1 - fn * pio2_1t;
        }
        return n;
    }
    double turns = __builtin_floor((double)x / 6.283185307179586);
    double r = (double)x - turns * 6.283185307179586;
    int n = (int)__builtin_floor(r / 1.5707963267948966 + 0.5);
    *y = r - n * 1.5707963267948966;
    return n;
}

static const double pio2[5] = { 0, 1 * 1.5707963267948966, 2 * 1.5707963267948966, 3 * 1.5707963267948966,
                                 4 * 1.5707963267948966 };

PH_FN float ph_sin(float x) {
    uint32_t ix = bits_of(x);
    bool sign = ix >> 31;
    ix &= 0x7fffffff;
    if (ix <= 0x3f490fda) return ix < 0x39800000 ? x : sin_kernel(x);
    if (ix <= 0x407b53d1) {
        if (ix <= 0x4016cbe3) return sign ? -cos_kernel(x + pio2[1]) : cos_kernel(x - pio2[1]);
        return sin_kernel(sign ? -(x + pio2[2]) : -(x - pio2[2]));
    }
    if (ix <= 0x40e231d5) {
        if (ix <= 0x40afeddf) return sign ? cos_kernel(x + pio2[3]) : -cos_kernel(x - pio2[3]);
        return sin_kernel(sign ? x + pio2[4] : x - pio2[4]);
    }
    if (ix >= 0x7f800000) return x - x;
    double y;
    switch (reduce(x, &y) & 3) {
    case 0: return sin_kernel(y);
    case 1: return cos_kernel(y);
    case 2: return sin_kernel(-y);
    default: return -cos_kernel(y);
    }
}

PH_FN float ph_cos(float x) {
    uint32_t ix = bits_of(x);
    bool sign = ix >> 31;
    ix &= 0x7fffffff;
    if (ix <= 0x3f490fda) return ix < 0x39800000 ? 1.0f : cos_kernel(x);
    if (ix <= 0x407b53d1) {
        if (ix > 0x4016cbe3) return -cos_kernel(sign ? x + pio2[2] : x - pio2[2]);
        return sign ? sin_kernel(x + pio2[1]) : sin_kernel(pio2[1] - x);
    }
    if (ix <= 0x40e231d5) {
        if (ix > 0x40afeddf) return cos_kernel(sign ? x + pio2[4] : x - pio2[4]);
        return sign ? sin_kernel(-x - pio2[3]) : sin_kernel(x - pio2[3]);
    }
    if (ix >= 0x7f800000) return x - x;
    double y;
    switch (reduce(x, &y) & 3) {
    case 0: return cos_kernel(y);
    case 1: return sin_kernel(-y);
    case 2: return -cos_kernel(y);
    default: return sin_kernel(y);
    }
}

static float atan_of(float x) {
    static const float atanhi[] = { 4.6364760399e-01f, 7.8539812565e-01f, 9.8279368877e-01f, 1.5707962513e+00f };
    static const float atanlo[] = { 5.0121582440e-09f, 3.7748947079e-08f, 3.4473217170e-08f, 7.5497894159e-08f };
    static const float aT[] = { 3.3333328366e-01f, -1.9999158382e-01f, 1.4253635705e-01f, -1.0648017377e-01f,
                                6.1687607318e-02f };
    uint32_t hx = bits_of(x), ix = hx & 0x7fffffff;
    bool sign = hx >> 31;
    if (ix >= 0x4c800000) {
        if (x != x) return x;
        float z = atanhi[3] + 0x1p-120f;
        return sign ? -z : z;
    }
    int id = -1;
    if (ix < 0x3ee00000) {
        if (ix < 0x39800000) return x;
    } else {
        x = ph_abs(x);
        if (ix < 0x3f980000) {
            if (ix < 0x3f300000) id = 0, x = (2.0f * x - 1.0f) / (2.0f + x);
            else id = 1, x = (x - 1.0f) / (x + 1.0f);
        } else if (ix < 0x401c0000) {
            id = 2, x = (x - 1.5f) / (1.0f + 1.5f * x);
        } else {
            id = 3, x = -1.0f / x;
        }
    }
    float z = x * x, w = z * z;
    float s1 = z * (aT[0] + w * (aT[2] + w * aT[4]));
    float s2 = w * (aT[1] + w * aT[3]);
    if (id < 0) return x - x * (s1 + s2);
    z = atanhi[id] - ((x * (s1 + s2) - atanlo[id]) - x);
    return sign ? -z : z;
}

PH_FN float ph_atan2(float y, float x) {
    const float pi = 3.1415927410e+00f, pi_lo = -8.7422776573e-08f;
    if (x != x || y != y) return x + y;
    uint32_t ix = bits_of(x), iy = bits_of(y);
    if (ix == 0x3f800000) return atan_of(y);
    uint32_t m = ((iy >> 31) & 1) | ((ix >> 30) & 2);
    ix &= 0x7fffffff;
    iy &= 0x7fffffff;
    if (iy == 0) return m < 2 ? y : (m == 2 ? pi : -pi);
    if (ix == 0) return m & 1 ? -pi / 2 : pi / 2;
    if (ix == 0x7f800000) {
        static const float both[] = { 3.1415927410e+00f / 4, -3.1415927410e+00f / 4, 3 * 3.1415927410e+00f / 4,
                                      -3 * 3.1415927410e+00f / 4 };
        static const float along[] = { 0.0f, -0.0f, 3.1415927410e+00f, -3.1415927410e+00f };
        return iy == 0x7f800000 ? both[m] : along[m];
    }
    if (ix + (26u << 23) < iy || iy == 0x7f800000) return m & 1 ? -pi / 2 : pi / 2;
    float z = (m & 2) && iy + (26u << 23) < ix ? 0.0f : atan_of(ph_abs(y / x));
    switch (m) {
    case 0: return z;
    case 1: return -z;
    case 2: return pi - (z - pi_lo);
    default: return (z - pi_lo) - pi;
    }
}

fx_physics_rot fx_physics_rot_from_angle(float radians) { return rot_make(radians); }
float fx_physics_rot_angle(fx_physics_rot q) { return ph_atan2(q.s, q.c); }
