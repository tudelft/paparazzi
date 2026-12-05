/*
 * Copyright (C) 2026 The Paparazzi Team
 *
 * This file is part of paparazzi.
 *
 * paparazzi is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * paparazzi is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with paparazzi; see the file COPYING.  If not, see
 * <http://www.gnu.org/licenses/>.
 */

/**
 * @file modules/computer_vision/nn_avoid/nn_layers.h
 * Layers of the small networks of nn_avoid (activations HWC, kernels HWIO as in Flax).
 */

#ifndef NN_LAYERS_H
#define NN_LAYERS_H

#include <math.h>
#include <stdbool.h>
#include <string.h>

struct nn_conv_layer {
  int h, w, cin, cout;   ///< input size and channels
  int sh, sw;             ///< stride vertical, horizontal
  int pool;               ///< 2x2 max pool after this layer
  int valid;              ///< padding: 0 = XLA "SAME", 1 = "VALID" (no border)
  const float *k;   ///< HWIO (3, 3, cin, cout)
  const float *b;
};

struct nn_dense_layer {
  int in, out;
  const float *k;   ///< (in, out)
  const float *b;
};

static inline float nn_relu(float x) { return x > 0.f ? x : 0.f; }
static inline float nn_sigmoid(float x) { return 1.f / (1.f + expf(-x)); }

/**
 * 3x3 convolution, stride sh x sw, optional ReLU. Padding as XLA: "SAME" out = ceil(in / stride),
 * pad before = total / 2; "VALID" out = (in - 3) / stride + 1, no padding.
 */
static inline void conv3x3(const struct nn_conv_layer *l, const float *in, float *out, int *ho_out, int *wo_out, bool relu)
{
  int ho, wo, pt = 0, pl = 0;
  if (l->valid) {
    ho = (l->h - 3) / l->sh + 1;
    wo = (l->w - 3) / l->sw + 1;
  } else {
    ho = (l->h + l->sh - 1) / l->sh;
    wo = (l->w + l->sw - 1) / l->sw;
    int ph = (ho - 1) * l->sh + 3 - l->h;
    int pw = (wo - 1) * l->sw + 3 - l->w;
    pt = (ph > 0 ? ph : 0) / 2;
    pl = (pw > 0 ? pw : 0) / 2;
  }
  for (int y = 0; y < ho; y++) {
    for (int x = 0; x < wo; x++) {
      float *o = &out[(y * wo + x) * l->cout];
      memcpy(o, l->b, l->cout * sizeof(float));
      for (int i = 0; i < 3; i++) {
        int yi = y * l->sh + i - pt;
        if (yi < 0 || yi >= l->h) { continue; }
        for (int j = 0; j < 3; j++) {
          int xi = x * l->sw + j - pl;
          if (xi < 0 || xi >= l->w) { continue; }
          const float *px = &in[(yi * l->w + xi) * l->cin];
          const float *k = &l->k[(i * 3 + j) * l->cin * l->cout];
          for (int c = 0; c < l->cin; c++) {
            const float v = px[c];
            const float *kc = &k[c * l->cout];
            for (int co = 0; co < l->cout; co++) {
              o[co] += v * kc[co];
            }
          }
        }
      }
      for (int co = 0; co < l->cout && relu; co++) {
        o[co] = nn_relu(o[co]);
      }
    }
  }
  *ho_out = ho;
  *wo_out = wo;
}

/** 2x2 max pool, stride 2 (odd sizes: the last row/column alone) */
static inline void maxpool2(const float *in, float *out, int h, int w, int c, int *ho_out, int *wo_out)
{
  int ho = (h + 1) / 2, wo = (w + 1) / 2;
  for (int y = 0; y < ho; y++) {
    for (int x = 0; x < wo; x++) {
      for (int k = 0; k < c; k++) {
        float m = -INFINITY;
        for (int i = 0; i < 2; i++) {
          for (int j = 0; j < 2; j++) {
            int yi = 2 * y + i, xi = 2 * x + j;
            if (yi < h && xi < w && in[(yi * w + xi) * c + k] > m) { m = in[(yi * w + xi) * c + k]; }
          }
        }
        out[(y * wo + x) * c + k] = m;
      }
    }
  }
  *ho_out = ho;
  *wo_out = wo;
}

/** out = in * k + b (k is (n_in, n_out)) */
static inline void dense(const float *in, int n_in, const float *k, const float *b, float *out, int n_out)
{
  if (b) {
    memcpy(out, b, n_out * sizeof(float));
  } else {
    memset(out, 0, n_out * sizeof(float));
  }
  for (int i = 0; i < n_in; i++) {
    const float v = in[i];
    const float *kr = &k[i * n_out];
    for (int o = 0; o < n_out; o++) {
      out[o] += v * kr[o];
    }
  }
}

/**
 * 3x3 transposed convolution, stride 2, "SAME" (Flax ConvTranspose: lax.conv_transpose without
 * kernel flip): the input dilated by 2, padded 2 before and 1 after, then a 3x3 convolution.
 * Output 2h x 2w cropped to ho x wo, ReLU.
 */
static inline void convT3x3s2(const struct nn_conv_layer *l, const float *in, float *out, int ho, int wo)
{
  for (int y = 0; y < ho; y++) {
    for (int x = 0; x < wo; x++) {
      float *o = &out[(y * wo + x) * l->cout];
      memcpy(o, l->b, l->cout * sizeof(float));
      for (int i = 0; i < 3; i++) {
        int yd = y + i - 2;                 // row in the dilated input
        if (yd < 0 || yd & 1 || yd / 2 >= l->h) { continue; }
        for (int j = 0; j < 3; j++) {
          int xd = x + j - 2;
          if (xd < 0 || xd & 1 || xd / 2 >= l->w) { continue; }
          const float *px = &in[((yd / 2) * l->w + xd / 2) * l->cin];
          const float *k = &l->k[(i * 3 + j) * l->cin * l->cout];
          for (int c = 0; c < l->cin; c++) {
            const float v = px[c];
            const float *kc = &k[c * l->cout];
            for (int co = 0; co < l->cout; co++) {
              o[co] += v * kc[co];
            }
          }
        }
      }
      for (int co = 0; co < l->cout; co++) {
        o[co] = nn_relu(o[co]);
      }
    }
  }
}

#endif /* NN_LAYERS_H */
