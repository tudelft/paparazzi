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
 * @file modules/computer_vision/nn_avoid/nn_policy.c
 * Forward pass of a small convolutional (+ GRU) avoidance policy.
 */

#include "nn_policy.h"
#include <math.h>
#include <string.h>

static float buf_a[NN_BUF_SIZE];
static float buf_b[NN_BUF_SIZE];
static float feat[NN_DENSE];
#if NN_GRU
static float gru_h[NN_GRU];
#endif

static inline float relu(float x) { return x > 0.f ? x : 0.f; }
static inline float sigmoid(float x) { return 1.f / (1.f + expf(-x)); }

/** 3x3 convolution, XLA "SAME" padding (pad before = total / 2), ReLU */
static void conv3x3(const struct nn_conv_layer *l, const float *in, float *out, int *ho_out, int *wo_out)
{
  int ho = (l->h + l->stride - 1) / l->stride;
  int wo = (l->w + l->stride - 1) / l->stride;
  int ph = (ho - 1) * l->stride + 3 - l->h;
  int pw = (wo - 1) * l->stride + 3 - l->w;
  int pt = (ph > 0 ? ph : 0) / 2;
  int pl = (pw > 0 ? pw : 0) / 2;
  for (int y = 0; y < ho; y++) {
    for (int x = 0; x < wo; x++) {
      float *o = &out[(y * wo + x) * l->cout];
      memcpy(o, l->b, l->cout * sizeof(float));
      for (int i = 0; i < 3; i++) {
        int yi = y * l->stride + i - pt;
        if (yi < 0 || yi >= l->h) { continue; }
        for (int j = 0; j < 3; j++) {
          int xi = x * l->stride + j - pl;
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
      for (int co = 0; co < l->cout; co++) {
        o[co] = relu(o[co]);
      }
    }
  }
  *ho_out = ho;
  *wo_out = wo;
}

/** 2x2 max pool, stride 2 (odd sizes: the last row/column alone) */
static void maxpool2(const float *in, float *out, int h, int w, int c, int *ho_out, int *wo_out)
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
static void dense(const float *in, int n_in, const float *k, const float *b, float *out, int n_out)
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

void nn_policy_reset(void)
{
#if NN_GRU
  memset(gru_h, 0, sizeof(gru_h));
#endif
}

void nn_policy_run(const float *img, const float *proprio, float *action)
{
  float *in = buf_a, *out = buf_b, *tmp;
  for (int i = 0; i < NN_IMG_H * NN_IMG_W * 3; i++) {
    in[i] = img[i] - 0.5f;
  }
  int h = NN_IMG_H, w = NN_IMG_W, c = 3;
  for (int l = 0; l < NN_N_CONV; l++) {
    conv3x3(&nn_conv[l], in, out, &h, &w);
    c = nn_conv[l].cout;
    tmp = in; in = out; out = tmp;
    if (nn_conv[l].pool) {
      maxpool2(in, out, h, w, c, &h, &w);
      tmp = in; in = out; out = tmp;
    }
  }
  // flatten (H, W, C) is the buffer layout already; append the state
  for (int i = 0; i < NN_PROPRIO_DIM; i++) {
    in[NN_FLAT + i] = proprio[i];
  }
  dense(in, NN_FLAT + NN_PROPRIO_DIM, nn_dense0_k, nn_dense0_b, feat, NN_DENSE);
  for (int i = 0; i < NN_DENSE; i++) {
    feat[i] = relu(feat[i]);
  }
  const float *f = feat;
#if NN_GRU
  static float r[NN_GRU], z[NN_GRU], n[NN_GRU], t[NN_GRU];
  dense(feat, NN_DENSE, nn_gru_ir_k, nn_gru_ir_b, r, NN_GRU);
  dense(gru_h, NN_GRU, nn_gru_hr_k, NULL, t, NN_GRU);
  for (int i = 0; i < NN_GRU; i++) { r[i] = sigmoid(r[i] + t[i]); }
  dense(feat, NN_DENSE, nn_gru_iz_k, nn_gru_iz_b, z, NN_GRU);
  dense(gru_h, NN_GRU, nn_gru_hz_k, NULL, t, NN_GRU);
  for (int i = 0; i < NN_GRU; i++) { z[i] = sigmoid(z[i] + t[i]); }
  dense(feat, NN_DENSE, nn_gru_in_k, nn_gru_in_b, n, NN_GRU);
  dense(gru_h, NN_GRU, nn_gru_hn_k, nn_gru_hn_b, t, NN_GRU);
  for (int i = 0; i < NN_GRU; i++) {
    n[i] = tanhf(n[i] + r[i] * t[i]);
    gru_h[i] = (1.f - z[i]) * n[i] + z[i] * gru_h[i];
  }
  f = gru_h;
#endif
  // head layers (ReLU or tanh), then the tanh action layer
  for (int j = 0; j <= NN_N_HEAD; j++) {
    const struct nn_dense_layer *l = &nn_head[j];
    float *o = (f == buf_a) ? buf_b : buf_a;
    dense(f, l->in, l->k, l->b, o, l->out);
    for (int i = 0; i < l->out; i++) {
      o[i] = (j == NN_N_HEAD || NN_HEAD_TANH) ? tanhf(o[i]) : relu(o[i]);
    }
    f = o;
  }
  memcpy(action, f, NN_ACT_DIM * sizeof(float));
}
