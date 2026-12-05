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
#include "nn_layers.h"
#include <math.h>
#include <string.h>

static float buf_a[NN_BUF_SIZE];
static float buf_b[NN_BUF_SIZE];
static float feat[NN_DENSE];
#if NN_GRU
static float gru_h[NN_GRU];
#endif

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
    conv3x3(&nn_conv[l], in, out, &h, &w, true);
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
    feat[i] = nn_relu(feat[i]);
  }
  const float *f = feat;
#if NN_GRU
  static float r[NN_GRU], z[NN_GRU], n[NN_GRU], t[NN_GRU];
  dense(feat, NN_DENSE, nn_gru_ir_k, nn_gru_ir_b, r, NN_GRU);
  dense(gru_h, NN_GRU, nn_gru_hr_k, NULL, t, NN_GRU);
  for (int i = 0; i < NN_GRU; i++) { r[i] = nn_sigmoid(r[i] + t[i]); }
  dense(feat, NN_DENSE, nn_gru_iz_k, nn_gru_iz_b, z, NN_GRU);
  dense(gru_h, NN_GRU, nn_gru_hz_k, NULL, t, NN_GRU);
  for (int i = 0; i < NN_GRU; i++) { z[i] = nn_sigmoid(z[i] + t[i]); }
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
      o[i] = (j == NN_N_HEAD || NN_HEAD_TANH) ? tanhf(o[i]) : nn_relu(o[i]);
    }
    f = o;
  }
  memcpy(action, f, NN_ACT_DIM * sizeof(float));
}
