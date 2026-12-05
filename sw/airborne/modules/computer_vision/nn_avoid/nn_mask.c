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
 * @file modules/computer_vision/nn_avoid/nn_mask.c
 * Overflyable-area mask from the small camera image (encoder-decoder network).
 */

#include "nn_mask.h"

static float buf_a[NN_MASK_BUF_SIZE];
static float buf_b[NN_MASK_BUF_SIZE];
static float latent[NN_MASK_LATENT];
static float out[NN_MASK_H * NN_MASK_W];

void nn_mask_run(const float *img, float *logit, float *mask)
{
  float *in = buf_a, *o = buf_b, *tmp;
  for (int i = 0; i < NN_MASK_H * NN_MASK_W * 3; i++) {
    in[i] = img[i] - 0.5f;
  }
  int h, w;
  for (int l = 0; l < NN_MASK_N_ENC; l++) {
    conv3x3(&nn_mask_enc[l], in, o, &h, &w, true);
    tmp = in; in = o; o = tmp;
    if (nn_mask_enc[l].pool) {
      maxpool2(in, o, h, w, nn_mask_enc[l].cout, &h, &w);
      tmp = in; in = o; o = tmp;
    }
  }
  dense(in, NN_MASK_FLAT, nn_mask_dense0_k, nn_mask_dense0_b, latent, NN_MASK_LATENT);
  for (int i = 0; i < NN_MASK_LATENT; i++) { latent[i] = nn_relu(latent[i]); }
  dense(latent, NN_MASK_LATENT, nn_mask_dense1_k, nn_mask_dense1_b, in, NN_MASK_FLAT);
  for (int i = 0; i < NN_MASK_FLAT; i++) { in[i] = nn_relu(in[i]); }
  for (int l = 0; l < NN_MASK_N_DEC; l++) {
    convT3x3s2(&nn_mask_dec[l], in, o, nn_mask_dec_out[l][0], nn_mask_dec_out[l][1]);
    tmp = in; in = o; o = tmp;
  }
  conv3x3(&nn_mask_out, in, out, &h, &w, false);
  if (logit) {
    memcpy(logit, out, sizeof(out));
  }
  // per pixel; the column fill for policies trained on filled masks is done by the caller
  for (int i = 0; i < NN_MASK_H * NN_MASK_W; i++) {
    mask[i] = out[i] > 0.f ? 1.f : 0.f;
  }
}
