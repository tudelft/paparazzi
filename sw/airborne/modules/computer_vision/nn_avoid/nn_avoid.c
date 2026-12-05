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
 * @file modules/computer_vision/nn_avoid/nn_avoid.c
 * Obstacle avoidance with a learned policy on the Bebop front camera.
 *
 * The front camera frame (UYVY, cropped part of the MT9F002 sensor) is remapped to the
 * network input: NN_IMG_W x NN_IMG_H pixels of an equidistant fisheye looking along the
 * body x axis. The remap is a lookup table computed from the camera model:
 * equisolid fisheye with focal length NN_AVOID_CAM_F (full sensor pixels), optical axis
 * pitched down by NN_AVOID_CAM_PITCH, sensor rows along the body y axis and sensor columns
 * along the body z axis (the Bebop front camera image is rotated by 90 degrees).
 *
 * The network runs at NN_FRAME_RATE on the newest frame. Its output sets the attitude
 * (roll, pitch, combined tilt limited to NN_TILT_MAX_DEG) and the heading, integrated
 * from the yaw rate command; the altitude is held by the flight plan block.
 */

#include "modules/computer_vision/nn_avoid/nn_avoid.h"
#include "modules/computer_vision/nn_avoid/nn_policy.h"
#if NN_AVOID_USE_MASK
#include "modules/computer_vision/nn_avoid/nn_mask.h"
#if NN_MASK_W != NN_IMG_W || NN_MASK_H != NN_IMG_H
#error "nn_avoid: the mask network and the policy need the same image size"
#endif
/** the camera image goes to the mask network, the policy sees the mask */
#define NN_AVOID_CAM_YUV NN_MASK_INPUT_YUV
#else
#define NN_AVOID_CAM_YUV NN_INPUT_YUV
#endif
#include "modules/computer_vision/cv.h"
#include "firmwares/rotorcraft/navigation.h"
#include "state.h"
#include "firmwares/rotorcraft/stabilization.h"
#if defined(STABILIZATION_ATTITUDE_INDI_FULL)
#include "firmwares/rotorcraft/stabilization/stabilization_indi.h"
#endif
#include "mcu_periph/sys_time.h"
#include "boards/bebop/mt9f002.h"
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

/** direction of a carpet edge in ENU [rad] (the arena x axis of the training; the carpet is
 * square, so any of its four edges works); used only by policies with the heading as input */
#ifndef NN_AVOID_ARENA_YAW
#define NN_AVOID_ARENA_YAW 0.454f
#endif

#ifndef NN_AVOID_CAMERA
#define NN_AVOID_CAMERA front_camera
#endif

/** Equisolid focal length of the front camera, in full sensor pixels (Gazebo: hfov 3.7 rad over 4608 px) */
#ifndef NN_AVOID_CAM_F
#define NN_AVOID_CAM_F 1442.6f
#endif

/** Optical axis pitched down [rad] */
#ifndef NN_AVOID_CAM_PITCH
#define NN_AVOID_CAM_PITCH 0.33f
#endif

/** Direction of the sensor columns (x): +1 when x grows towards the body down axis */
#ifndef NN_AVOID_SENSOR_X_DOWN
#define NN_AVOID_SENSOR_X_DOWN -1
#endif

/** Direction of the sensor rows (y): +1 when y grows towards the body right axis */
#ifndef NN_AVOID_SENSOR_Y_RIGHT
#define NN_AVOID_SENSOR_Y_RIGHT 1
#endif

/** YUV of the camera in studio range (16..235, as the NPS camera); FALSE: full range */
#ifndef NN_AVOID_YUV_STUDIO
#define NN_AVOID_YUV_STUDIO TRUE
#endif

/** Sub-samples per network pixel and axis (area average of the frame) */
#ifndef NN_AVOID_SUBSAMPLES
#define NN_AVOID_SUBSAMPLES 4
#endif

/** Automatic gain: scale each frame to this mean brightness (0: off), like an auto exposure */
#ifndef NN_AVOID_AUTO_GAIN
#define NN_AVOID_AUTO_GAIN 0.f
#endif

/** Write the network input (and camera frames) while the network flies */
#ifndef NN_AVOID_DUMP
#define NN_AVOID_DUMP FALSE
#endif

#ifndef NN_AVOID_DUMP_PATH
#define NN_AVOID_DUMP_PATH "/tmp/paparazzi/nn_avoid"
#endif

/** Overflyable mask from classical vision (rule_mask) instead of the mask network */
#ifndef NN_AVOID_MASK_RULE
#define NN_AVOID_MASK_RULE FALSE
#endif

#define NN_NPX (NN_IMG_W * NN_IMG_H)
#define NN_NSUB (NN_AVOID_SUBSAMPLES * NN_AVOID_SUBSAMPLES)

struct NnAvoid nn_avoid;

/// lookup table: output frame pixel index per sub-sample, -1 when outside the frame
static int32_t lut[NN_NPX * NN_NSUB];
static uint16_t lut_w, lut_h;
static float img_in[NN_NPX * 3];      ///< newest network input (video thread)
static float img_net[NN_NPX * 3];     ///< copy used by the network
#if NN_AVOID_USE_MASK
static float mask[NN_NPX];            ///< overflyable-area mask of img_net
static float mask_in[NN_NPX * 3];     ///< policy input: the mask in 3 equal channels, or (NN_MASK_HIST 3) this mask and the previous two
#if NN_MASK_HIST > 1
static float mask_prev[2][NN_NPX];    ///< the masks of the previous two frames
#endif
static float pix_ray[NN_NPX][3];      ///< pixel centre rays in body axes (forward, right, down)

/** Pixel centre rays of the network image in body axes (equidistant, as in build_lut) */
static void build_rays(void)
{
  const float fn = (NN_IMG_W / 2.f) / RadOfDeg(NN_IMG_HFOV_DEG / 2.f);
  const float cv = cosf(RadOfDeg(NN_IMG_CAM_PITCH_DEG)), sv = sinf(RadOfDeg(NN_IMG_CAM_PITCH_DEG));
  for (int row = 0; row < NN_IMG_H; row++) {
    for (int col = 0; col < NN_IMG_W; col++) {
      float u = col + 0.5f - NN_IMG_W / 2.f, v = row + 0.5f - NN_IMG_H / 2.f;
      float r = sqrtf(u * u + v * v), th = r / fn;
      float f = cosf(th), rt = r > 1e-6f ? sinf(th) * u / r : 0.f, d = r > 1e-6f ? sinf(th) * v / r : 0.f;
      float *b = pix_ray[row * NN_IMG_W + col];
      b[0] = cv * f - sv * d;   // view pitched down by NN_IMG_CAM_PITCH_DEG
      b[1] = rt;
      b[2] = sv * f + cv * d;
    }
  }
}

/**
 * Safety rule: a pixel whose ray points at or above the horizon can't see the floor, so it is
 * never overflyable; then, for policies trained on filled masks (NN_MASK_FILL), each column again
 * from the bottom row up to the first blocked pixel. Per-pixel policies get the mask as it is.
 */
#ifndef NN_MASK_FILL
#define NN_MASK_FILL 1
#endif
static void mask_horizon(float *m, float phi, float theta)
{
  const float sth = sinf(theta), cth = cosf(theta), sph = sinf(phi), cph = cosf(phi);
  for (int col = 0; col < NN_IMG_W; col++) {
    float free = 1.f;
    for (int row = NN_IMG_H - 1; row >= 0; row--) {
      const float *b = pix_ray[row * NN_IMG_W + col];
      float down = -sth * b[0] + sph * cth * b[1] + cph * cth * b[2];   // NED z of the ray
#if NN_MASK_FILL
      if (m[row * NN_IMG_W + col] < 0.5f || down <= 0.f) { free = 0.f; }
#else
      free = (m[row * NN_IMG_W + col] >= 0.5f && down > 0.f) ? 1.f : 0.f;
#endif
      m[row * NN_IMG_W + col] = free;
    }
  }
}

#if NN_AVOID_MASK_RULE
/*
 * Overflyable area from the image itself instead of the mask network (classical vision), on the
 * full sub-sample grid (NN_AVOID_SUBSAMPLES x the network size): carpet = green without plant
 * texture below the horizon. Per column from the bottom, gaps of non-green (rugs, the bottom bar
 * of a gate) are filled when carpet green is seen again higher up, still below the horizon;
 * plant texture is never filled and ends the column. A network pixel is free when at least
 * NN_AVOID_RULE_FRAC of its sub-samples are free.
 */
#ifndef NN_AVOID_RULE_U_MAX
#define NN_AVOID_RULE_U_MAX -0.07f      ///< green: U - 0.5 below this
#endif
#ifndef NN_AVOID_RULE_Y_MIN
#define NN_AVOID_RULE_Y_MIN 0.07f       ///< green: not too dark
#endif
#ifndef NN_AVOID_RULE_UY_MIN
#define NN_AVOID_RULE_UY_MIN 0.3f       ///< green: -(U - 0.5) above this times Y
#endif
#ifndef NN_AVOID_RULE_SD_PLANT
#define NN_AVOID_RULE_SD_PLANT 0.035f   ///< plant texture: local std of Y (5x5, then 3x3 mean) above this
#endif
#ifndef NN_AVOID_RULE_PLANT_FRAC
#define NN_AVOID_RULE_PLANT_FRAC 0.4f   ///< plant: this fraction of a 5x5 window is textured green
#endif
#ifndef NN_AVOID_RULE_FRAC
#define NN_AVOID_RULE_FRAC 0.75f        ///< network pixel free when this fraction of its sub-samples is free
#endif
#define RULE_W (NN_IMG_W * NN_AVOID_SUBSAMPLES)
#define RULE_H (NN_IMG_H * NN_AVOID_SUBSAMPLES)
#define RULE_N (RULE_W * RULE_H)
static float rule_ray[RULE_N][3];       ///< sub-sample rays in body axes
static float rule_y[RULE_N], rule_a[RULE_N], rule_b[RULE_N], rule_t[RULE_N];
static uint8_t rule_cls[RULE_N];        ///< bit 0 green, bit 1 plant, bit 2 below the horizon
static float rule_out[NN_NPX];          ///< newest rule mask (video thread)
static float rule_net[NN_NPX];          ///< copy used by the network

static void build_rule_rays(void)
{
  const float fn = (NN_IMG_W / 2.f) / RadOfDeg(NN_IMG_HFOV_DEG / 2.f);
  const float cv = cosf(RadOfDeg(NN_IMG_CAM_PITCH_DEG)), sv = sinf(RadOfDeg(NN_IMG_CAM_PITCH_DEG));
  for (int r = 0; r < RULE_H; r++) {
    for (int c = 0; c < RULE_W; c++) {
      float u = (c + 0.5f) / NN_AVOID_SUBSAMPLES - NN_IMG_W / 2.f, v = (r + 0.5f) / NN_AVOID_SUBSAMPLES - NN_IMG_H / 2.f;
      float rr = sqrtf(u * u + v * v), th = rr / fn;
      float f = cosf(th), rt = rr > 1e-6f ? sinf(th) * u / rr : 0.f, d = rr > 1e-6f ? sinf(th) * v / rr : 0.f;
      float *b = rule_ray[r * RULE_W + c];
      b[0] = cv * f - sv * d;
      b[1] = rt;
      b[2] = sv * f + cv * d;
    }
  }
}

/** mean over a (2 rad + 1)^2 window, edges clamped (separable) */
static void rule_box(const float *src, float *dst, int rad)
{
  for (int r = 0; r < RULE_H; r++) {
    for (int c = 0; c < RULE_W; c++) {
      float s = 0.f;
      for (int k = -rad; k <= rad; k++) { s += src[r * RULE_W + Clip(c + k, 0, RULE_W - 1)]; }
      rule_t[r * RULE_W + c] = s;
    }
  }
  const float n = (2 * rad + 1) * (2 * rad + 1);
  for (int r = 0; r < RULE_H; r++) {
    for (int c = 0; c < RULE_W; c++) {
      float s = 0.f;
      for (int k = -rad; k <= rad; k++) { s += rule_t[Clip(r + k, 0, RULE_H - 1) * RULE_W + c]; }
      dst[r * RULE_W + c] = s / n;
    }
  }
}

static void pixel_rgb(const uint8_t *buf, int idx, float *rgb);

/** rule mask of one frame (UYVY) into out, using the attitude for the horizon */
static void rule_mask(const uint8_t *buf, float phi, float theta, float *out)
{
  // colour per sub-sample: green carpet hue
  for (int r = 0; r < RULE_H; r++) {
    for (int c = 0; c < RULE_W; c++) {
      int i = (r / NN_AVOID_SUBSAMPLES) * NN_IMG_W + c / NN_AVOID_SUBSAMPLES;
      int s = (r % NN_AVOID_SUBSAMPLES) * NN_AVOID_SUBSAMPLES + c % NN_AVOID_SUBSAMPLES;
      int idx = lut[i * NN_NSUB + s];
      float rgb[3] = {0.f, 0.f, 0.f};
      if (idx >= 0) { pixel_rgb(buf, idx, rgb); }
      float y = 0.299f * rgb[0] + 0.587f * rgb[1] + 0.114f * rgb[2];
      float u = -0.168736f * rgb[0] - 0.331264f * rgb[1] + 0.5f * rgb[2];
      bool green = u < NN_AVOID_RULE_U_MAX && y > NN_AVOID_RULE_Y_MIN && -u > NN_AVOID_RULE_UY_MIN * y;
      int p = r * RULE_W + c;
      rule_y[p] = y;
      rule_a[p] = y * y;
      rule_cls[p] = green ? 1 : 0;
    }
  }
  // texture: local std of Y (5x5), smoothed 3x3
  rule_box(rule_y, rule_b, 2);
  rule_box(rule_a, rule_a, 2);
  for (int p = 0; p < RULE_N; p++) { rule_y[p] = sqrtf(Max(rule_a[p] - rule_b[p] * rule_b[p], 0.f)); }
  rule_box(rule_y, rule_b, 1);
  // plant: textured green in clusters (leaves), not single pixels
  for (int p = 0; p < RULE_N; p++) { rule_a[p] = ((rule_cls[p] & 1) && rule_b[p] > NN_AVOID_RULE_SD_PLANT) ? 1.f : 0.f; }
  rule_box(rule_a, rule_b, 2);
  const float sth = sinf(theta), cth = cosf(theta), sph = sinf(phi), cph = cosf(phi);
  for (int p = 0; p < RULE_N; p++) {
    if (rule_b[p] > NN_AVOID_RULE_PLANT_FRAC) { rule_cls[p] |= 2; }
    const float *b = rule_ray[p];
    if (-sth * b[0] + sph * cth * b[1] + cph * cth * b[2] > 0.f) { rule_cls[p] |= 4; }
  }
  // per column from the bottom: highest carpet sub-sample below the horizon, not crossing plant texture
  for (int i = 0; i < NN_NPX; i++) { out[i] = 0.f; }
  for (int c = 0; c < RULE_W; c++) {
    int top = -1;
    for (int r = RULE_H - 1; r >= 0; r--) {
      uint8_t k = rule_cls[r * RULE_W + c];
      if (!(k & 4) || (k & 2)) { break; }
      if (k & 1) { top = r; }
    }
    if (top < 0) { continue; }
    for (int r = top; r < RULE_H; r++) { out[(r / NN_AVOID_SUBSAMPLES) * NN_IMG_W + c / NN_AVOID_SUBSAMPLES] += 1.f; }
  }
  for (int i = 0; i < NN_NPX; i++) { out[i] = out[i] >= NN_AVOID_RULE_FRAC * NN_NSUB - 1e-3f ? 1.f : 0.f; }
}
#endif
#endif
static bool first_frame;              ///< first network frame after nn_avoid_start (no history, no rates)
#if NN_PROPRIO_RATES
static float att_prev[3], t_prev;     ///< attitude (phi, theta, psi) and time of the previous network frame
#endif
static bool img_new;
static uint32_t img_count;
static pthread_mutex_t img_mutex = PTHREAD_MUTEX_INITIALIZER;
static bool active;
static float act_f[3];               ///< executed commands (after the act_tau low-pass)
static float last_nav;                ///< time of the last nn_avoid_nav() call [s]

/** Build the lookup table for a w x h frame of the cropped sensor */
static void build_lut(uint16_t w, uint16_t h)
{
  const float fn = (NN_IMG_W / 2.f) / RadOfDeg(NN_IMG_HFOV_DEG / 2.f);
  // network view pitched down by NN_IMG_CAM_PITCH_DEG, camera by NN_AVOID_CAM_PITCH
  const float cp = cosf(NN_AVOID_CAM_PITCH - RadOfDeg(NN_IMG_CAM_PITCH_DEG));
  const float sp = sinf(NN_AVOID_CAM_PITCH - RadOfDeg(NN_IMG_CAM_PITCH_DEG));
  for (int row = 0; row < NN_IMG_H; row++) {
    for (int col = 0; col < NN_IMG_W; col++) {
      for (int s = 0; s < NN_NSUB; s++) {
        float u = col + (s % NN_AVOID_SUBSAMPLES + 0.5f) / NN_AVOID_SUBSAMPLES - NN_IMG_W / 2.f;
        float v = row + (s / NN_AVOID_SUBSAMPLES + 0.5f) / NN_AVOID_SUBSAMPLES - NN_IMG_H / 2.f;
        // ray in network view axes (forward, right, down), equidistant model
        float r = sqrtf(u * u + v * v);
        float th = r / fn;
        float bf = cosf(th), br = 0.f, bd = 0.f;
        if (r > 1e-6f) {
          br = sinf(th) * u / r;
          bd = sinf(th) * v / r;
        }
        // camera axes: optical axis pitched down from the network view, right = body right
        float cf = cp * bf + sp * bd;
        float cd = -sp * bf + cp * bd;
        float cr = br;
        float alpha = acosf(Clip(cf, -1.f, 1.f));
        float rs = 2.f * NN_AVOID_CAM_F * sinf(alpha / 2.f);   // equisolid
        float rn = sqrtf(cr * cr + cd * cd);
        float sx = CFG_MT9F002_PIXEL_ARRAY_WIDTH / 2.f;
        float sy = CFG_MT9F002_PIXEL_ARRAY_HEIGHT / 2.f;
        if (rn > 1e-6f) {
          sx += NN_AVOID_SENSOR_X_DOWN * rs * cd / rn;
          sy += NN_AVOID_SENSOR_Y_RIGHT * rs * cr / rn;
        }
        // cropped sensor part -> frame pixel (inverse of the NPS / ISP crop)
        int x = (int)((sx - mt9f002.offset_x) / mt9f002.sensor_width * w);
        int y = (int)((sy - mt9f002.offset_y) / mt9f002.sensor_height * h);
        lut[(row * NN_IMG_W + col) * NN_NSUB + s] = (x >= 0 && x < w && y >= 0 && y < h) ? y * w + x : -1;
      }
    }
  }
  lut_w = w;
  lut_h = h;
  int outside = 0;
  for (int i = 0; i < NN_NPX * NN_NSUB; i++) {
    if (lut[i] < 0) { outside++; }
  }
  printf("[nn_avoid] remap for %dx%d frames: crop x %d+%d, y %d+%d of the sensor, %d of %d samples outside the frame\n",
         w, h, mt9f002.offset_x, mt9f002.sensor_width, mt9f002.offset_y, mt9f002.sensor_height,
         outside, NN_NPX * NN_NSUB);
}

/** UYVY pixel to RGB in [0, 1] */
static void pixel_rgb(const uint8_t *buf, int idx, float *rgb)
{
  const uint8_t *p = &buf[2 * (idx & ~1)];
  float y = buf[2 * idx + 1], u = p[0] - 128.f, v = p[2] - 128.f;
#if NN_AVOID_YUV_STUDIO
  y = 1.164f * (y - 16.f);
  rgb[0] = (y + 1.596f * v) / 255.f;
  rgb[1] = (y - 0.813f * v - 0.391f * u) / 255.f;
  rgb[2] = (y + 2.018f * u) / 255.f;
#else
  rgb[0] = (y + 1.402f * v) / 255.f;
  rgb[1] = (y - 0.714f * v - 0.344f * u) / 255.f;
  rgb[2] = (y + 1.772f * u) / 255.f;
#endif
  for (int i = 0; i < 3; i++) {
    rgb[i] = Clip(rgb[i], 0.f, 1.f);
  }
}

static struct image_t *nn_avoid_frame(struct image_t *img, uint8_t camera_id __attribute__((unused)))
{
  if (img->type != IMAGE_YUV422) {
    return NULL;
  }
  if (img->w != lut_w || img->h != lut_h) {
    build_lut(img->w, img->h);
  }
  static float in[NN_NPX * 3];
  const uint8_t *buf = (const uint8_t *)img->buf;
  for (int i = 0; i < NN_NPX; i++) {
    float acc[3] = {0.f, 0.f, 0.f}, rgb[3];
    int n = 0;
    for (int s = 0; s < NN_NSUB; s++) {
      int idx = lut[i * NN_NSUB + s];
      if (idx < 0) { continue; }
      pixel_rgb(buf, idx, rgb);
      acc[0] += rgb[0]; acc[1] += rgb[1]; acc[2] += rgb[2];
      n++;
    }
    for (int c = 0; c < 3; c++) {
      in[i * 3 + c] = n ? acc[c] / n : 0.f;
    }
  }
  if (NN_AVOID_AUTO_GAIN > 0.f) {
    float mean = 0.f;
    for (int i = 0; i < NN_NPX * 3; i++) { mean += in[i]; }
    mean /= NN_NPX * 3;
    float gain = mean > 0.01f ? NN_AVOID_AUTO_GAIN / mean : 1.f;
    for (int i = 0; i < NN_NPX * 3; i++) { in[i] = Min(in[i] * gain, 1.f); }
  }
#if NN_AVOID_CAM_YUV
  // full range BT.601 YUV, U and V offset by 0.5 and shared by a horizontal pixel pair
  for (int i = 0; i < NN_NPX; i += 2) {
    float u = 0.f, v = 0.f;
    for (int k = 0; k < 2; k++) {
      float *p = &in[(i + k) * 3];
      float y = 0.299f * p[0] + 0.587f * p[1] + 0.114f * p[2];
      u += -0.168736f * p[0] - 0.331264f * p[1] + 0.5f * p[2] + 0.5f;
      v += 0.5f * p[0] - 0.418688f * p[1] - 0.081312f * p[2] + 0.5f;
      p[0] = y;
    }
    in[i * 3 + 1] = in[(i + 1) * 3 + 1] = u / 2.f;
    in[i * 3 + 2] = in[(i + 1) * 3 + 2] = v / 2.f;
  }
#endif
  if (nn_avoid.dump && active) {
    // the full camera frame, to check the remap
    static uint32_t n = 0;
    char path[256];
    snprintf(path, sizeof(path), "%s/frame_%06u.ppm", NN_AVOID_DUMP_PATH, (unsigned)n++);
    FILE *f = fopen(path, "wb");
    if (f) {
      fprintf(f, "P6\n%d %d\n255\n", img->w, img->h);
      float rgb[3];
      for (int i = 0; i < img->w * img->h; i++) {
        pixel_rgb(buf, i, rgb);
        for (int c = 0; c < 3; c++) { fputc((int)(rgb[c] * 255.f + 0.5f), f); }
      }
      fclose(f);
    }
  }
#if NN_AVOID_USE_MASK && NN_AVOID_MASK_RULE
  static float rm[NN_NPX];
  struct FloatEulers *att_v = stateGetNedToBodyEulers_f();
  rule_mask(buf, att_v->phi, att_v->theta, rm);
#endif
  pthread_mutex_lock(&img_mutex);
  memcpy(img_in, in, sizeof(img_in));
#if NN_AVOID_USE_MASK && NN_AVOID_MASK_RULE
  memcpy(rule_out, rm, sizeof(rule_out));
#endif
  img_new = true;
  pthread_mutex_unlock(&img_mutex);
  return NULL;
}

/** Automatic gain: scale each frame to this mean brightness (0: off), like an auto exposure */
#ifndef NN_AVOID_AUTO_GAIN
#define NN_AVOID_AUTO_GAIN 0.f
#endif

/** Write a network input as a PPM (RGB, or Y U V as the colour channels) */
static void dump_input(const char *name, const float *img, uint32_t n)
{
  char path[256];
  snprintf(path, sizeof(path), "%s/%s_%06u.ppm", NN_AVOID_DUMP_PATH, name, (unsigned)n);
  FILE *f = fopen(path, "wb");
  if (!f) { return; }
  fprintf(f, "P6\n%d %d\n255\n", NN_IMG_W, NN_IMG_H);
  for (int i = 0; i < NN_NPX * 3; i++) {
    fputc((int)(Clip(img[i], 0.f, 1.f) * 255.f + 0.5f), f);
  }
  fclose(f);
}

void nn_avoid_init(void)
{
  memset(&nn_avoid, 0, sizeof(nn_avoid));
  nn_avoid.max_tilt = RadOfDeg(NN_TILT_MAX_DEG);
  nn_avoid.dump = NN_AVOID_DUMP;
  nn_policy_reset();
#if NN_AVOID_USE_MASK
  build_rays();
#if NN_AVOID_MASK_RULE
  build_rule_rays();
#endif
#endif
  // create the dump folder and its parents
  char dir[256];
  strncpy(dir, NN_AVOID_DUMP_PATH, sizeof(dir) - 1);
  dir[sizeof(dir) - 1] = '\0';
  for (char *c = dir + 1; *c; c++) {
    if (*c == '/') { *c = '\0'; mkdir(dir, 0755); *c = '/'; }
  }
  mkdir(dir, 0755);
  cv_add_to_device(&NN_AVOID_CAMERA, nn_avoid_frame, 0, 0);
}

void nn_avoid_start(void)
{
  nn_policy_reset();
  nn_avoid.heading = stateGetNedToBodyEulers_f()->psi;
  nn_avoid.roll = nn_avoid.pitch = nn_avoid.yaw_rate = 0.f;
  act_f[0] = act_f[1] = act_f[2] = 0.f;
  first_frame = true;
  active = true;
}

void nn_avoid_periodic(void)
{
  // run at the frame rate of the training on the newest frame (the camera rate may differ)
  static float next_run = 0.f;
  static bool have_frame = false;
  float now = get_sys_time_float();
  if (now < next_run - 0.005f) {
    return;
  }
  next_run += 1.f / NN_FRAME_RATE;
  if (next_run < now) {
    next_run = now + 1.f / NN_FRAME_RATE;
  }
  pthread_mutex_lock(&img_mutex);
  if (img_new) {
    memcpy(img_net, img_in, sizeof(img_net));
#if NN_AVOID_USE_MASK && NN_AVOID_MASK_RULE
    memcpy(rule_net, rule_out, sizeof(rule_net));
#endif
    img_new = false;
    have_frame = true;
  }
  pthread_mutex_unlock(&img_mutex);
  if (!have_frame) {
    return;
  }

  // state: body horizontal speed / 2, pitch nose down and roll right / tilt_max
  struct FloatEulers *att = stateGetNedToBodyEulers_f();
  struct NedCoor_f *v = stateGetSpeedNed_f();
  float cpsi = cosf(att->psi), spsi = sinf(att->psi);
  nn_avoid.proprio[0] = (cpsi * v->x + spsi * v->y) / 2.f;
  nn_avoid.proprio[1] = (-spsi * v->x + cpsi * v->y) / 2.f;
  nn_avoid.proprio[2] = -att->theta / RadOfDeg(NN_TILT_MAX_DEG);
  nn_avoid.proprio[3] = att->phi / RadOfDeg(NN_TILT_MAX_DEG);
#if NN_PROPRIO_RATES
  // body rates as in the training: change of the attitude over the last network step / 2
  // (pitch nose down +, roll right +, yaw LEFT + like the yaw command); 0 on the first frame
  if (first_frame) {
    nn_avoid.proprio[4] = nn_avoid.proprio[5] = nn_avoid.proprio[6] = 0.f;
  } else {
    float dt = now - t_prev;
    if (dt < 0.5f / NN_FRAME_RATE) { dt = 0.5f / NN_FRAME_RATE; }
    float dpsi = att->psi - att_prev[2];
    NormRadAngle(dpsi);
    nn_avoid.proprio[4] = -(att->theta - att_prev[1]) / dt / 2.f;
    nn_avoid.proprio[5] = (att->phi - att_prev[0]) / dt / 2.f;
    nn_avoid.proprio[6] = -dpsi / dt / 2.f;
  }
  att_prev[0] = att->phi; att_prev[1] = att->theta; att_prev[2] = att->psi;
  t_prev = now;
#endif
#if NN_PROPRIO_YAW
  {
    // heading in the arena frame of the training: x along a carpet edge, counter-clockwise +
    // (ENU heading = pi/2 - psi_NED, minus the carpet edge direction in ENU)
    const int k = 4 + 3 * NN_PROPRIO_RATES;
    float psi_a = (float)M_PI_2 - att->psi - NN_AVOID_ARENA_YAW;
    nn_avoid.proprio[k] = cosf(psi_a);
    nn_avoid.proprio[k + 1] = sinf(psi_a);
  }
#endif

#if NN_AVOID_USE_MASK
#if NN_AVOID_MASK_RULE
  memcpy(mask, rule_net, sizeof(mask));
#else
  nn_mask_run(img_net, NULL, mask);
#endif
  mask_horizon(mask, att->phi, att->theta);
#if NN_MASK_HIST > 1
  // channels: this mask, the previous one, the one before (first frame: all this mask)
  if (first_frame) {
    memcpy(mask_prev[0], mask, sizeof(mask));
    memcpy(mask_prev[1], mask, sizeof(mask));
  }
  for (int i = 0; i < NN_NPX; i++) {
    mask_in[3 * i] = mask[i];
    mask_in[3 * i + 1] = mask_prev[0][i];
    mask_in[3 * i + 2] = mask_prev[1][i];
  }
  memcpy(mask_prev[1], mask_prev[0], sizeof(mask));
  memcpy(mask_prev[0], mask, sizeof(mask));
#else
  for (int i = 0; i < NN_NPX; i++) {
    mask_in[3 * i] = mask_in[3 * i + 1] = mask_in[3 * i + 2] = mask[i];
  }
#endif
  nn_policy_run(mask_in, nn_avoid.proprio, nn_avoid.action);
#else
  nn_policy_run(img_net, nn_avoid.proprio, nn_avoid.action);
#endif
  first_frame = false;
  nn_avoid.frames++;
  if (nn_avoid.dump && active) {
    dump_input("in", img_net, img_count);
#if NN_AVOID_USE_MASK
    dump_input("mask", mask_in, img_count);
#endif
    // flight log: frame, time, position and speed NED, attitude, state input, network output
    static FILE *log = NULL;
    if (!log) {
      char path[256];
      snprintf(path, sizeof(path), "%s/nn_log.csv", NN_AVOID_DUMP_PATH);
      log = fopen(path, "w");
      if (log) {
        fprintf(log, "frame,t,x,y,z,vx,vy,vz,phi,theta,psi,p0,p1,p2,p3,a0,a1,a2,heading_sp,thrust,m0,m1,m2,m3\n");
      }
    }
    if (log) {
      struct NedCoor_f *pos = stateGetPositionNed_f();
      fprintf(log, "%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
              (unsigned)img_count, get_sys_time_float(), pos->x, pos->y, pos->z, v->x, v->y, v->z,
              att->phi, att->theta, att->psi, nn_avoid.proprio[0], nn_avoid.proprio[1], nn_avoid.proprio[2],
              nn_avoid.proprio[3], nn_avoid.action[0], nn_avoid.action[1], nn_avoid.action[2], nn_avoid.heading);
      // thrust command and motor commands (MAX_PPRZ = full), to see saturation
      int m[4] = {0, 0, 0, 0};
#if defined(STABILIZATION_ATTITUDE_INDI_FULL)
      for (int k = 0; k < 4 && k < INDI_NUM_ACT; k++) { m[k] = actuators_pprz[k]; }
#endif
      fprintf(log, ",%d,%d,%d,%d,%d\n", (int)stabilization.cmd[COMMAND_THRUST], m[0], m[1], m[2], m[3]);
      fflush(log);
    }
  }
  img_count++;

  // yaw (+ = left) -> NED yaw rate; pitch (+ = nose down) -> negative theta; roll (+ = right)
  // commands clipped to [-1, 1], low-passed as in training when the policy was trained with act_tau
  for (int k = 0; k < 3; k++) {
    float a = Clip(nn_avoid.action[k], -1.f, 1.f);
#if defined(NN_ACT_TAU)
    if (NN_ACT_TAU > 0.f) {
      a = act_f[k] + (1.f - expf(-1.f / (NN_FRAME_RATE * NN_ACT_TAU))) * (a - act_f[k]);
    }
#endif
    act_f[k] = a;
  }
  nn_avoid.yaw_rate = -act_f[0] * NN_YAW_RATE_MAX;
  float pitch = act_f[1] * RadOfDeg(NN_TILT_MAX_DEG);
  float roll = act_f[2] * RadOfDeg(NN_TILT_MAX_DEG);
  float tilt = sqrtf(pitch * pitch + roll * roll);
  if (tilt > nn_avoid.max_tilt) {
    pitch *= nn_avoid.max_tilt / tilt;
    roll *= nn_avoid.max_tilt / tilt;
  }
  nn_avoid.pitch = -pitch;
  nn_avoid.roll = roll;
}

bool nn_avoid_nav(void)
{
  // (re)start when the block is entered: not called for more than 0.5 s
  float now = get_sys_time_float();
  if (!active || now - last_nav > 0.5f) {
    nn_avoid_start();
  } else {
    // heading setpoint integrated from the yaw rate command
    nn_avoid.heading += nn_avoid.yaw_rate * (now - last_nav);
    FLOAT_ANGLE_NORMALIZE(nn_avoid.heading);
  }
  last_nav = now;
  nav.horizontal_mode = NAV_HORIZONTAL_MODE_ATTITUDE;
  nav.setpoint_mode = NAV_SETPOINT_MODE_ATTITUDE;
  nav.roll = nn_avoid.roll;
  nav.pitch = nn_avoid.pitch;
  nav.heading = nn_avoid.heading;
  return true;
}
