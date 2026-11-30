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
#include "modules/computer_vision/cv.h"
#include "firmwares/rotorcraft/navigation.h"
#include "state.h"
#include "mcu_periph/sys_time.h"
#include "boards/bebop/mt9f002.h"
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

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

#define NN_NPX (NN_IMG_W * NN_IMG_H)
#define NN_NSUB (NN_AVOID_SUBSAMPLES * NN_AVOID_SUBSAMPLES)

struct NnAvoid nn_avoid;

/// lookup table: output frame pixel index per sub-sample, -1 when outside the frame
static int32_t lut[NN_NPX * NN_NSUB];
static uint16_t lut_w, lut_h;
static float img_in[NN_NPX * 3];      ///< newest network input (video thread)
static float img_net[NN_NPX * 3];     ///< copy used by the network
static bool img_new;
static uint32_t img_count;
static pthread_mutex_t img_mutex = PTHREAD_MUTEX_INITIALIZER;
static bool active;
static float last_nav;                ///< time of the last nn_avoid_nav() call [s]

/** Build the lookup table for a w x h frame of the cropped sensor */
static void build_lut(uint16_t w, uint16_t h)
{
  const float fn = (NN_IMG_W / 2.f) / RadOfDeg(NN_IMG_HFOV_DEG / 2.f);
  const float cp = cosf(NN_AVOID_CAM_PITCH + RadOfDeg(NN_IMG_CAM_PITCH_DEG));
  const float sp = sinf(NN_AVOID_CAM_PITCH + RadOfDeg(NN_IMG_CAM_PITCH_DEG));
  for (int row = 0; row < NN_IMG_H; row++) {
    for (int col = 0; col < NN_IMG_W; col++) {
      for (int s = 0; s < NN_NSUB; s++) {
        float u = col + (s % NN_AVOID_SUBSAMPLES + 0.5f) / NN_AVOID_SUBSAMPLES - NN_IMG_W / 2.f;
        float v = row + (s / NN_AVOID_SUBSAMPLES + 0.5f) / NN_AVOID_SUBSAMPLES - NN_IMG_H / 2.f;
        // ray in body axes (forward, right, down), equidistant model
        float r = sqrtf(u * u + v * v);
        float th = r / fn;
        float bf = cosf(th), br = 0.f, bd = 0.f;
        if (r > 1e-6f) {
          br = sinf(th) * u / r;
          bd = sinf(th) * v / r;
        }
        // camera axes: optical axis pitched down, right = body right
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
#if NN_INPUT_YUV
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
  pthread_mutex_lock(&img_mutex);
  memcpy(img_in, in, sizeof(img_in));
  img_new = true;
  pthread_mutex_unlock(&img_mutex);
  return NULL;
}

/** Automatic gain: scale each frame to this mean brightness (0: off), like an auto exposure */
#ifndef NN_AVOID_AUTO_GAIN
#define NN_AVOID_AUTO_GAIN 0.f
#endif

/** Write the network input as a PPM (RGB, or Y U V as the colour channels) */
static void dump_input(const float *img, uint32_t n)
{
  char path[256];
  snprintf(path, sizeof(path), "%s/in_%06u.ppm", NN_AVOID_DUMP_PATH, (unsigned)n);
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
  active = true;
}

void nn_avoid_periodic(void)
{
  bool fresh = false;
  pthread_mutex_lock(&img_mutex);
  if (img_new) {
    memcpy(img_net, img_in, sizeof(img_net));
    img_new = false;
    fresh = true;
  }
  pthread_mutex_unlock(&img_mutex);
  if (!fresh) {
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

  nn_policy_run(img_net, nn_avoid.proprio, nn_avoid.action);
  nn_avoid.frames++;
  if (nn_avoid.dump && active) {
    dump_input(img_net, img_count);
    // flight log: frame, time, position and speed NED, attitude, state input, network output
    static FILE *log = NULL;
    if (!log) {
      char path[256];
      snprintf(path, sizeof(path), "%s/nn_log.csv", NN_AVOID_DUMP_PATH);
      log = fopen(path, "w");
      if (log) {
        fprintf(log, "frame,t,x,y,z,vx,vy,vz,phi,theta,psi,p0,p1,p2,p3,a0,a1,a2,heading_sp\n");
      }
    }
    if (log) {
      struct NedCoor_f *pos = stateGetPositionNed_f();
      fprintf(log, "%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
              (unsigned)img_count, get_sys_time_float(), pos->x, pos->y, pos->z, v->x, v->y, v->z,
              att->phi, att->theta, att->psi, nn_avoid.proprio[0], nn_avoid.proprio[1], nn_avoid.proprio[2],
              nn_avoid.proprio[3], nn_avoid.action[0], nn_avoid.action[1], nn_avoid.action[2], nn_avoid.heading);
      fflush(log);
    }
  }
  img_count++;

  // yaw (+ = left) -> NED yaw rate; pitch (+ = nose down) -> negative theta; roll (+ = right)
  nn_avoid.yaw_rate = -nn_avoid.action[0] * NN_YAW_RATE_MAX;
  float pitch = nn_avoid.action[1] * RadOfDeg(NN_TILT_MAX_DEG);
  float roll = nn_avoid.action[2] * RadOfDeg(NN_TILT_MAX_DEG);
  float tilt = sqrtf(pitch * pitch + roll * roll);
  if (tilt > nn_avoid.max_tilt) {
    pitch *= nn_avoid.max_tilt / tilt;
    roll *= nn_avoid.max_tilt / tilt;
  }
  nn_avoid.pitch = -pitch;
  nn_avoid.roll = roll;
  if (active) {
    nn_avoid.heading += nn_avoid.yaw_rate / NN_FRAME_RATE;
    FLOAT_ANGLE_NORMALIZE(nn_avoid.heading);
  }
}

bool nn_avoid_nav(void)
{
  // (re)start when the block is entered: not called for more than 0.5 s
  float now = get_sys_time_float();
  if (!active || now - last_nav > 0.5f) {
    nn_avoid_start();
  }
  last_nav = now;
  nav.horizontal_mode = NAV_HORIZONTAL_MODE_ATTITUDE;
  nav.setpoint_mode = NAV_SETPOINT_MODE_ATTITUDE;
  nav.roll = nn_avoid.roll;
  nav.pitch = nn_avoid.pitch;
  nav.heading = nn_avoid.heading;
  return true;
}
