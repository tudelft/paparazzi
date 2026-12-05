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
 * @file modules/computer_vision/nn_avoid/nn_avoid.h
 * Obstacle avoidance with a learned policy on the Bebop front camera.
 */

#ifndef NN_AVOID_H
#define NN_AVOID_H

#include "std.h"

struct NnAvoid {
  float action[3];        ///< last network output: yaw (+ = left), pitch (+ = nose down), roll (+ = right)
  float proprio[9];       ///< last state input (NN_PROPRIO_DIM used: 4, 7 or 9)
  float yaw_rate;         ///< yaw rate setpoint, NED [rad/s]
  float roll, pitch;      ///< attitude setpoints, NED [rad]
  float heading;          ///< heading setpoint [rad]
  float max_tilt;         ///< combined tilt limit [rad]
  uint32_t frames;        ///< frames given to the network
  bool dump;              ///< write the network input images to NN_AVOID_DUMP_PATH
};

extern struct NnAvoid nn_avoid;

extern void nn_avoid_init(void);
extern void nn_avoid_periodic(void);

/** Flight plan: start (reset the network state, heading = current heading) */
extern void nn_avoid_start(void);
/** Flight plan: hand the attitude to the network, call in a block every nav cycle; returns true */
extern bool nn_avoid_nav(void);

#endif /* NN_AVOID_H */
