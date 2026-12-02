/*
 * MagisV2 SITL: configuration helpers.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <stdbool.h>

/* Store an ideal magnetometer calibration if none exists. Returns true if seeded. */
bool sitlSeedMagCalibration ( void );
