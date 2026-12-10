/***********************************************************************//**
 * @file		sensor_orientation_setup.h
 * @brief		helper functions
 * @author		Dr. Klaus Schaefer
 * @copyright 		Copyright 2021 Dr. Klaus Schaefer. All rights reserved.
 * @license 		This project is released under the GNU Public License GPL-3.0

    <Larus Flight Sensor Firmware>

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.

**************************************************************************/

#ifndef NAV_ALGORITHMS_SENSOR_ORIENTATION_SETUP_H_
#define NAV_ALGORITHMS_SENSOR_ORIENTATION_SETUP_H_

#include "float3vector.h"
#include "float3matrix.h"

typedef struct
{
  float3vector acc_observed_left;
  float3vector acc_observed_right;
  float3vector acc_observed_level;
} vector_average_collection_t;

//! The sensor orientation follows from the axis the wings were tilted about.
//! false if "left wing down" and "right wing down" differ by less than 3 degrees:
//! that axis would then be noise.
inline bool wing_tilt_is_sufficient( float3vector left, float3vector right)
{
  left.normalize();
  right.normalize();
  return left.vector_multiply( right).abs() > 0.052f; // sin( 3 degrees)
}

void setup_compass_calibrator_3d( void);

//! The stored matrix of the internal magnetometer maps sensor axes to airframe
//! axes, so it contains the old mounting: turn it with a new sensor orientation.
//! The external magnetometer is mounted independently of the box, but its
//! matrix also refers to the airframe axes the box defines: turn it as well if
//! the box has not moved and only the orientation estimate changed (fine tuning).
void rotate_compass_calibration( const float3matrix & old_mapping, const float3matrix & new_mapping,
				 bool rotate_external);

//! for angles changed through the configuration file, before the organizer
//! exists: turn the stored matrix of the internal magnetometer. Angles: roll,
//! pitch, yaw in rad.
void rotate_stored_compass_calibration( const float * old_angles, const float * new_angles);

#endif /* NAV_ALGORITHMS_SENSOR_ORIENTATION_SETUP_H_ */
