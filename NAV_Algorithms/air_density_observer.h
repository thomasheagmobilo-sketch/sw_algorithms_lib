/***********************************************************************//**
 * @file		air_density_observer.h
 * @brief		air-density measurement (interface)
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

#ifndef AIR_DENSITY_OBSERVER_H_
#define AIR_DENSITY_OBSERVER_H_

#include "pt2.h"
#include "Linear_Least_Square_Fit.h"
#include "trigger.h"

typedef double evaluation_type;
typedef int64_t measurement_type; // signed: airfields below sea level

#define ALTITUDE_TRIGGER_HYSTERESIS	50.0f
#define MAX_ALLOWED_SLOPE_VARIANCE	1e-8 // 3e-9
#define MAX_ALLOWED_OFFSET_VARIANCE	200
#define MINIMUM_ALTITUDE_RANGE		250.0f
#define MAXIMUM_ALTITUDE_RANGE		500.0f
#define AIR_DENSITY_DECIMATION		20
#define GROUND_WINDOW			100 // samples
#define GROUND_ALTITUDE_BAND		50.0f
#define MIN_DENSITY_CORRECTION		0.8f
#define MAX_DENSITY_CORRECTION		1.2f

//! Maintains offset and slope of the air density measurement
class air_data_result
{
public:
  air_data_result( void)
    : density_correction( ONE),
      density_slope( ZERO),
      density_offset( ZERO),
      QFF(101325.0f),
      valid( false)
  {}
  float density_correction;
  float density_slope;
  float density_offset;
  float QFF;
  bool valid;
};

//! Measures air density and reference pressure
class air_density_observer_t
{
public:
  air_density_observer_t (void)
  : min_altitude( 10000.0f),
    max_altitude( ZERO),
    altitude_trigger( ALTITUDE_TRIGGER_HYSTERESIS),
    decimation_counter( 20),
    altitude_decimation_filter( 1.0f / AIR_DENSITY_DECIMATION * 0.25f),
    pressure_decimation_filter( 1.0f / AIR_DENSITY_DECIMATION * 0.25f),
    window_min( ZERO),
    window_max( ZERO)
  {
  }
  air_data_result feed_metering( float pressure, float MSL_altitude);

  void initialize( float altitude)
  {
    altitude_trigger.initialize(altitude);
    min_altitude = max_altitude = altitude;
    density_QFF_calculator.reset();
    recent_data.reset();
  }

  //! To be called while standing. The pressure changes during hours of waiting,
  //! old samples must not become part of the first measurement of a flight: keep
  //! the last GROUND_WINDOW .. 2 * GROUND_WINDOW samples only. Not by a reset,
  //! a short flight would not collect enough samples for a measurement any more
  void refresh_on_ground( float altitude)
  {
    if( recent_data.get_count() < GROUND_WINDOW)
      return;
    if( window_max - window_min < GROUND_ALTITUDE_BAND) // not climbing unnoticed
      {
	density_QFF_calculator = recent_data;
	min_altitude = window_min;
	max_altitude = window_max;
	altitude_trigger.initialize( altitude);
      }
    recent_data.reset();
  }
private:
  linear_least_square_fit< measurement_type, evaluation_type> density_QFF_calculator;
  linear_least_square_fit< measurement_type, evaluation_type> recent_data;
  linear_least_square_fit< float, float> density_over_altitude_fit;
    float min_altitude;
    float max_altitude;
    trigger altitude_trigger;
    unsigned decimation_counter;
    pt2 <float, float> altitude_decimation_filter;
    pt2 <float, float> pressure_decimation_filter;
    float window_min;
    float window_max;
};

#endif /* AIR_DENSITY_OBSERVER_H_ */
