/***********************************************************************//**
 * @file		earth_induction_model.h
 * @brief		find position-dependent data for magnetic declination and magnetic inclination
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

#ifndef NAV_ALGORITHMS_EARTH_INDUCTION_MODEL_H_
#define NAV_ALGORITHMS_EARTH_INDUCTION_MODEL_H_

#include "embedded_memory.h"
#include "embedded_math.h"
#include <stdint.h>

enum { INDUCTION_GRID_DEGREES=5, INDUCTION_GRID_LATITUDES=37, INDUCTION_GRID_LONGITUDES=73};

//! struct containing magnetic induction data for a point
typedef struct
{
  float declination; //!< positive to the east
  float inclination; //!< positive on the northern hemisphere
  bool valid;
} induction_values;

//! Providing worldwide magnetic induction data
class earth_induction_model_t
{
private:
  //! unit vector north / east / down of the field, scaled by 32767
  static const int16_t field_direction[INDUCTION_GRID_LATITUDES][INDUCTION_GRID_LONGITUDES][3];
public:
  earth_induction_model_t( void)
  {};

  induction_values get_induction_data_at( double latitude, double longitude);
};

extern earth_induction_model_t earth_induction_model; //!< one singleton object of this type

#endif /* NAV_ALGORITHMS_EARTH_INDUCTION_MODEL_H_ */
