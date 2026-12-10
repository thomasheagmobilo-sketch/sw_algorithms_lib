/***********************************************************************//**
 * @file		navigator.cpp
 * @brief		combine sensor observations to provide flight-relevant data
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

#include <navigator.h>

#define INVALID -100000

// to be called at 100 Hz
void navigator_t::update_at_100Hz (
    const float3vector &acc,
    const float3vector &mag,
    const float3vector &gyro,
    const float3vector &x_mag, bool x_mag_valid)
{
  body_acceleration = acc;
  body_gyro = gyro;

  // Rate of change of the airspeed, smoothed over 0.5 s. A step (pitot spike,
  // dropout) is not an acceleration.
  // Limit: without a fix a pitot blocking slowly (icing) now tilts the horizon
  // by up to about 13 degrees until the airspeed is below the airborne trigger.
  // A glider's accelerometer cannot tell this from a pull-up.
  float TAS_step = TAS - previous_TAS;
  previous_TAS = TAS;
  if( fabsf( TAS_step) > 1.0f) // 100 m/s^2
    TAS_rate = ZERO;
  else
    TAS_rate += (TAS_step * 100.0f - TAS_rate) * 0.02f;

  // Without a GNSS acceleration (no fix, or the first sample after an outage)
  // take the one of a turn and speed change at the present airspeed. Levelling
  // against zero would let the horizon follow these accelerations.
  float3vector reference_acceleration = GNSS_acceleration;
  bool reference_valid = true;
  if( not GNSS_acceleration_available)
    {
      reference_acceleration = {0};
      if( IAS >= AIRBORNE_TRIGGER_SPEED) // not wind on the ground
	{
	  float3vector air_velocity;
	  air_velocity[NORTH] = ahrs.get_north() * TAS;
	  air_velocity[EAST]  = ahrs.get_east()  * TAS;
	  float3vector rotation = ahrs.get_body2nav() * gyro;
	  reference_acceleration = rotation.vector_multiply( air_velocity);
	  float along = CLIP( TAS_rate, -5.0f, 5.0f);
	  reference_acceleration[NORTH] += ahrs.get_north() * along;
	  reference_acceleration[EAST]  += ahrs.get_east()  * along;
	  reference_acceleration[DOWN] = ZERO;
	}
      else if( airborne_detector.is_airborne()) // pitot dead or blocked
	reference_valid = false;
    }

  ahrs.set_GNSS_acceleration_valid( GNSS_acceleration_available);
  ahrs.set_reference_acceleration_valid( reference_valid);
  ahrs.update(
      gyro, acc,
      mag,
      x_mag,
      x_mag_valid,
      reference_acceleration,
    GNSS_heading,
    GNSS_fix_type == (SAT_FIX | SAT_HEADING),
    -1.0f); // switch to GNSS-based AHRS

#if DEVELOPMENT_ADDITIONS
  ahrs_magnetic.update(
          gyro, acc,
          mag,
          x_mag,
          x_mag_valid,
          GNSS_acceleration,
        GNSS_heading,
        GNSS_fix_type == (SAT_FIX | SAT_HEADING),
        TAS);
#endif
  float3vector heading_vector;
  heading_vector[NORTH] = ahrs.get_north ();
  heading_vector[EAST]  = ahrs.get_east  ();
  heading_vector[DOWN]  = ahrs.get_down  ();

  // without a fix the ground speed is zero and "wind" would be our own
  // airspeed, reversed: keep the last wind instead
  // a dead or blocked pitot reads (almost) zero in flight and does the same
  bool airspeed_plausible = not( airborne_detector.is_airborne() && (IAS < 10.0f));
  if( (GNSS_fix_type != 0) && airspeed_plausible)
    {
      internal_wind_observer.process_at_100_Hz( GNSS_velocity_3d - heading_vector * TAS);
      user_wind_observer.process_at_100_Hz( GNSS_velocity_3d - heading_vector * TAS);
    }

  variometer.update_at_100Hz (
      GNSS_velocity_3d,
      ahrs.get_nav_acceleration (),
      heading_vector,
      GNSS_negative_altitude,
      atmosphere.get_negative_pressure_altitude(),
      atmosphere.get_TAS_from_IAS_by_pressure( IAS), // kinetic energy needs the true airspeed
      internal_wind_observer.get_speed_compensator_wind(),
      (GNSS_fix_type != 0)
      );
}

void navigator_t::update_GNSS_data (const D_GNSS_coordinates_t &coordinates)
{
  GNSS_fix_type = coordinates.sat_fix_type & 0x03;
  if( (GNSS_fix_type & SAT_FIX) == 0) // a heading alone gives no position or velocity
    GNSS_fix_type = SAT_FIX_NONE;

  if (GNSS_fix_type == SAT_FIX_NONE) // presently no GNSS fix
    {
      GNSS_velocity_3d = { 0 };
      GNSS_acceleration = { 0 };
      GNSS_heading = ZERO;
      GNSS_negative_altitude = ZERO;
      GNSS_speed_accuracy = 1000.0f; // mark as REALLY bad
      GNSS_speed = ZERO;
      GNSS_track = ZERO;
      old_GNSS_timestamp_ms = INVALID; // mark as "invalid"
      GNSS_acceleration_available = false;
    }
  else
    {
      // compute time since last sample has been recorded
      int32_t day_time_ms = coordinates.hour * 3600000
	  + coordinates.minute * 60000 + coordinates.second * 1000
	  + coordinates.nano / 1000000; // ns -> ms , see uBlox documentation. nano is SIGNED !

      if (old_GNSS_timestamp_ms != INVALID)
	{
	  float delta_t = (float) (day_time_ms - old_GNSS_timestamp_ms) * 0.001f;

	  if (delta_t > 0.001f) // avoid dividing by zero below
	    {
	      // use the last and the present velocity measurement to evaluate the acceleration
	      GNSS_acceleration[NORTH] = (coordinates.velocity[NORTH] - GNSS_velocity_3d[NORTH] ) / delta_t;
	      GNSS_acceleration[EAST] = (coordinates.velocity[EAST] - GNSS_velocity_3d[EAST] ) / delta_t;
	      GNSS_acceleration_available = true;
	    }
	}
      GNSS_velocity_3d = coordinates.velocity;
      GNSS_speed = SQRT( SQR( coordinates.velocity[NORTH]) + SQR( coordinates.velocity[EAST]));
      GNSS_track = ATAN2( coordinates.velocity[EAST], coordinates.velocity[NORTH]);
      GNSS_heading = coordinates.relPosHeading;
      GNSS_negative_altitude = -coordinates.GNSS_MSL_altitude;
      GNSS_speed_accuracy = coordinates.speed_acc;

      old_GNSS_timestamp_ms = day_time_ms; // remember last acquisition time
    }
}

// to be called at 10 Hz
bool navigator_t::update_at_10Hz ()
{
  atmosphere.update_density( -GNSS_negative_altitude, GNSS_fix_type > 0);

  vario_integrator.update (variometer.get_active_vario(), // here because of the update rate 10Hz
			   ahrs.get_euler ().yaw,
			   ahrs.get_circling_state ());

  bool landing_detected_here=false;

  if( GNSS_fix_type > 0)
    {
      if( not( airborne_detector.is_airborne() && (IAS < 10.0f))) // pitot dead or blocked
	{
	  internal_wind_observer.process_at_10_Hz( ahrs);
	  user_wind_observer.process_at_10_Hz( ahrs);
	}

      unsigned airborne_criteria_fulfilled = 0;
      if( abs( variometer.get_speed_compensation_GNSS()) > AIRBORNE_TRIGGER_SPEED_COMP)
	++ airborne_criteria_fulfilled;

      if( GNSS_velocity_3d.abs() > AIRBORNE_TRIGGER_SPEED)
	++ airborne_criteria_fulfilled;

      if( IAS > AIRBORNE_TRIGGER_SPEED)
	++ airborne_criteria_fulfilled;

      bool was_airborne = airborne_detector.is_airborne();
      airborne_detector.report_to_be_airborne( airborne_criteria_fulfilled);
      // The density measurement is fed on the ground as well. Drop that at
      // take-off: after hours of waiting the pressure has changed, and the first
      // measurement of the flight was off by up to 6 %
      if( airborne_detector.is_airborne() && not was_airborne && variometer.GNSS_altitude_is_current())
	atmosphere.initialize( variometer.get_filtered_GNSS_altitude());
      if( airborne_detector.detect_just_landed())
	landing_detected_here = true;

      if( airborne_detector.is_airborne() && variometer.GNSS_altitude_is_current())
	atmosphere.air_density_metering(
	    air_pressure_resampler_100Hz_10Hz.get_output(),
	    variometer.get_filtered_GNSS_altitude());
    }

  return landing_detected_here;
}

//! copy all navigator data into output_data structure
void navigator_t::report_data( state_vector_t &d)
{
    d.TAS 			= TAS_averager.get_output();
    d.IAS 			= IAS_averager.get_output();
    d.ground_speed		= get_GNSS_speed();
    d.ground_track		= get_GNSS_track();

    d.euler			= ahrs.get_euler();
    d.q				= ahrs.get_attitude();

    d.vario			= variometer.get_active_vario(); // todo pick one vario
    d.vario_average		= vario_integrator.get_output();

    d.user_wind 		= user_wind_observer.get_instant_value();
    d.user_wind_average		= user_wind_observer.get_average_value();

    d.effective_vertical_acceleration
				= variometer.get_effective_vertical_acceleration();

    if( airborne_detector.is_airborne())
      d.flight_mode 		= ahrs.get_circling_state();
    else
      d.flight_mode		= ON_GROUND;

    d.turn_rate			= ahrs.get_turn_rate();
    d.slip_angle		= ahrs.getSlipAngle();
    d.pitch_angle		= ahrs.getPitchAngle();
    d.G_load			= ahrs.get_G_load();
    d.pressure_altitude		= - atmosphere.get_negative_pressure_altitude();
    d.magnetic_disturbance	= ahrs.getMagneticDisturbance();
    d.air_density		= atmosphere.get_density();
    d.nav_induction 	= ahrs.get_nav_induction();

#if DEVELOPMENT_ADDITIONS
    d.vario_pressure		= variometer.get_vario_pressure();
    d.speed_compensation_TAS 	= variometer.get_speed_compensation_IAS();
    d.vario_uncompensated_GNSS 	= variometer.get_vario_uncompensated_GNSS();
    d.speed_compensation_GNSS 	= variometer.get_speed_compensation_GNSS();

    d.QFF			= atmosphere.get_QFF();
    d.satfix			= GNSS_fix_type;
    d.nav_correction		= ahrs.get_nav_correction();
    d.gyro_correction		= ahrs.get_gyro_correction();
    d.nav_acceleration_gnss 	= ahrs.get_nav_acceleration();

    d.euler_magnetic		= ahrs_magnetic.get_euler();
    d.q_magnetic		= ahrs_magnetic.get_attitude();
    d.nav_acceleration_mag 	= ahrs_magnetic.get_nav_acceleration();
    d.nav_induction_mag 	= ahrs_magnetic.get_nav_induction();

    d.body_acc 			= get_body_acceleration();
    d.body_gyro 		= get_body_gyro();

    d.HeadingDifferenceAhrsDgnss = ahrs.getHeadingDifferenceAhrsDgnss();
    d.instant_wind		= internal_wind_observer.get_measurement();
    d.headwind 			= internal_wind_observer.get_headwind();
    d.crosswind			= internal_wind_observer.get_crosswind();
    d.inst_wind_corrected_N	= internal_wind_observer.get_corrected_wind()[NORTH];
    d.inst_wind_corrected_E	= internal_wind_observer.get_corrected_wind()[EAST];
    for( unsigned i=0; i<3; ++i)
      d.speed_compensation[i]  	= variometer.get_speed_compensation(i);
    d.cross_acc_correction 	= ahrs_magnetic.get_cross_acc_correction();
    d.vario_wind_N		= internal_wind_observer.get_speed_compensator_wind()[NORTH];
    d.vario_wind_E		= internal_wind_observer.get_speed_compensator_wind()[EAST];
    d.body_induction		= ahrs.getBodyInduction();
    d.body_induction_error	= ahrs.getBodyInductionError();
    d.gyro_correction_power	= ahrs.getGyro_correction_Power();
    d.expected_nav_induction	= ahrs.get_expected_nav_induction();
#endif
}
