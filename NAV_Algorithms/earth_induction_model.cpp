#include "earth_induction_model.h"

ROM int16_t earth_induction_model_t::field_direction[INDUCTION_GRID_LATITUDES][INDUCTION_GRID_LONGITUDES][3]=
{
#include "earth_induction_table.inc"
};

induction_values earth_induction_model_t::get_induction_data_at( double latitude, double longitude)
{
  induction_values retv={ 0.0, 0.0, false};

  // written this way to refuse NaN, too
  if( not( (latitude >= -90.0) && (latitude <= 90.0) && (longitude >= -180.0) && (longitude <= 180.0)))
    return retv;

  float y = (float) (latitude + 90.0) / INDUCTION_GRID_DEGREES;
  float x = (float) (longitude + 180.0) / INDUCTION_GRID_DEGREES;
  int i = (int) y;
  int j = (int) x;
  if( i > INDUCTION_GRID_LATITUDES - 2)
    i = INDUCTION_GRID_LATITUDES - 2;
  if( j > INDUCTION_GRID_LONGITUDES - 2)
    j = INDUCTION_GRID_LONGITUDES - 2;
  float fy = y - i;
  float fx = x - j;

  float v[3]; // bilinear interpolation of the vector: no angle wrap-around problems
  for( int k = 0; k < 3; ++k)
    v[k] = (field_direction[i][j][k]     * (1.0f - fx) + field_direction[i][j+1][k]   * fx) * (1.0f - fy)
         + (field_direction[i+1][j][k]   * (1.0f - fx) + field_direction[i+1][j+1][k] * fx) * fy;

  retv.declination = ATAN2( v[1], v[0]) * (float) (180.0 / M_PI);
  retv.inclination = ATAN2( v[2], SQRT( v[0]*v[0] + v[1]*v[1])) * (float) (180.0 / M_PI);
  retv.valid = true;
  return retv;
}

earth_induction_model_t earth_induction_model; //!< one singleton object of this type
