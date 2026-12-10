// Regression tests for the Larus algorithm library.
// Runs on the host and, via QEMU, on a Cortex-M4F (see tests/Makefile).
// Returns 0 if all checks pass.

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <fenv.h>

#include "embedded_math.h"
#include "float3matrix.h"
#include "quaternion.h"
#include "NAV_tuning_parameters.h" // Linear_Least_Square_Fit.h needs it but does not include it
#include "Linear_Least_Square_Fit.h"
#include "ascii_support.h"
#include "pt2.h"
#include "earth_induction_model.h"
#include "NMEA_format.h"
#include "persistent_data.h"
#include "generic_CAN_driver.h"
#include "abstract_EEPROM_storage.h"
#include "flexible_log_file.h"
#include "microphone_analysis.h"
#include "AHRS.h"
#include "atmosphere.h"
#include "compass_calibrator_3D.h"
#include "sensor_orientation_setup.h"
#include "organizer.h"

// ---- environment stubs --------------------------------------------------
EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> permanent_data_file;
static unsigned flash_words_left = 0xffffffffu;
static unsigned unlocked_flash_writes = 0; // synchronized flash writes done without holding the EEPROM lock
void FLASH_write( uint32_t * dest, uint32_t * source, unsigned n_words, bool synchronized)
{
  if( synchronized && stub_lock_depth() == 0)
    ++unlocked_flash_writes;
  for( unsigned i = 0; i < n_words && flash_words_left > 0; ++i, --flash_words_left) // power cut
    memcpy( dest + i, source + i, sizeof( uint32_t)); // no aliasing assumptions
}

static uint32_t log_buffer[512];
static unsigned log_words = 0;
bool write_block( uint32_t * begin, uint32_t size_words)
{
  memcpy( log_buffer + log_words, begin, size_words * sizeof( uint32_t));
  log_words += size_words;
  return true;
}

class test_log_file_t : public flexible_log_file_t
{
public:
  test_log_file_t( void) : flexible_log_file_t( log_buffer, 512) {}
  bool open( char *) { return true; }
  bool close( void) { return true; }
};

// persistent_data.cpp and AHRS.cpp link against these, the sensor firmware provides them
// simulated parameter store: empty and not writable unless a test enables it
static float fake_value[256];
static bool fake_present[256], fake_writable;
bool read_EEPROM_value( EEPROM_PARAMETER_ID id, float &value) // true = parameter missing
{
  if( not fake_present[ (uint8_t)id])
    return true;
  value = fake_value[ (uint8_t)id];
  return false;
}
bool write_EEPROM_value( EEPROM_PARAMETER_ID id, float value)
{
  if( not fake_writable)
    return false;
  fake_present[ (uint8_t)id] = true;
  fake_value[ (uint8_t)id] = value;
  return true;
}
static float baselength_override = NAN; // NaN: use the default
static const float * vario_tc_override;

uint32_t system_state; // the firmware provides these two
void signal_logger_event( uint32_t) {}

float configuration( EEPROM_PARAMETER_ID id)
{
  if( ( id == QNH_OFFSET || id == PITOT_OFFSET || id == PITOT_SPAN
        || id == ANT_SLAVE_DOWN || id == ANT_SLAVE_RIGHT)
      && fake_present[ (uint8_t)id])
    return fake_value[ (uint8_t)id];
  if( ( id == SENS_TILT_ROLL || id == SENS_TILT_PITCH || id == SENS_TILT_YAW)
      && fake_present[ (uint8_t)id])
    return fake_value[ (uint8_t)id];
  if( id == VARIO_TC && vario_tc_override)
    return *vario_tc_override;
  if( id == ANT_BASELENGTH && baselength_override == baselength_override)
    return baselength_override;
  const persistent_data_t * parameter = find_parameter_from_ID( id);
  return parameter ? parameter->default_value : 0.0f;
}
static magnetic_calculation_data_t mag_calculation_data;
compass_calibrator_3D_t compass_calibrator_3D( mag_calculation_data);
compass_calibrator_3D_t external_compass_calibrator_3D( mag_calculation_data);
void trigger_compass_calibrator_3D_calculation( bool) {}

// ---- test helpers --------------------------------------------------------
static unsigned checks = 0, failures = 0;
static void check( bool ok, const char * what)
{
  ++checks;
  if( ! ok)
    {
      ++failures;
      printf( "FAIL: %s\n", what);
    }
}

// ---- tests ---------------------------------------------------------------
static void test_eeprom_file_system( void)
{
  static uint32_t storage[256];
  memset( storage, 0xff, sizeof storage);
  permanent_data_file.set_memory_to_existing_data( storage, storage + 256);

  float calibration[6] = { 0.01f, 1.01f, -0.02f, 0.99f, 0.03f, 1.02f };
  check( permanent_data_file.store_data( ACCELEROMETER_CALIBRATION, 6, calibration) != 0, "EEPROM: store data file");
  check( permanent_data_file.store_data( BOARD_ID, (uint8_t)42), "EEPROM: store direct value");
  calibration[0] = 0.5f; // newer version of the same entry
  check( permanent_data_file.store_data( ACCELEROMETER_CALIBRATION, 6, calibration) != 0, "EEPROM: store update");
  check( unlocked_flash_writes == 0, "EEPROM: store_data holds the lock while writing flash");
  check( stub_lock_depth() == 0, "EEPROM: store_data releases the lock again");

  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> after_reboot;
  check( after_reboot.set_memory_to_existing_data( storage, storage + 256), "EEPROM: consistent after reboot");
  float read_back[6] = { 0 };
  check( after_reboot.retrieve_data( ACCELEROMETER_CALIBRATION, 6, read_back)
	 && memcmp( read_back, calibration, sizeof calibration) == 0, "EEPROM: newest data file read back");
  uint8_t board_id = 0;
  check( after_reboot.retrieve_data( BOARD_ID, board_id) && board_id == 42, "EEPROM: direct value read back");
  check( ! after_reboot.retrieve_data( MAG_SENSOR_XFER_MATRIX, 12, read_back), "EEPROM: missing entry reported");

  storage[2] ^= 0x00000001; // corrupt the first data file
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> corrupted;
  corrupted.set_memory_to_existing_data( storage, storage + 256);
  check( corrupted.retrieve_data( ACCELEROMETER_CALIBRATION, 6, read_back), "EEPROM: newer entry still valid after corrupting an older one");
}

// corrupted flash must neither hang the boot nor make the EEPROM code leave its area
static void test_eeprom_broken_chains( void)
{
  static uint32_t storage[512]; // area: the first 16 words, zeros behind it
  EEPROM_file_system_node * nodes = (EEPROM_file_system_node *)storage;

  // a node whose size points behind the area
  memset( storage, 0, sizeof storage);
  memset( storage, 0xff, 16 * sizeof( uint32_t));
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> fs;
  fs.set_memory_to_existing_data( storage, storage + 16);
  fs.store_data( BOARD_ID, (uint8_t)42);
  nodes[0].size = 200;
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> oversized;
  check( ! oversized.set_memory_to_existing_data( storage, storage + 16), "EEPROM: node behind the area reported");
  check( oversized.get_remaining_space_words() == 0 && ! oversized.store_data( BOARD_ID, (uint8_t)1),
	 "EEPROM: no writes behind the area");

  // size 0 (the old walk looped forever)
  memset( storage, 0xff, 16 * sizeof( uint32_t));
  nodes[0].id = BOARD_ID;
  nodes[0].size = 0;
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> broken;
  check( ! broken.set_memory_to_existing_data( storage, storage + 16), "EEPROM: node size 0 reported");
}

static void test_log_record_headers( void)
{
  test_log_file_t log;
  uint32_t data[3] = { 1, 2, 3 };
  log_words = 0;
  log.append_record( (flexible_log_file_record_type)7, data, 3);
  check( flexible_log_file_t::verify_record_get_size( log_buffer[0]) == 3, "log: record size");
  check( flexible_log_file_t::verify_record_get_size( log_buffer[0] ^ 0x00010000) == 0, "log: corrupted CRC rejected");

  static uint32_t long_data[300]; // more than 254 words -> extended record
  log_words = 0;
  log.append_record( EEPROM_FILE, long_data, 300);
  check( flexible_log_file_t::verify_record_get_size( log_buffer[0]) == 255, "log: extended record marker");
  check( flexible_log_file_t::verify_extended_record_get_size( log_buffer[0], log_buffer[1], log_buffer[2]) == 300, "log: extended record size");
  check( log_buffer[1] == EEPROM_FILE, "log: extended record id");
}

static void test_quaternion( void)
{
  const float angles[][3] = { { 0.1f, -0.2f, 0.3f }, { -1.0f, 0.5f, 2.5f }, { 0.0f, 0.0f, -3.0f } };
  for( auto &a : angles)
    {
      quaternion<float> q;
      q.from_euler( a[0], a[1], a[2]);
      eulerangle<float> e = q;
      check( fabsf( e.roll - a[0]) < 1e-5f && fabsf( e.pitch - a[1]) < 1e-5f && fabsf( e.yaw - a[2]) < 1e-5f,
	     "quaternion: euler round trip");

      float3matrix m;
      q.get_rotation_matrix( m);
      quaternion<float> q2;
      q2.from_rotation_matrix( m);
      eulerangle<float> e2 = q2;
      check( fabsf( e2.roll - a[0]) < 1e-4f && fabsf( e2.pitch - a[1]) < 1e-4f && fabsf( e2.yaw - a[2]) < 1e-4f,
	     "quaternion: rotation matrix round trip");
    }
}

static void test_normalize( void)
{
  float3vector v;
  v[0] = 3.0f; v[1] = 0.0f; v[2] = -4.0f;
  v.normalize();
  check( fabsf( v[0] - 0.6f) < 1e-6f && v[1] == 0.0f && fabsf( v[2] + 0.8f) < 1e-6f, "normalize: vector");

  float3vector zero;
  zero[0] = zero[1] = zero[2] = 0.0f;
  zero.normalize();
  check( zero[0] == 0.0f && zero[1] == 0.0f && zero[2] == 0.0f, "normalize: zero vector stays zero");

  quaternion<float> q;
  q[0] = 2.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
  q.normalize();
  check( fabsf( q[0] - 1.0f) < 1e-6f, "normalize: quaternion");

  q[0] = q[1] = q[2] = q[3] = 0.0f;
  q.normalize();
  check( q[0] == 1.0f && q[1] == 0.0f && q[2] == 0.0f && q[3] == 0.0f, "normalize: zero quaternion becomes identity");
}

static void test_least_square_fit( void)
{
  linear_least_square_fit<float> fit;
  for( int i = 0; i < 20; ++i)
    fit.add_value( (float)i, 3.0f + 0.5f * (float)i); // y = 3 + 0.5 x
  linear_least_square_result<float> r;
  check( fit.evaluate( r), "least squares: evaluation possible");
  check( fabsf( r.y_offset - 3.0f) < 1e-4f && fabsf( r.slope - 0.5f) < 1e-5f, "least squares: exact line recovered");
}

static void test_ascii_formatting( void)
{
  // values that are formatted identically with truncation and with rounding
  struct { float value; unsigned decimals; const char * expected; } cases[] =
    { { 3.5f, 1, "3.5" }, { -12.5f, 1, "-12.5" }, { 0.25f, 2, "0.25" }, { 1013.25f, 2, "1013.25" }, { 42.0f, 3, "42.000" } };
  for( auto &c : cases)
    {
      char buffer[32];
      char * p = buffer;
      to_ascii_n_decimals( c.value, c.decimals, p);
      *p = 0;
      check( strcmp( buffer, c.expected) == 0, "ascii: to_ascii_n_decimals");
    }
}

static void test_format_integer( void)
{
  const int32_t values[] = { 0, 7, -7, 10, 100, -1005, 2147483647, -2147483647 - 1 };
  for( int32_t value : values)
    {
      char buffer[16], expected[16];
      char *end = buffer;
      format_integer( end, value);
      snprintf( expected, sizeof( expected), "%ld", (long)value);
      check( strcmp( buffer, expected) == 0 && end == buffer + strlen( expected), "format_integer: same as printf");
    }
}

static void test_PLARS_bugs( void)
{
  // bugs factor 1.0 .. 1.5 is sent as percent 0 .. 50
  struct { float factor; const char * expected; } cases[] =
    { { 1.0f, "BUGS,0.00*" }, { 1.10f, "BUGS,10.00*" }, { 1.235f, "BUGS,23.50*" }, { 1.5f, "BUGS,50.00*" },
      { 0.9f, "BUGS,0.00*" }, { 2.0f, "BUGS,50.00*" } };
  for( auto &c : cases)
    {
      char buffer[64];
      char * p = buffer;
      format_PLARS( c.factor, BUGS, p);
      *p = 0;
      check( strncmp( buffer, "$PLARS,L,", 9) == 0 && strstr( buffer, c.expected) != 0, "PLARS: BUGS percent");
    }
  char buffer[64];
  char * p = buffer;
  format_PLARS( 1.7f, BALLAST, p);
  *p = 0;
  check( strstr( buffer, "BAL,1.000*") != 0, "PLARS: ballast clipped");
}

// the lookup before the whole-name match: any parameter name that starts the line
static const persistent_data_t * find_parameter_by_prefix( const char * line)
{
  for( unsigned i = 0; i < PERSISTENT_DATA_ENTRIES; ++i)
    if( 0 == strncmp( PERSISTENT_DATA[i].mnemonic, line, strlen( PERSISTENT_DATA[i].mnemonic)))
      return PERSISTENT_DATA + i;
  return 0;
}

static void test_parameter_names( void)
{
  const char * separators[] = { "", " = 2.5", "=2.5", "\t= 2.5", "\r\n", "\n" };
  bool all_found = true, same_as_before = true, longer_rejected = true;
  for( unsigned i = 0; i < PERSISTENT_DATA_ENTRIES; ++i)
    {
      const persistent_data_t * parameter = PERSISTENT_DATA + i;
      char line[64];
      for( auto separator : separators)
	{
	  snprintf( line, sizeof line, "%s%s", parameter->mnemonic, separator);
	  if( find_parameter_from_name( line) != parameter)
	    all_found = false;
	  if( find_parameter_from_name( line) != find_parameter_by_prefix( line))
	    same_as_before = false;
	}
      const char * suffixes[] = { "x", "_2", "-a", "0 = 1" };
      for( auto suffix : suffixes)
	{
	  snprintf( line, sizeof line, "%s%s", parameter->mnemonic, suffix);
	  if( find_parameter_from_name( line) == parameter)
	    longer_rejected = false;
	}
    }
  check( all_found, "parameter names: every table entry found");
  check( same_as_before, "parameter names: same result as the former prefix match for all table entries");
  check( longer_rejected, "parameter names: a longer name does not match a shorter parameter");
  char unknown[] = "Unknown_Param = 1";
  check( find_parameter_from_name( unknown) == 0, "parameter names: unknown name");
}

static void test_CAN_packet_compare( void)
{
  const CANpacket a( 0x120, 4, 0x1122334455667788ull);
  CANpacket b( 0x120, 4, 0x9999999955667788ull); // differs only behind the DLC
  check( a == b, "CAN: compare only the first dlc bytes");
  b.data_b[3] ^= 1;
  check( ! (a == b), "CAN: data difference found");
  check( ! (a == CANpacket( 0x121, 4, 0x1122334455667788ull)), "CAN: id difference found");

  // DLC above 8 must not read behind the data (run with -fsanitize=address to see it)
  const CANpacket c( 0x120, 15, 0x1122334455667788ull), d( 0x120, 15, 0x1122334455667788ull);
  check( c == d, "CAN: DLC above 8 compares 8 bytes");
  check( ! (c == CANpacket( 0x120, 15, 0x1122334455667789ull)), "CAN: DLC above 8 finds a difference");
}

// a sensor at rest on the ground measures only the earth rotation, which
// the AHRS removes: without leveling or heading reference input the
// attitude must not drift (update_blind() with no magnetic induction)
static float AHRS_heading_drift_at_rest( float latitude_deg, float heading_deg, float seconds)
{
  const float latitude = latitude_deg * M_PI_F / 180.0f;
  AHRS_type ahrs( 0.01f);
  ahrs.set_earth_rotation( latitude);
  ahrs.set_from_euler( 0.0f, 0.0f, heading_deg * M_PI_F / 180.0f);

  // earth rotation in NED: points north and up
  float3vector earth_rotation_nav;
  earth_rotation_nav[NORTH] = OMEGA_EARTH * COS( latitude);
  earth_rotation_nav[EAST]  = ZERO;
  earth_rotation_nav[DOWN]  = - OMEGA_EARTH * SIN( latitude);
  float3vector gyro = ahrs.get_body2nav().reverse_map( earth_rotation_nav);

  float3vector acc, mag;
  acc[DOWN] = -9.81f;
  for( unsigned i = 0; i < (unsigned)( seconds * 100.0f); ++i)
    ahrs.update_blind( gyro, acc, mag, 0.0f);

  float drift = ahrs.get_euler().yaw - heading_deg * M_PI_F / 180.0f;
  return fabsf( drift) * 180.0f / M_PI_F;
}

static void test_AHRS_earth_rotation( void)
{
  // 2 * OMEGA_EARTH * sin( 50 deg) would give 3.8 deg in 10 minutes
  check( AHRS_heading_drift_at_rest(  50.0f,  0.0f, 600.0f) < 0.05f, "AHRS: no heading drift at rest, north");
  check( AHRS_heading_drift_at_rest(  50.0f, 90.0f, 600.0f) < 0.05f, "AHRS: no heading drift at rest, east");
  check( AHRS_heading_drift_at_rest( -35.0f,  0.0f, 600.0f) < 0.05f, "AHRS: no heading drift at rest, southern hemisphere");
}

// the D-GNSS antenna base length can be set to 0 at run time (CAN)
static void test_AHRS_zero_baselength( void)
{
  bool all_finite = true;
  const float lengths[] = { 0.0f, 1.2f };
  for( float length : lengths)
    {
      baselength_override = 1.0f;
      AHRS_type ahrs( 0.01f);
      baselength_override = length;
      ahrs.tune();
      ahrs.set_from_euler( 0.1f, 0.0f, 0.5f);
      float3vector gyro, acc, mag, GNSS_acceleration;
      acc[DOWN] = -9.81f;
      for( unsigned i = 0; i < 100; ++i)
	ahrs.update( gyro, acc, mag, mag, false, GNSS_acceleration, 0.5f, true, 0.0f);
      eulerangle<float> e = ahrs.get_euler();
      if( ! ( isfinite( e.roll) && isfinite( e.pitch) && isfinite( e.yaw)))
	all_finite = false;
    }
  baselength_override = NAN;
  check( all_finite, "AHRS: D-GNSS attitude finite with base length 0");
}

// feed a sine (amplitude relative to full scale) plus tiny noise for 3 s
static microphone_record_t microphone_tone( float frequency, float amplitude, unsigned *records = 0)
{
  microphone_analysis_t analysis;
  uint32_t random = 12345;
  unsigned n_records = 0;
  for( unsigned i = 0; i < 3 * (unsigned)MIC_SAMPLE_RATE_HZ; ++i)
    {
      random = random * 1664525u + 1013904223u;
      float noise = ((float)(random >> 8) / 16777216.0f - 0.5f) * 2e-5f;
      float x = amplitude * sinf( 2.0f * (float)M_PI * frequency * (float)i / MIC_SAMPLE_RATE_HZ) + noise;
      if( analysis.update( (int32_t)( x * 2147483647.0f)))
	++n_records;
    }
  if( records)
    *records = n_records;
  return analysis.get_record();
}

static void test_microphone_analysis( void);

// the firmware traps FPU underflow and treats it as a crash
static void clear_underflow( void)
{
#ifdef __arm__
  uint32_t fpscr;
  __asm volatile( "vmrs %0, fpscr" : "=r"( fpscr));
  __asm volatile( "vmsr fpscr, %0" :: "r"( fpscr & ~0x9fu));
#else
  feclearexcept( FE_ALL_EXCEPT);
#endif
}

static bool underflow_seen( void)
{
#ifdef __arm__
  uint32_t fpscr;
  __asm volatile( "vmrs %0, fpscr" : "=r"( fpscr));
  return (fpscr & 0x08u) != 0;
#else
  return fetestexcept( FE_UNDERFLOW) != 0;
#endif
}

static void feed_noise( microphone_analysis_t &analysis, unsigned samples)
{
  static uint32_t random = 4711;
  for( unsigned i = 0; i < samples; ++i)
    {
      random = random * 1664525u + 1013904223u;
      analysis.update( (int32_t)( random & 0xffffff00u) / 256);
    }
}

static void feed_constant( microphone_analysis_t &analysis, int32_t value, unsigned samples)
{
  for( unsigned i = 0; i < samples; ++i)
    analysis.update( value);
}

// a broken microphone or data wire delivers constant samples
static void test_microphone_stuck_line( void)
{
  static const int32_t stuck[] = { 0, -1, -256, 0x7fffff00, INT32_MIN };
  bool underflow = false, reported = true;

  for( unsigned i = 0; i < sizeof( stuck) / sizeof( stuck[0]); ++i)
    for( unsigned cold = 0; cold < 2; ++cold)
      {
	microphone_analysis_t analysis;
	clear_underflow();
	if( ! cold)
	  feed_noise( analysis, 16000);
	feed_constant( analysis, stuck[i], 30 * 8000);
	underflow = underflow || underflow_seen();
	reported = reported && analysis.get_ENL() == ENL_UNSERVICEABLE
	    && (analysis.get_record().status & MIC_STATUS_NO_SIGNAL);
      }
  check( ! underflow, "microphone: constant samples cause no FPU underflow");
  check( reported, "microphone: constant samples reported as 000");

  microphone_analysis_t analysis;
  clear_underflow();
  for( unsigned i = 0; i < 20; ++i) // loose contact
    {
      feed_noise( analysis, 2000);
      feed_constant( analysis, 0, 12000);
    }
  check( ! underflow_seen(), "microphone: loose contact causes no FPU underflow");
  feed_noise( analysis, 8000);
  check( analysis.get_record().status == 0 && analysis.get_ENL() > ENL_BASELINE,
	 "microphone: works again after a stuck line");
}

static void test_microphone_analysis( void)
{
  unsigned records;
  microphone_record_t r = microphone_tone( 150.0f, 0.0f, &records);
  // 3 s = 0.5 s settling + 10 records of 250 ms
  check( records == 10, "microphone: record rate");
  check( r.ENL == ENL_BASELINE && r.status == 0, "microphone: baseline 010 without noise");

  {
    microphone_analysis_t analysis;
    for( unsigned i = 0; i < 8000; ++i)
      analysis.update( 0);
    check( analysis.get_ENL() == ENL_UNSERVICEABLE
	   && (analysis.get_record().status & MIC_STATUS_NO_SIGNAL), "microphone: no signal reported as 000");
  }

  r = microphone_tone( ENL_CENTER_FREQUENCY_HZ, 0.05012f); // -26 dBFS
  check( r.ENL >= 890 && r.ENL <= 910, "microphone: ENL calibration point");
  check( fabsf( r.ENL_band_dBFS + 26.0f) < 0.5f, "microphone: ENL band level");
  check( microphone_tone( ENL_CENTER_FREQUENCY_HZ, 0.5f).ENL == ENL_MAXIMUM, "microphone: ENL saturates at 999");

  // bell shaped sensitivity around the center frequency
  unsigned enl_center = microphone_tone( 150.0f, 0.03f).ENL;
  unsigned enl_50 = microphone_tone( 50.0f, 0.03f).ENL;
  unsigned enl_400 = microphone_tone( 400.0f, 0.03f).ENL;
  unsigned enl_2000 = microphone_tone( 2000.0f, 0.03f).ENL;
  check( enl_center > 2 * enl_50 && enl_center > 2 * enl_400 && enl_400 > enl_2000 && enl_2000 < 30,
	 "microphone: ENL band-pass");

  r = microphone_tone( 1000.0f, 0.5f); // -6 dBFS
  check( fabsf( r.broadband_dBFS + 6.0f) < 0.3f, "microphone: broadband level");
  check( fabsf( r.peak_dBFS + 6.0f) < 0.1f, "microphone: peak level");
  check( fabsf( r.band_dBFS[MIC_BAND_1KHZ] + 6.0f) < 0.3f, "microphone: 1 kHz band level");
  check( r.band_dBFS[MIC_BAND_1KHZ - 1] < -6.0f - 15.0f && r.band_dBFS[MIC_BAND_1KHZ + 1] < -6.0f - 15.0f,
	 "microphone: neighbour bands attenuated");
  check( r.record_count == 10, "microphone: record counter");

  // every band at its own center frequency, lowest and highest included
  bool all_bands_ok = true;
  for( unsigned i = 0; i < MIC_BANDS; ++i)
    {
      microphone_record_t b = microphone_tone( microphone_analysis_t::band_center_frequency( i), 0.1f); // -20 dBFS
      if( fabsf( b.band_dBFS[i] + 20.0f) > 0.3f)
	all_bands_ok = false;
    }
  check( all_bands_ok, "microphone: all third-octave bands calibrated");

  // the decimators must keep frequencies above an octave's band from
  // folding into it: 3 kHz would alias to 1 kHz at a 4 kHz rate
  r = microphone_tone( 3000.0f, 0.5f);
  check( r.band_dBFS[MIC_BAND_1KHZ] < -6.0f - 30.0f && r.band_dBFS[MIC_BAND_1KHZ - 3] < -6.0f - 30.0f,
	 "microphone: no aliasing into lower octaves");
}

void angle_format( double angle, char posc, char negc, char * &p, bool force_5_digits); // NMEA_format.cpp

static void test_input_limits( void)
{
  char buffer[40];
  char * p = buffer;
  angle_format( 47.0166666, 'N', 'S', p, false); // 47 deg 0.999996 min
  *p = 0;
  check( strcmp( buffer, "4701.00000,N") == 0, "NMEA: minutes carry");

  p = buffer;
  angle_format( -11.9999999999, 'E', 'W', p, true);
  *p = 0;
  check( strcmp( buffer, "01200.00000,W") == 0, "NMEA: degree carry");

  my_ftoa( buffer, INFINITY);
  check( strcmp( buffer, "inf") == 0, "ascii: my_ftoa(inf) ends");
  my_ftoa( buffer, NAN);
  check( strcmp( buffer, "nan") == 0, "ascii: my_ftoa(nan)");
  check( isinf( my_atof( "1e999999999")), "ascii: huge exponent ends");

  pt2<float,float> filter( INFINITY); // time constant zero
  check( isfinite( filter.respond( 1.0f)), "pt2: infinite cutoff");
  filter.tune( 0.0f);
  check( isfinite( filter.respond( 1.0f)), "pt2: zero cutoff");

  unsigned bad = 0;
  for( int i = -2000; i <= 2000; ++i)
    for( int k = 0; k < 36; ++k)
      {
	quaternion<float> q;
	q.from_euler( k * 0.1745f, (float)( M_PI / 2) + i * 1e-6f, k * 0.37f);
	eulerangle<float> e = q;
	if( ! isfinite( e.pitch))
	  ++bad;
      }
  check( bad == 0, "quaternion: pitch finite near 90 degrees");
}

static void test_induction_model( void)
{
  // reference values computed from WMM2025 (World_Magnetic_Model_design/WMM2025.COF), date 2027.5
  struct { double lat, lon; float declination, inclination; } places[] =
    { { 49.7, 8.66, 3.86f, 65.58f }, { -44.5, 170, 25.13f, -69.80f }, { 36, 140, -8.01f, 49.91f }, { 20, 77, -0.05f, 30.12f }, { 50.4, 30.5, 8.58f, 67.59f }, { -41.5, 147, 14.72f, -71.55f }, { -41.1, -71.3, 5.38f, -42.21f }, { 64, -150, 13.71f, 76.01f }, { 39, 33, 6.03f, 57.19f }, { -33, 19, -26.35f, -64.58f }, { 35, -106, 7.46f, 61.77f }, { 1.3, 103.8, 0.26f, -12.79f }, { -78, 0, -23.08f, -64.20f }, { 81, 15, 14.56f, 83.82f }, { 10, 179.9, 9.15f, 14.66f }, { 10, -179.9, 9.16f, 14.75f } };
  earth_induction_model_t model;
  for( auto &p : places)
    {
      induction_values v = model.get_induction_data_at( p.lat, p.lon);
      float d = remainderf( v.declination - p.declination, 360.0f) * cosf( p.inclination * (float)( M_PI / 180));
      check( v.valid && fabsf( d) < 0.5f, "induction model: declination (horizontal direction)");
      check( v.valid && fabsf( v.inclination - p.inclination) < 0.5f, "induction model: inclination");
    }
  check( ! model.get_induction_data_at( NAN, 0).valid, "induction model: NaN refused");
  check( model.get_induction_data_at( 90, 180).valid, "induction model: corner of the grid");
}

// power cut after every single word while a newer value is appended
static void test_eeprom_power_cut_append( void)
{
  static uint32_t storage[64];
  float old_value[3] = { 1.0f, 2.0f, 3.0f }, new_value[3] = { 4.0f, 5.0f, 6.0f };
  bool never_lost = true;
  for( unsigned cut = 0; cut <= 4; ++cut)
    {
      memset( storage, 0xff, sizeof storage);
      EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> fs;
      fs.set_memory_to_existing_data( storage, storage + 64);
      fs.store_data( MAG_SENSOR_XFER_MATRIX, 3, old_value);
      flash_words_left = cut;
      fs.store_data( MAG_SENSOR_XFER_MATRIX, 3, new_value);
      flash_words_left = 0xffffffffu;
      EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> rebooted;
      rebooted.set_memory_to_existing_data( storage, storage + 64);
      float v[3] = { 0 };
      if( ! rebooted.retrieve_data( MAG_SENSOR_XFER_MATRIX, 3, v)
	  || (memcmp( v, old_value, sizeof v) != 0 && memcmp( v, new_value, sizeof v) != 0))
	never_lost = false;
    }
  check( never_lost, "EEPROM: a power cut while appending keeps the old or the new value");
}

// power cut after every single word of a page swap: the page that is kept must hold everything
static void test_eeprom_power_cut_swap( void)
{
  static uint32_t page_0[64], page_1[64];
  float a[3] = { 1.0f, 2.0f, 3.0f }, b[3] = { 4.0f, 5.0f, 6.0f }, m[6] = { 7, 8, 9, 10, 11, 12 };
  bool complete = true;
  for( unsigned direction = 0; direction < 2; ++direction)
    for( unsigned cut = 1; cut <= 16; ++cut)
      {
	uint32_t * source = direction ? page_1 : page_0;
	uint32_t * target = direction ? page_0 : page_1;
	memset( page_0, 0xff, sizeof page_0);
	memset( page_1, 0xff, sizeof page_1);
	EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> old_fs;
	old_fs.set_memory_to_existing_data( source, source + 64);
	old_fs.store_data( SENS_TILT_ROLL, (uint8_t)42);
	old_fs.store_data( MAG_SENSOR_XFER_MATRIX, 3, a);
	old_fs.store_data( MAG_SENSOR_XFER_MATRIX, 3, b); // outdated entry, not copied
	old_fs.store_data( ACCELEROMETER_CALIBRATION, 6, m);

	EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> new_fs( (EEPROM_file_system_node *)target, (EEPROM_file_system_node *)(target + 64));
	flash_words_left = cut;
	new_fs.import_all_data( old_fs);
	flash_words_left = 0xffffffffu;

	unsigned discard = EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID>::page_to_discard( page_0, page_1, 64);
	uint32_t * kept = discard ? page_0 : page_1;
	EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> rebooted;
	rebooted.set_memory_to_existing_data( kept, kept + 64);
	float v[6] = { 0 };
	uint8_t id = 0;
	if( ! rebooted.retrieve_data( SENS_TILT_ROLL, id) || id != 42) complete = false;
	if( ! rebooted.retrieve_data( MAG_SENSOR_XFER_MATRIX, 3, v) || memcmp( v, b, 12) != 0) complete = false;
	if( ! rebooted.retrieve_data( ACCELEROMETER_CALIBRATION, 6, v) || memcmp( v, m, 24) != 0) complete = false;
      }
  check( complete, "EEPROM: a power cut during a page swap loses nothing");
}

// a stuck or dead magnetometer must not produce (and store) a calibration matrix
static float calibrate_circle( compass_calibrator_3D_t &cal, float noise, float stuck, bool &accepted, float unit = 1.0f)
{
  unsigned seed = 1;
  cal.start_learning();
  accepted = false;
  for( unsigned i = 0; i < 400; ++i)
    {
      float heading = i * 2.0f * M_PI_F / 50.0f;
      bool right = i < 200;
      float3vector expected, observed;
      expected[0] = 0.43f * COS( heading); expected[1] = -0.43f * SIN( heading); expected[2] = 0.9f + 0.2f * SIN( 3.0f * heading); // bank and pitch vary while circling
      for( unsigned a = 0; a < 3; ++a)
	{
	  seed = seed * 1103515245u + 12345u;
	  float n = noise * (((seed >> 8) & 1023) / 512.0f - 1.0f);
	  observed[a] = unit * ((stuck != 0.0f ? stuck * (a + 1) : expected[a]) + n);
	}
      float yaw = heading; while( yaw > M_PI_F) yaw -= 2.0f * M_PI_F;
      if( cal.learn( observed, expected, yaw, right, 1.0f / (i + 1), 0.0f))
	{
	  accepted = cal.calculate();
	  break;
	}
    }
  float largest = 0.0f;
  const float * p = cal.get_current_parameters();
  for( unsigned k = 0; p != 0 && k < 12; ++k)
    if( ! (fabsf( p[k]) <= largest))
      largest = fabsf( p[k]);
  return largest;
}

static void test_compass_weak_field( void)
{
  // magnetometer unit of 55 uT in a 22 uT field with 40 uT hard iron
  float p[12] = { 1.9f, 2.9f, 0.0f, 0.0f,  -1.8f, 0.0f, 2.5f, 0.0f,  0.3f, 0.0f, 0.0f, 2.5f };
  check( compass_calibrator_3D_t::is_plausible( p), "compass: weak field with hard iron is accepted");
  p[1] = 400.0f;
  check( ! compass_calibrator_3D_t::is_plausible( p), "compass: absurd gain is rejected");
}

static void test_compass_degenerate( void)
{
  const float noise[] = { 0.0f, 0.0f, 0.0f, 0.001f, 0.001f };
  const float stuck[] = { 0.3f, -0.4f, 0.17f, 0.2f, 1e-6f }; // the last one is a dead sensor
  for( unsigned k = 0; k < 5; ++k)
    {
      compass_calibrator_3D_t * cal = new compass_calibrator_3D_t( mag_calculation_data);
      bool accepted;
      calibrate_circle( *cal, noise[k], stuck[k], accepted);
      check( ! accepted && ! cal->available(), "compass: degenerate measurement is rejected");
      delete cal;
    }
  compass_calibrator_3D_t * cal = new compass_calibrator_3D_t( mag_calculation_data);
  bool accepted;
  float largest = calibrate_circle( *cal, 0.005f, 0.0f, accepted);
  check( accepted && largest < 1.2f, "compass: healthy measurement is accepted");
  float old_parameters[12];
  memcpy( old_parameters, cal->get_current_parameters(), sizeof( old_parameters));
  calibrate_circle( *cal, 0.0f, 0.3f, accepted);
  check( ! accepted && 0 == memcmp( old_parameters, cal->get_current_parameters(), sizeof( old_parameters)),
	 "compass: stuck sensor keeps the old calibration");
  delete cal;
}

// the external CAN magnetometer delivers uTesla, not unit vectors
static void test_compass_noisy_dead_sensor( void)
{
  const float noise[] = { 0.01f, 0.02f, 0.05f };
  unsigned accepted_count = 0;
  compass_calibrator_3D_t * cal = new compass_calibrator_3D_t( mag_calculation_data);
  for( unsigned k = 0; k < 3; ++k)
    for( unsigned run = 0; run < 20; ++run)
      {
	bool accepted;
	calibrate_circle( *cal, noise[k], 0.2f, accepted);
	accepted_count += accepted;
      }
  check( accepted_count == 0, "compass: stuck sensor with noise is rejected");
  bool accepted;
  calibrate_circle( *cal, 0.03f, 0.0f, accepted);
  check( accepted, "compass: healthy but noisy measurement is accepted");
  delete cal;
}

static void test_compass_external( void)
{
  bool accepted;
  calibrate_circle( external_compass_calibrator_3D, 0.005f, 0.0f, accepted, 48.0f);
  check( accepted, "external compass: healthy measurement in uTesla is accepted");
  check( accepted && compass_calibrator_3D_t::is_plausible( external_compass_calibrator_3D.get_current_parameters(),
	 compass_calibrator_3D_t::EXTERNAL_FIELD_UNIT), "external compass: stored matrix is accepted at boot");
  calibrate_circle( external_compass_calibrator_3D, 0.0f, 0.3f, accepted, 48.0f);
  check( ! accepted, "external compass: stuck sensor is rejected");
}

// the external sensor drops out after a turn: the internal one has to deliver
// the present field, not the one of long ago
static void test_external_magnetometer_dropout( void)
{
  AHRS_type * ahrs = new AHRS_type( 0.01f);
  float3vector acc, gyro, still, mag, external, nothing;
  acc[2] = -9.81f;
  mag[0] = 0.45f, mag[2] = 0.9f;
  external[1] = -22.0f, external[2] = 43.0f;
  check( external_compass_calibrator_3D.is_measured(), "dropout test: external compass calibrated");
  ahrs->attitude_setup( acc, mag);
  gyro[2] = 0.5f * M_PI_F / 2.0f; // 90 degrees in 2 s
  for( unsigned i = 1; i <= 200; ++i)
    {
      float angle = 0.5f * M_PI_F * (float)i / 200.0f;
      mag[0] = 0.45f * cosf( angle), mag[1] = -0.45f * sinf( angle);
      ahrs->update( gyro, acc, mag, external, true, nothing, 0.0f, false, -1.0f);
    }
  float3vector disturbed = mag;
  disturbed[0] += 0.3f; // a single disturbed reading, then the sensor drops out
  ahrs->update( still, acc, disturbed, external, true, nothing, 0.0f, false, -1.0f);
  ahrs->update( still, acc, mag, external, false, nothing, 0.0f, false, -1.0f);
  float3vector difference = ahrs->getBodyInduction() - compass_calibrator_3D.calibrate( mag);
  check( difference.abs() < 0.05f, "external magnetometer: dropout falls back to the present field");
  delete ahrs;
}

// stalled IMU: no frozen wind, speed and track directly from the receiver
static void test_slow_sentences_without_computations( void)
{
  measurement_data_t m = {};
  D_GNSS_coordinates_t c = {};
  state_vector_t d = {};
  c.sat_fix_type = SAT_FIX;
  c.velocity[EAST] = 20.0f; // eastbound, 38.9 knots
  d.ground_speed = 50.0f;   // frozen result of the computations
  static string_buffer_t buffer;
  buffer.length = 0;
  format_NMEA_string_slow( m, c, d, "1.0", buffer, false);
  buffer.string[buffer.length] = 0;
  check( strstr( buffer.string, "$PLARW") == 0, "stalled IMU: no average wind");
  check( strstr( buffer.string, ",38.9,90.0,") != 0, "stalled IMU: speed and track of the receiver");
}

// a second receiver can deliver a heading while there is no position fix; the
// time of day is rounded, not cut off (receivers report e.g. 99.68 ms)
static void test_heading_without_fix_and_time_rounding( void)
{
  measurement_data_t m = {};
  D_GNSS_coordinates_t c = {};
  state_vector_t d = {};
  c.hour = 12, c.minute = 34, c.second = 56;
  c.sat_fix_type = SAT_HEADING;
  c.nano = 99680000;
  static string_buffer_t buffer;
  buffer.length = 0;
  format_NMEA_string_slow( m, c, d, "1.0", buffer, true);
  buffer.string[buffer.length] = 0;
  check( strstr( buffer.string, "$PLARW") == 0, "heading without fix: no average wind");
  check( strstr( buffer.string, "$GPRMC,123456.10,V") != 0, "time of day rounded to 1/100 s");
  c.sat_fix_type = SAT_FIX;
  c.nano = 999999999; // never into the next second
  buffer.length = 0;
  format_NMEA_string_slow( m, c, d, "1.0", buffer, true);
  buffer.string[buffer.length] = 0;
  check( strstr( buffer.string, "$PLARW") != 0, "position fix: average wind");
  check( strstr( buffer.string, "$GPRMC,123456.99,A") != 0, "time of day stays within the second");
}

// D-GNSS antenna offsets as described in configuration/README.md: the second
// antenna is mounted behind the first one, positive values mean it sits more
// right / lower. The receiver reports the direction from the rear to the front
static float yaw_error_with_antenna_offset( float right, float down, float roll)
{
  fake_present[ (uint8_t)ANT_SLAVE_RIGHT] = fake_present[ (uint8_t)ANT_SLAVE_DOWN] = true;
  fake_value[ (uint8_t)ANT_SLAVE_RIGHT] = right;
  fake_value[ (uint8_t)ANT_SLAVE_DOWN] = down;
  baselength_override = 1.0f;
  AHRS_type * ahrs = new AHRS_type( 0.01f);
  const float yaw = 0.5f;
  ahrs->set_from_euler( roll, 0.0f, yaw);
  float3vector rear_to_front, gravity, gyro, mag, nothing;
  rear_to_front[0] = 1.0f, rear_to_front[1] = -right, rear_to_front[2] = -down;
  float3vector baseline = ahrs->get_body2nav() * rear_to_front;
  float heading = atan2f( baseline[EAST], baseline[NORTH]);
  gravity[DOWN] = -9.81f;
  float3vector acc = ahrs->get_body2nav().reverse_map( gravity);
  for( unsigned i = 0; i < 60000; ++i)
    ahrs->update( gyro, acc, mag, mag, false, nothing, heading, true, -1.0f);
  float error = fabsf( ahrs->get_euler().yaw - yaw) * 180.0f / M_PI_F;
  delete ahrs;
  fake_present[ (uint8_t)ANT_SLAVE_RIGHT] = fake_present[ (uint8_t)ANT_SLAVE_DOWN] = false;
  baselength_override = NAN;
  return error;
}

static void test_antenna_offsets( void)
{
  float right = yaw_error_with_antenna_offset( 0.1f, 0.0f, 0.0f);
  float down = yaw_error_with_antenna_offset( 0.0f, 0.1f, 0.35f);
  float both = yaw_error_with_antenna_offset( 0.05f, -0.1f, -0.35f);
  printf( "  antenna offset, heading error: %.2f %.2f %.2f deg\n", (double)right, (double)down, (double)both);
  check( right < 0.5f, "antenna offset: second antenna more right");
  check( down < 0.5f, "antenna offset: second antenna lower, banked");
  check( both < 0.5f, "antenna offset: both, banked the other way");
}

// ground setup of the sensor orientation: the wings must really have been tilted
static void test_wing_tilt( void)
{
  float3vector level, left, right;
  level[0] = 0.1f; level[1] = 0.0f; level[2] = -9.81f;
  left = level;  left[1] = 1.0f;   // about 6 degrees
  right = level; right[1] = -1.0f;
  check( wing_tilt_is_sufficient( left, right), "orientation: normal wing tilt accepted");
  left[1] = 0.02f; right[1] = -0.02f; // wings not moved, only noise
  check( ! wing_tilt_is_sufficient( left, right), "orientation: wings not tilted rejected");
  check( ! wing_tilt_is_sufficient( level, level), "orientation: identical measurements rejected");
}

static void test_uncalibrated_external_magnetometer( void)
{
  AHRS_type * ahrs = new AHRS_type( 0.01f);
  float3vector acc, gyro, mag, external, nothing;
  acc[2] = -9.81f;
  mag[0] = 0.45f, mag[2] = 0.9f;
  external[1] = 20.0f, external[2] = 43.0f; // uTesla, other axes
  ahrs->attitude_setup( acc, mag);
  for( unsigned i = 0; i < 200; ++i)
    ahrs->update( gyro, acc, mag, external, true, nothing, 0.0f, false, -1.0f);
  float length = ahrs->getBodyInduction().abs();
  check( length < 2.0f, "external magnetometer: not used before it is calibrated");
  delete ahrs;
}

static void test_compass_rotation( void)
{
  float p[12] = { 0.1f, 1.0f, 0.0f, 0.0f,  0.2f, 0.0f, 1.1f, 0.0f,  0.3f, 0.0f, 0.0f, 0.9f };
  float3matrix r; // 90 degrees about the down axis
  for( unsigned i = 0; i < 3; ++i)
    for( unsigned j = 0; j < 3; ++j)
      r.e[i][j] = 0.0f;
  r.e[0][1] = -1.0f, r.e[1][0] = 1.0f, r.e[2][2] = 1.0f;
  const float sample[3] = { 0.3f, -0.5f, 0.7f };
  float before[3], after[3];
  for( unsigned a = 0; a < 3; ++a)
    before[a] = p[4*a] + p[4*a+1] * sample[0] + p[4*a+2] * sample[1] + p[4*a+3] * sample[2];
  compass_calibrator_3D_t::rotate_parameters( p, r);
  for( unsigned a = 0; a < 3; ++a)
    after[a] = p[4*a] + p[4*a+1] * sample[0] + p[4*a+2] * sample[1] + p[4*a+3] * sample[2];
  check( fabsf( after[0] + before[1]) < 1e-6f && fabsf( after[1] - before[0]) < 1e-6f
	 && fabsf( after[2] - before[2]) < 1e-6f, "compass: matrix follows a new orientation");
}

static void test_output_of_invalid_values( void)
{
  state_vector_t x = {};
  x.euler.roll = 0.8f;
  string_buffer_t buffer;
  buffer.length = 0;
  format_NMEA_string_fast( x, buffer, false, false);
  buffer.string[buffer.length] = 0;
  check( strstr( buffer.string, "$PLARA,,,0.0*") != 0, "NMEA: blocked horizon sends empty roll and pitch");
  check( strstr( buffer.string, "PLARW") == 0, "NMEA: no wind without a fix");
  buffer.length = 0;
  format_NMEA_string_fast( x, buffer, true, true);
  buffer.string[buffer.length] = 0;
  check( strstr( buffer.string, "$PLARA,45.8,") != 0 && strstr( buffer.string, "PLARW") != 0, "NMEA: valid values are sent");
}

static void test_pressure_altitude( void)
{
  const float p[] = { 105000.0f, 101325.0f, 89874.6f, 54019.9f, 37600.9f, 30089.6f };
  const float h[] = {   -301.9f,      0.0f,  1000.0f,   5000.0f,   7620.0f,   9144.0f }; // ICAO tables
  atmosphere_t atmosphere( 101325.0f);
  for( unsigned i = 0; i < 6; ++i)
    {
      atmosphere.set_pressure( p[i]);
      check( fabsf( -atmosphere.get_negative_pressure_altitude() - h[i]) < 3.0f, "pressure altitude follows ICAO");
    }
}

static float stored_and_read_back( EEPROM_PARAMETER_ID id, float value)
{
  EEPROM_data_t stored;
  EEPROM_convert( id, stored, value, false);
  float result;
  EEPROM_convert( id, stored, result, true);
  return result;
}

static void test_parameter_saturation( void)
{
  check( stored_and_read_back( MEAN_WIND_TC, 30.0f) > 29.9f, "parameter: normal value survives");
  check( stored_and_read_back( MEAN_WIND_TC, 120.0f) > 99.9f, "parameter: large time constant saturates");
  check( stored_and_read_back( VARIO_TC, -1.0f) == 0.0f, "parameter: negative time constant becomes 0");
  check( stored_and_read_back( ANT_BASELENGTH, 40.0f) > 32.7f, "parameter: long baseline saturates");
  check( stored_and_read_back( ANT_SLAVE_RIGHT, -40.0f) < -32.7f, "parameter: negative offset saturates");
  check( stored_and_read_back( PITOT_OFFSET, 1.0e6f) == 32767.0f, "parameter: pitot offset saturates");
  check( stored_and_read_back( PITOT_SPAN, 1.02f) > 1.019f, "parameter: pitot span survives");
}

static void test_unknown_GNSS_type( void)
{
  const float bad[] = { -1.0f, 0.0f, 99.0f };
  fake_writable = true;
  for( float type : bad)
    {
      write_EEPROM_value( GNSS_CONFIGURATION, type);
      check( ensure_EEPROM_parameter_integrity(), "parameters: integrity check succeeds");
      float value = 0.0f;
      read_EEPROM_value( GNSS_CONFIGURATION, value);
      check( value >= (float)GNSS_M9N && value <= (float)GNSS_X20D, "parameters: unknown GNSS type repaired");
    }
  write_EEPROM_value( GNSS_CONFIGURATION, (float)GNSS_X20D);
  float value = 0.0f;
  ensure_EEPROM_parameter_integrity();
  read_EEPROM_value( GNSS_CONFIGURATION, value);
  check( value == (float)GNSS_X20D, "parameters: known GNSS type kept");
  fake_writable = false;
  for( bool &present : fake_present)
    present = false;
}

static void test_density_limits( void)
{
  atmosphere_t atmosphere( 101325.0f);
  atmosphere.update_density( 100000.0f, true); // far outside the fitted range
  check( atmosphere.get_density() <= 1.5f, "density: limited upwards");
  atmosphere.update_density( NAN, true);
  check( atmosphere.get_density() >= 0.3f, "density: limited downwards, no NaN");

  // the airspeed for the pressure variometer must not depend on the GNSS altitude
  atmosphere.set_pressure( 70000.0f);
  atmosphere.update_density( 3000.0f, true);
  float with_fix = atmosphere.get_TAS_from_IAS_by_pressure( 30.0f);
  atmosphere.update_density( 3500.0f, false);
  check( with_fix == atmosphere.get_TAS_from_IAS_by_pressure( 30.0f) && with_fix > 33.0f && with_fix < 37.0f,
	 "TAS by pressure: independent of the GNSS fix");
}

// new mounting angles from the configuration file: the stored matrix turns with them
static void test_stored_compass_rotation( void)
{
  static uint32_t storage[256];
  memset( storage, 0xff, sizeof storage);
  permanent_data_file.set_memory_to_existing_data( storage, storage + 256);

  const float old_angles[3] = { 0.1f, -0.2f, 0.5f};
  const float new_angles[3] = { 0.3f, 0.1f, -2.0f};
  quaternion<float> q;
  float3matrix old_mapping, new_mapping;
  q.from_euler( old_angles[0], old_angles[1], old_angles[2]);
  q.get_rotation_matrix( old_mapping);
  q.from_euler( new_angles[0], new_angles[1], new_angles[2]);
  q.get_rotation_matrix( new_mapping);

  // a calibration belonging to the old mounting: offsets in airframe axes, gain = mapping
  const float offset[3] = { 0.2f, -0.1f, 0.05f};
  float parameters[12];
  for( unsigned i = 0; i < 3; ++i)
    {
      parameters[4 * i] = offset[i];
      for( unsigned j = 0; j < 3; ++j)
	parameters[4 * i + 1 + j] = old_mapping.e[i][j];
    }
  permanent_data_file.store_data( MAG_SENSOR_XFER_MATRIX, 12, parameters);

  rotate_stored_compass_calibration( old_angles, new_angles);

  float turned[12];
  check( permanent_data_file.retrieve_data( MAG_SENSOR_XFER_MATRIX, 12, turned), "stored compass: readable");
  float gain_error = 0.0f, offset_error = 0.0f;
  for( unsigned i = 0; i < 3; ++i)
    {
      float expected = 0.0f; // offset turned from the old into the new airframe
      for( unsigned k = 0; k < 3; ++k)
	{
	  float old_offset_in_sensor_axes = 0.0f;
	  for( unsigned j = 0; j < 3; ++j)
	    old_offset_in_sensor_axes += old_mapping.e[j][k] * offset[j];
	  expected += new_mapping.e[i][k] * old_offset_in_sensor_axes;
	}
      offset_error += fabsf( turned[4 * i] - expected);
      for( unsigned j = 0; j < 3; ++j)
	gain_error += fabsf( turned[4 * i + 1 + j] - new_mapping.e[i][j]);
    }
  check( gain_error < 1e-4f, "stored compass: gains follow the new mounting");
  check( offset_error < 1e-4f, "stored compass: offsets follow the new mounting");
}

// power cut while a record header is programmed: what is stored later must survive
static void test_eeprom_unknown_record( void)
{
  static uint32_t storage[256];
  memset( storage, 0xff, sizeof storage);
  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> fs;
  fs.set_memory_to_existing_data( storage, storage + 256);
  fs.store_data( BOARD_ID, (uint8_t)1);
  fs.store_data( SENS_TILT_ROLL, (uint8_t)2);
  ((EEPROM_file_system_node *)storage)[1].id = 200; // broken header
  fs.set_memory_to_existing_data( storage, storage + 256);
  fs.store_data( SENS_TILT_PITCH, (uint8_t)3);

  EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID> after_reboot;
  after_reboot.set_memory_to_existing_data( storage, storage + 256);
  uint8_t value = 0;
  check( after_reboot.retrieve_data( SENS_TILT_PITCH, value) && value == 3,
	 "EEPROM: record behind a broken header survives a reboot");
}

// stored settings are raw floats: the time constants are limited where they are read
static void test_time_constants( void)
{
  const float values[] = { 0.0f, -5.0f, NAN, 1e38f, 20.0f};
  const float expected[] = { 0.1f, 0.1f, 0.1f, 1000.0f, 20.0f};
  for( unsigned i = 0; i < 5; ++i)
    {
      vario_tc_override = values + i;
      check( time_constant( VARIO_TC, 0.1f) == expected[i], "time constant: limited where it is read");
    }
  vario_tc_override = 0;

  check( isinf( my_atof( "1e39")) && isinf( my_atof( "9999999999999999999999999999999999999999")),
	 "atof: too large gives infinity");
  check( my_atof( "1e-40") == 0.0f && my_atof( "0e999") == 0.0f, "atof: no denormal, no NaN");
  check( my_atof( "-12.5e2") == -1250.0f, "atof: normal value");
}

// No GNSS fix: in a coordinated turn the horizon is levelled against the
// acceleration computed from airspeed and turn rate, as navigator_t does.
static void test_AHRS_circling_without_GNSS( void)
{
  const float g = 9.81f, TAS = 28.0f;
  bool holds = true;
  const float banks[] = { 10.0f, 25.0f, 45.0f };
  for( float degrees : banks)
    {
      const float bank = degrees * (float)M_PI / 180.0f;
      const float turn_rate = g * tanf( bank) / TAS;
      AHRS_type * ahrs = new AHRS_type( 0.01f);
      ahrs->set_from_euler( bank + 0.087f, 0.0f, 0.0f); // starts 5 degrees off
      float3vector gyro, acc, mag, none;
      gyro[1] = turn_rate * sinf( bank);
      gyro[2] = turn_rate * cosf( bank);
      acc[2] = -g / cosf( bank);
      for( unsigned i = 0; i < 18000; ++i) // 3 minutes
	{
	  float heading = turn_rate * 0.01f * (float)i;
	  // earth field (north, 0, down) seen from the turning, banked aircraft
	  float north = 0.45f, down = 0.89f;
	  mag[0] = north * cosf( heading);
	  float right = -north * sinf( heading);
	  mag[1] =  right * cosf( bank) + down * sinf( bank);
	  mag[2] = -right * sinf( bank) + down * cosf( bank);

	  float3vector air_velocity, reference;
	  air_velocity[0] = ahrs->get_north() * TAS;
	  air_velocity[1] = ahrs->get_east()  * TAS;
	  float3vector rotation = ahrs->get_body2nav() * gyro;
	  reference = rotation.vector_multiply( air_velocity);
	  reference[2] = 0.0f;

	  ahrs->set_GNSS_acceleration_valid( false);
	  ahrs->set_reference_acceleration_valid( true);
	  ahrs->update( gyro, acc, mag, mag, false, reference, 0.0f, false, -1.0f);
	}
      eulerangle<float> e = ahrs->get_euler();
      float roll_error = fabsf( e.roll - bank) * 180.0f / (float)M_PI;
      float pitch_error = fabsf( e.pitch) * 180.0f / (float)M_PI;
      if( ! ( roll_error < 2.0f && pitch_error < 2.0f))
	holds = false;
      printf( "  bank %2.0f: roll error %.2f, pitch error %.2f deg\n",
	      (double)degrees, (double)roll_error, (double)pitch_error);
      delete ahrs;
    }
  check( holds, "AHRS: horizon holds in circles without GNSS");
}

// one setup measurement as the display commands it
static void setup_measurement( organizer_t &organizer, communicator_command_t command,
			       measurement_data_t &m, float x, float y, float z)
{
  D_GNSS_coordinates_t c = {};
  m.acc[0] = x; m.acc[1] = y; m.acc[2] = z;
  organizer.on_command( command, c, m);
  for( unsigned i = 0; i < VECTOR_AVERAGE_COUNT_SETUP; ++i)
    organizer.manage_attitude_setup_in_progress( c, m);
}

static void test_orientation_setup_commands( void)
{
  const float g = 9.81f, s = sinf( 0.1745f), cs = cosf( 0.1745f); // 10 degrees
  organizer_t * organizer = new organizer_t;
  measurement_data_t m = {};
  m.mag[0] = 0.45f; m.mag[2] = 0.89f;
  D_GNSS_coordinates_t c = {};
  fake_writable = true;
  const EEPROM_PARAMETER_ID tilt[] = { SENS_TILT_ROLL, SENS_TILT_PITCH, SENS_TILT_YAW};
  for( EEPROM_PARAMETER_ID id : tilt)
    write_EEPROM_value( id, 0.0f);
  organizer->initialize_before_measurement();

  setup_measurement( *organizer, MEASURE_CALIB_LEFT,  m, 0.0f,  g * s, -g * cs);
  setup_measurement( *organizer, MEASURE_CALIB_RIGHT, m, 0.0f, -g * s, -g * cs);
  setup_measurement( *organizer, MEASURE_CALIB_LEVEL, m, 0.0f, 0.0f, -g);
  check( organizer->on_command( SET_SENSOR_ROTATION, c, m), "setup: complete ground setup accepted");
  setup_measurement( *organizer, MEASURE_CALIB_LEVEL, m, 0.0f, 0.0f, -g);
  check( ! organizer->on_command( SET_SENSOR_ROTATION, c, m),
	 "setup: level alone does not reuse old wing measurements");

  // box mounted with 10 degrees of roll and pitch, setting still zero: the
  // straight flight measurement must find roll and pitch. Gravity says nothing
  // about yaw, the smallest correction leaves 1.75 degrees at this large tilt.
  for( EEPROM_PARAMETER_ID id : tilt)
    write_EEPROM_value( id, 0.0f);
  organizer->initialize_before_measurement();
  quaternion<float> mounted;
  mounted.from_euler( 0.1745f, 0.1745f, 0.0f);
  float3matrix mapping;
  mounted.get_rotation_matrix( mapping);
  float3vector down_force;
  down_force[2] = -g;
  float3vector seen = mapping.reverse_map( down_force);
  setup_measurement( *organizer, FINE_TUNE_CALIB, m, seen[0], seen[1], seen[2]);
  check( organizer->on_command( SET_SENSOR_ROTATION, c, m), "setup: fine tuning accepted");
  float angle[3] = {};
  for( unsigned i = 0; i < 3; ++i)
    read_EEPROM_value( tilt[i], angle[i]);
  printf( "  fine tuning: roll %.2f pitch %.2f yaw %.2f deg\n", (double)( angle[0] * 57.29578f),
	  (double)( angle[1] * 57.29578f), (double)( angle[2] * 57.29578f));
  check( fabsf( angle[0] - 0.1745f) < 0.01f && fabsf( angle[1] - 0.1745f) < 0.01f
	 && fabsf( angle[2]) < 0.035f, "setup: fine tuning finds roll and pitch, hardly any yaw");

  for( EEPROM_PARAMETER_ID id : tilt)
    fake_present[ (uint8_t)id] = false;
  fake_writable = false;
  delete organizer;
}

// straight flight north at 30 m/s in 5 m/s of cross wind
static void cruise( navigator_t &navigator, unsigned seconds, float pitot, bool fix, uint32_t &ms)
{
  float3vector acc, gyro, mag;
  acc[2] = -9.81f;
  mag[0] = 0.45f; mag[2] = 0.89f;
  for( unsigned i = 0; i < seconds * 100; ++i)
    {
      navigator.update_pressure( 90000.0f);
      navigator.update_pitot( pitot);
      if( i % 10 == 0)
	{
	  D_GNSS_coordinates_t c = {};
	  ms += 100;
	  c.minute = ms / 60000; c.second = ms / 1000 % 60; c.nano = ( ms % 1000) * 1000000;
	  // gentle speed changes: flight is only detected with some energy exchange
	  c.velocity[0] = 30.0f + 2.0f * sinf( (float)( ms % 600000) * 0.0005f); c.velocity[1] = 5.0f;
	  c.GNSS_MSL_altitude = 1000.0f;
	  c.sat_fix_type = fix ? SAT_FIX : 0;
	  navigator.update_GNSS_data( c);
	}
      navigator.update_at_100Hz( acc, mag, gyro, mag, false);
      if( i % 10 == 0)
	navigator.update_at_10Hz( true);
    }
}

static float wind_speed( navigator_t &navigator)
{
  state_vector_t d = {};
  navigator.report_data( d);
  return d.user_wind.abs();
}

static void test_wind_with_dead_sensors( void)
{
  navigator_t * navigator = new navigator_t;
  navigator->tune();
  navigator->set_attitude( 0.0f, 0.0f, 0.0f);
  uint32_t ms = 36000000;
  const float pitot = 500.0f; // about 29 m/s indicated
  cruise( *navigator, 120, pitot, true, ms);
  float before = wind_speed( *navigator);
  check( before > 2.0f && before < 12.0f, "wind: found in straight flight");
  check( navigator->is_airborne(), "wind test: flight detected");
  cruise( *navigator, 60, 0.0f, true, ms);
  float blocked = wind_speed( *navigator);
  check( fabsf( blocked - before) < 2.0f, "wind: kept with a dead pitot");
  cruise( *navigator, 60, pitot, false, ms);
  float no_fix = wind_speed( *navigator);
  check( fabsf( no_fix - blocked) < 2.0f, "wind: kept without a GNSS fix");
  printf( "  wind %.1f, dead pitot %.1f, no fix %.1f m/s\n",
	  (double)before, (double)blocked, (double)no_fix);
  delete navigator;
}

// pull-up and push-over without a GNSS fix: the speed changes, the horizon has to follow
static void test_horizon_pitching_without_GNSS( void)
{
  navigator_t * navigator = new navigator_t;
  navigator->tune();
  navigator->set_attitude( 0.0f, 0.0f, 0.0f);
  uint32_t ms = 36000000;
  const float rho = 1.09f, g = 9.81f;
  float V = 40.0f, theta = 0.0f;
  cruise( *navigator, 60, 0.5f * rho * V * V, true, ms);
  cruise( *navigator, 30, 0.5f * rho * V * V, false, ms);
  float largest = 0.0f;
  for( unsigned i = 0; i < 1600; ++i)
    {
      // 0 -> +10 deg, hold, -> -10 deg, hold, level: 3 s per ramp
      float t = 0.01f * (float)i, rate = 0.0f;
      const float ramp = 10.0f / 3.0f * (float)M_PI / 180.0f;
      if( t < 3.0f) rate = ramp;
      else if( t >= 5.0f && t < 11.0f) rate = -ramp;
      else if( t >= 13.0f) rate = ramp;
      theta += rate * 0.01f;
      V -= g * sinf( theta) * 0.01f;
      float3vector acc, gyro, mag;
      acc[2] = -V * rate - g * cosf( theta);
      gyro[1] = rate;
      mag[0] = 0.45f * cosf( theta) - 0.89f * sinf( theta);
      mag[2] = 0.45f * sinf( theta) + 0.89f * cosf( theta);
      navigator->update_pressure( 90000.0f);
      navigator->update_pitot( 0.5f * rho * V * V);
      navigator->update_at_100Hz( acc, mag, gyro, mag, false);
      if( i % 10 == 0)
	navigator->update_at_10Hz( true);
      state_vector_t d = {};
      navigator->report_data( d);
      largest = fmaxf( largest, fabsf( d.euler.pitch - theta) * 180.0f / (float)M_PI);
    }
  printf( "  pitching without GNSS: pitch error at most %.1f deg\n", (double)largest);
  check( largest < 5.0f, "AHRS: horizon follows pull-up and push-over without GNSS");
  delete navigator;
}

// the wind dies down: the average must follow, not freeze below 0.5 m/s
static void test_wind_dies_down( void)
{
  wind_oberserver_t * wind = new wind_oberserver_t( 0.1f / 30.0f);
  AHRS_type * ahrs = new AHRS_type( 0.01f);
  ahrs->set_from_euler( 0.0f, 0.0f, 0.0f);
  float3vector instant;
  for( unsigned i = 0; i < 60000; ++i) // 10 minutes
    {
      instant[0] = i < 20000 ? 3.0f : 0.1f;
      wind->process_at_100_Hz( instant);
      if( i % 10 == 0)
	wind->process_at_10_Hz( *ahrs);
    }
  float average = wind->get_average_value().abs();
  printf( "  wind 0.1 m/s after 3 m/s: average %.2f m/s\n", (double)average);
  check( fabsf( average - 0.1f) < 0.05f, "wind: average follows a dying wind");
  delete wind;
  delete ahrs;
}

void format_PLARW( float wind_north, float wind_east, char windtype, char * &p); // NMEA_format.cpp
void format_PLARV( float variometer, float avg_variometer, float pressure_altitude, float TAS, float G_load, char * &p);

static unsigned PLARW_direction( float north, float east)
{
  char line[64] = { 0 };
  char * p = line;
  format_PLARW( north, east, 'A', p);
  unsigned direction = 0;
  sscanf( line, "$PLARW,%u,", &direction);
  return direction;
}

static void test_PLARW_calm( void)
{
  check( PLARW_direction( 0.02f, 0.05f) == 0 && PLARW_direction( -0.05f, -0.01f) == 0,
	 "NMEA: no wind direction when the speed reads 0 km/h");
  check( PLARW_direction( 0.0f, 0.3f) == 270, "NMEA: direction of a light west wind");
  // 70 m/s from 250 degrees, as in a wave flight
  check( PLARW_direction( 23.94f, 65.78f) == 250, "NMEA: direction of a very strong wind");
  char line[100];
  char *p = line;
  format_PLARV( 1.0f, 1.0f, 8000.0f, 110.0f, 1.0f, p);
  *p = 0;
  check( strstr( line, ",396,") != 0, "NMEA: true airspeed of 396 km/h");
}

// a new time constant must not move the output
static void test_filter_retune( void)
{
  pt2<float,float> filter( 0.01f / 2.0f);
  for( unsigned i = 0; i < 6000; ++i)
    filter.respond( 2.0f);
  bool steady = true;
  const float time_constants[] = { 4.0f, 2.0f, 30.0f, 15.0f, 60.0f};
  for( float tc : time_constants)
    {
      filter.tune( 0.01f / tc);
      for( unsigned i = 0; i < 100; ++i)
	if( fabsf( filter.respond( 2.0f) - 2.0f) > 0.05f)
	  steady = false;
    }
  check( steady, "filter: output continuous across a new time constant");

  // tuning again with the same value must not disturb a moving filter
  pt2<float,float> kept( 0.005f), retuned( 0.005f);
  float largest = 0.0f;
  for( unsigned i = 0; i < 1000; ++i)
    {
      if( i == 500)
	retuned.tune( 0.005f);
      float difference = fabsf( kept.respond( 0.01f * i) - retuned.respond( 0.01f * i));
      largest = fmaxf( largest, difference);
    }
  check( largest == 0.0f, "filter: unchanged time constant changes nothing");
}

// restart in the air: the airspeed appears at once, the vario must not
static void test_vario_start_in_flight( void)
{
  variometer_t * vario = new variometer_t;
  vario->tune();
  vario->reset( -1000.0f, -1000.0f);
  float3vector velocity, acceleration, heading, wind;
  velocity[0] = 35.0f;
  heading[0] = 1.0f;
  float largest = 0.0f;
  for( unsigned i = 0; i < 600; ++i)
    {
      float TAS = ( i >= 300 && i < 400) ? 0.0f : 35.0f; // pitot dies and returns
      vario->update_at_100Hz( velocity, acceleration, heading, -1000.0f, -1000.0f, TAS, wind, false);
      largest = fmaxf( largest, fabsf( vario->get_vario_pressure()));
    }
  printf( "  vario after start in flight: at most %.2f m/s\n", (double)largest);
  check( largest < 1.0f, "vario: no spike from a start or pitot change in flight");
  delete vario;
}

// invalid, divide by zero, overflow: the firmware traps them as a crash
static bool fpu_error_seen( void)
{
#ifdef __arm__
  uint32_t fpscr;
  __asm volatile( "vmrs %0, fpscr" : "=r"( fpscr));
  return (fpscr & 0x07u) != 0;
#else
  return fetestexcept( FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW) != 0;
#endif
}

static void set_setting( EEPROM_PARAMETER_ID id, float value)
{
  fake_present[ (uint8_t)id] = true;
  fake_value[ (uint8_t)id] = value;
}

// settings are stored unchecked from the config file and CAN
static void test_implausible_settings( void)
{
  static const struct { EEPROM_PARAMETER_ID id; float value; } nonsense[] =
    {
      { QNH_OFFSET, 101325.0f }, // QNH typed instead of the difference
      { QNH_OFFSET, -3e38f },
      { PITOT_SPAN, 3e38f },
      { PITOT_OFFSET, -3e38f },
      { SENS_TILT_ROLL, 1e30f },
      { SENS_TILT_YAW, -3e38f },
    };
  bool clean = true;
  for( unsigned i = 0; i < sizeof( nonsense) / sizeof( nonsense[0]); ++i)
    {
      set_setting( nonsense[i].id, nonsense[i].value);
      static organizer_t organizer;
      clear_underflow(); // clears all flags
      organizer.initialize_before_measurement();
      organizer.on_new_pressure_data( 85400.0f, 500.0f);
      organizer.on_new_pressure_data( 20000.0f, 2000.0f);
      if( fpu_error_seen())
	{
	  printf( "  setting %u value %g: FPU error\n", (unsigned)nonsense[i].id, nonsense[i].value);
	  clean = false;
	}
      fake_present[ (uint8_t)nonsense[i].id] = false;
    }
  check( clean, "settings: implausible values cause no FPU error");

  // antenna offsets are read by the AHRS itself
  set_setting( ANT_SLAVE_DOWN, 3e38f);
  set_setting( ANT_SLAVE_RIGHT, 3e38f);
  baselength_override = 0.5f;
  clear_underflow();
  {
    static organizer_t organizer; // constructs its AHRS here
  }
  static AHRS_type ahrs( 0.01f);
  ahrs.tune();
  check( ! fpu_error_seen(), "settings: implausible antenna offsets cause no FPU error");
  fake_present[ (uint8_t)ANT_SLAVE_DOWN] = fake_present[ (uint8_t)ANT_SLAVE_RIGHT] = false;
  baselength_override = NAN;

  clear_underflow();
  pt2<float,float> tiny( 1.2e-38f), slow( 1e-5f);
  float output = tiny.respond( 1.0f) + slow.respond( 1.0f);
  check( ! fpu_error_seen() && __builtin_isfinite( output), "filter: tiny cutoff frequency");
}

// a dead magnetometer axis gives a column of zeros after a row exchange
// a warm day (+15 K): a flight without any density measurement stays 5 % off
static float warm_pressure( float h) { return 101325.0f * powf( 1.0f - 0.0065f * h / 303.15f, 5.25588f); }
static float warm_density( float h) { return warm_pressure( h) / ( 287.058f * ( 303.15f - 0.0065f * h)); }

//! wait on the airfield at 400 m while the pressure changes by drift_Pa, then
//! climb and optionally glide back. @return relative density error at the end
static float density_error_after_flight( unsigned wait_seconds, float drift_Pa,
					 float climb_rate, float top, float sink_rate,
					 unsigned frozen_ticks = 0, bool failure_reported = true)
{
  float frozen_pressure = 0.0f;
  unsigned frozen = 0;
  navigator_t * navigator = new navigator_t;
  navigator->tune();
  navigator->set_attitude( 0.0f, 0.0f, 0.0f);
  navigator->initialize_QFF_density_metering( 400.0f);
  float3vector acc, gyro, mag;
  acc[2] = -9.81f;
  mag[0] = 0.45f; mag[2] = 0.89f;
  const unsigned ground = wait_seconds * 10; // 10 Hz ticks
  float altitude = 400.0f, drift = 0.0f;
  bool descending = false, airborne_at_the_airfield = false;
  uint32_t ms = 36000000;
  for( unsigned tick = 0; tick < ground + 20000; ++tick)
    {
      bool flying = tick >= ground;
      float rate = 0.0f;
      if( flying)
	{
	  descending = descending || altitude >= top;
	  rate = descending ? -sink_rate : climb_rate;
	  altitude += 0.1f * rate;
	  if( descending && ( sink_rate == 0.0f || altitude <= 420.0f))
	    break;
	}
      else
	drift = drift_Pa * (float)tick / (float)ground;
      float pressure = warm_pressure( altitude) + drift;
      bool sensor_failed = false;
      if( flying && altitude > 500.0f && frozen < frozen_ticks) // sensor stops delivering
	{
	  if( frozen++ == 0)
	    frozen_pressure = pressure;
	  pressure = frozen_pressure;
	  sensor_failed = failure_reported;
	}
      D_GNSS_coordinates_t c = {};
      ms += 100;
      c.hour = ms / 3600000; c.minute = ms / 60000 % 60; c.second = ms / 1000 % 60; c.nano = ( ms % 1000) * 1000000;
      c.velocity[0] = flying ? 30.0f + 2.0f * sinf( (float)( ms % 600000) * 0.0005f) : 0.0f;
      c.velocity[2] = -rate;
      c.GNSS_MSL_altitude = altitude;
      c.sat_fix_type = SAT_FIX;
      navigator->update_GNSS_data( c);
      for( unsigned i = 0; i < 10; ++i)
	{
	  navigator->update_pressure( pressure);
	  navigator->update_pitot( flying ? 500.0f : 0.0f);
	  navigator->update_at_100Hz( acc, mag, gyro, mag, false);
	}
      navigator->update_at_10Hz( not sensor_failed);
      if( not sensor_failed)
	navigator->feed_QFF_density_metering( pressure, altitude); // as organizer_t does
      if( not flying && navigator->is_airborne())
	airborne_at_the_airfield = true;
    }
  state_vector_t d = {};
  navigator->report_data( d);
  check( navigator->is_airborne() && not airborne_at_the_airfield, "density test: take-off detected");
  float error = d.air_density / warm_density( altitude) - 1.0f;
  delete navigator;
  return error;
}

static void test_density_measurement_around_takeoff( void)
{
  // three hours of waiting, pressure falls 3 hPa, climb to 1200 m
  float waited = density_error_after_flight( 3 * 3600, -300.0f, 2.0f, 1200.0f, 0.0f);
  // winch launch to 780 m and straight glide down: still has to be measured
  float winch = density_error_after_flight( 600, 0.0f, 10.0f, 780.0f, 1.5f);
  printf( "  density error: after waiting %.1f %%, winch circuit %.1f %%\n",
	  (double)( 100.0f * waited), (double)( 100.0f * winch));
  check( fabsf( waited) < 0.015f, "density: old ground data not in the first measurement");
  check( fabsf( winch) < 0.025f, "density: a winch circuit still gets a measurement");

  // pressure sensor fails for 60 s during the climb and comes back
  float reported = density_error_after_flight( 600, 0.0f, 2.0f, 1200.0f, 0.0f, 600);
  float unnoticed = density_error_after_flight( 600, 0.0f, 2.0f, 1200.0f, 0.0f, 600, false);
  printf( "  density error after a 60 s sensor failure: %.1f %%, if not skipped %.1f %%\n",
	  (double)( 100.0f * reported), (double)( 100.0f * unnoticed));
  check( fabsf( reported) < 0.015f, "density: frozen pressure of a failed sensor not used");
}

static void test_singular_matrix( void)
{
  float32_t data[9] = { 0, 1, 0,  1, 0, 0,  0, 0, 0 }, result[9];
  arm_matrix_instance_f32 in = { 3, 3, data }, out = { 3, 3, result };
  clear_underflow();
  arm_status status = arm_mat_inverse_f32( &in, &out);
  check( status == ARM_MATH_SINGULAR && ! fpu_error_seen(), "matrix inverse: singular after a row exchange");

  float64_t data64[9] = { 0, 1, 0,  1, 0, 0,  0, 0, 0 }, result64[9];
  arm_matrix_instance_f64 in64 = { 3, 3, data64 }, out64 = { 3, 3, result64 };
  check( arm_mat_inverse_f64( &in64, &out64) == ARM_MATH_SINGULAR, "matrix inverse: singular, double");
}

int main( void)
{
  test_eeprom_file_system();
  test_eeprom_broken_chains();
  test_eeprom_power_cut_append();
  test_eeprom_power_cut_swap();
  test_eeprom_unknown_record();
  test_uncalibrated_external_magnetometer(); // before the external one is calibrated
  test_compass_rotation();
  test_output_of_invalid_values();
  test_compass_weak_field();
  test_compass_degenerate();
  test_compass_noisy_dead_sensor();
  test_compass_external();
  test_external_magnetometer_dropout();
  test_slow_sentences_without_computations();
  test_heading_without_fix_and_time_rounding();
  test_antenna_offsets();
  test_wing_tilt();
  test_pressure_altitude();
  test_parameter_saturation();
  test_unknown_GNSS_type();
  test_log_record_headers();
  test_quaternion();
  test_normalize();
  test_least_square_fit();
  test_ascii_formatting();
  test_format_integer();
  test_PLARS_bugs();
  test_parameter_names();
  test_CAN_packet_compare();
  test_AHRS_earth_rotation();
  test_AHRS_zero_baselength();
  test_microphone_analysis();
  test_microphone_stuck_line();
  test_input_limits();
  test_induction_model();
  test_density_limits();
  test_time_constants();
  test_AHRS_circling_without_GNSS();
  test_orientation_setup_commands();
  test_wind_with_dead_sensors();
  test_horizon_pitching_without_GNSS();
  test_wind_dies_down();
  test_PLARW_calm();
  test_filter_retune();
  test_vario_start_in_flight();
  test_implausible_settings();
  test_density_measurement_around_takeoff();
  test_singular_matrix();
  test_stored_compass_rotation(); // last: it replaces the EEPROM area

  printf( "%u checks, %u failed\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
