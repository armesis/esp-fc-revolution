// Altitude / vertical-velocity estimation tests.
//
// These exist chiefly to pin down the accelerometer sign convention, which has
// now been "fixed" in two contradictory directions (issue A1). The convention
// is not a matter of opinion — upstream's own accelerometer code states it:
//
//   AccelSensor::begin()    sets accel.adc.z = +ACCEL_G as the at-rest default
//   AccelSensor::calibrate() seeds bias = (0, 0, +ACCEL_G) and then subtracts
//                            ACCEL_G from the measured average
//
// Both only make sense if a level, stationary aircraft reads accel.adc.z =
// +9.80665 m/s^2. That is specific force with Z up, the standard convention.
// Therefore removing gravity to get inertial acceleration is:
//
//   az_world = (accel.adc rotated to world).z - ACCEL_G
//
// and anything reading +ACCEL_G is wrong on real hardware.

#include <unity.h>

#include "HostTest.h"
#include "Model.h"
#include "Sensor/AccelSensor.h"
#include "Sensor/BaroSensor.h"

using namespace Espfc;

namespace {

// Rotate a body-frame vector into the world frame the same way the firmware
// does, then remove gravity. This mirrors the expression under test in
// BaroSensor::updateAltitude().
float azWorld(const VectorFloat& accelBody, const Quaternion& attitude)
{
  const VectorFloat accelWorld = accelBody.getRotated(attitude);
  return accelWorld.z - ACCEL_G;
}

}

void setUp() {}
void tearDown() {}

// --- convention -----------------------------------------------------------

void test_accel_sensor_declares_z_up_at_rest()
{
  // Guards the premise of every other test here: if upstream ever changes the
  // at-rest default, the gravity-removal sign has to change with it.
  Model model;
  Sensor::AccelSensor accel(model);
  accel.begin();
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, ACCEL_G, model.state.accel.adc.z);
}

void test_level_and_stationary_gives_zero_vertical_acceleration()
{
  const Quaternion level; // identity
  const VectorFloat atRest(0.f, 0.f, ACCEL_G);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.f, azWorld(atRest, level));
}

void test_accelerating_upward_is_positive()
{
  const Quaternion level;
  // Climbing at 2 m/s^2: the accelerometer feels 1 g plus the extra thrust.
  const VectorFloat climbing(0.f, 0.f, ACCEL_G + 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, azWorld(climbing, level));
}

void test_free_fall_is_minus_one_g()
{
  const Quaternion level;
  const VectorFloat freeFall(0.f, 0.f, 0.f); // accelerometer reads zero
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -ACCEL_G, azWorld(freeFall, level));
}

void test_tilted_but_not_accelerating_gives_zero_vertical_acceleration()
{
  // Held at a 30 degree roll with no net acceleration (on a stand, say). The
  // accelerometer still measures exactly 1 g, just spread across two body
  // axes. Once rotated into the world frame the vertical component must come
  // back to 1 g, leaving zero after gravity removal.
  //
  // This is the case a body-frame-only implementation gets wrong: it would
  // see accel.z = g*cos(30) = 8.49 and conclude the aircraft is falling.
  const float roll = 30.f * (float)M_PI / 180.f;
  Quaternion tilted;
  tilted.w = cosf(roll * 0.5f);
  tilted.x = sinf(roll * 0.5f);
  tilted.y = 0.f;
  tilted.z = 0.f;

  // body = R^T * (0, 0, g)
  const VectorFloat body(0.f, ACCEL_G * sinf(roll), ACCEL_G * cosf(roll));

  TEST_ASSERT_FLOAT_WITHIN(1e-2f, 0.f, azWorld(body, tilted));

  // Sanity: the naive body-frame reading really is badly wrong here.
  TEST_ASSERT_FLOAT_WITHIN(1e-2f, -1.314f, body.z - ACCEL_G);
}

// --- HIL path -------------------------------------------------------------

void test_hil_altitude_path_leaves_vz_estimate_dead()
{
  // Reproduces the SITL configuration: no baro device, altitude delivered
  // straight from MAVLink HIL_SENSOR into BaroState.
  //
  // BaroSensor::begin() bails before configuring anything because there is no
  // device, and BaroSensor::read() bails for the same reason, so
  // updateAltitude() — which is where vzEst is computed — never runs. The
  // cascaded altitude controller therefore reads vzEst == 0 forever and has no
  // velocity feedback at all.
  //
  // This test documents the broken behaviour so the fix has something to flip.
  Model model;
  model.state.mavlink.hilMode = true;

  Sensor::BaroSensor baro(model);
  TEST_ASSERT_EQUAL_INT(0, baro.begin()); // no device -> early return

  // Simulate what MavlinkManager::handleHilSensor() does on each sample.
  model.state.baro.present = true;
  for(int i = 0; i < 200; i++)
  {
    const float alt = 0.05f * i; // steady 1 m/s climb at 20 Hz
    model.state.baro.altitudeRaw = alt;
    model.state.baro.altitude = alt;
    model.state.baro.altitudeFiltered = model.state.baro.altitudeIirFilter.update(alt);
    model.state.accel.adc = VectorFloat(0.f, 0.f, ACCEL_G);
    HostTest::advanceMicros(50000);
    baro.read();
  }

  // Climbing at a steady 1 m/s, yet the estimate never moved.
  TEST_ASSERT_EQUAL_FLOAT(0.f, model.state.baro.vzEst);
}

void test_hil_altitude_filter_is_never_configured()
{
  // A second consequence of the same early return: altitudeIirFilter is left
  // at its default-constructed FILTER_NONE, so "altitudeFiltered" is an
  // unfiltered passthrough in SITL despite its name and despite the design
  // spec relying on it being a 2 Hz low-pass.
  Model model;
  model.state.mavlink.hilMode = true;

  Sensor::BaroSensor baro(model);
  baro.begin();

  // A step input would be smoothed by a real 2 Hz filter; here it passes
  // straight through on the first sample.
  const float out = model.state.baro.altitudeIirFilter.update(10.f);
  TEST_ASSERT_EQUAL_FLOAT(10.f, out);
}

int main()
{
  HostTest::begin();

  UNITY_BEGIN();
  RUN_TEST(test_accel_sensor_declares_z_up_at_rest);
  RUN_TEST(test_level_and_stationary_gives_zero_vertical_acceleration);
  RUN_TEST(test_accelerating_upward_is_positive);
  RUN_TEST(test_free_fall_is_minus_one_g);
  RUN_TEST(test_tilted_but_not_accelerating_gives_zero_vertical_acceleration);
  RUN_TEST(test_hil_altitude_path_leaves_vz_estimate_dead);
  RUN_TEST(test_hil_altitude_filter_is_never_configured);
  return UNITY_END();
}
