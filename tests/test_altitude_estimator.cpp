// Altitude / vertical-velocity estimation tests.
//
// Part one pins down the accelerometer sign convention, which had been "fixed"
// in two contradictory directions (issue A1). The convention is not a matter of
// opinion — upstream's own accelerometer code states it:
//
//   AccelSensor::begin()     sets accel.adc.z = +ACCEL_G as the at-rest default
//   AccelSensor::calibrate() seeds bias = (0, 0, +ACCEL_G) and then subtracts
//                            ACCEL_G from the measured average
//
// Both only make sense if a level, stationary aircraft reads accel.adc.z =
// +9.80665 m/s^2. That is specific force with Z up, the standard convention.
// Removing gravity to get inertial acceleration is therefore:
//
//   az_world = (accel.adc rotated to world).z - ACCEL_G
//
// Part two exercises Control::AltitudeEstimator against that convention.

#include <unity.h>

#include "HostTest.h"
#include "Control/AltitudeEstimator.h"
#include "Model.h"
#include "Sensor/AccelSensor.h"

using namespace Espfc;
using namespace Espfc::Control;

namespace {

constexpr uint32_t TICK_US = 1000;   // 1 kHz control loop
constexpr uint32_t BARO_US = 20000;  // 50 Hz barometer

float azWorld(const VectorFloat& accelBody, const Quaternion& attitude)
{
  const VectorFloat accelWorld = accelBody.getRotated(attitude);
  return accelWorld.z - ACCEL_G;
}

// Minimal rig: drives an estimator with a scripted altitude and accelerometer,
// delivering baro samples the way the real system does — by writing
// altitudeRaw and bumping sampleCount.
struct Rig
{
  Model model;
  AltitudeEstimator est{model};
  uint32_t sinceBaroUs = 0;

  Rig()
  {
    model.state.baro.present = true;
    model.state.accel.adc = VectorFloat(0.f, 0.f, ACCEL_G);
    est.begin();
  }

  void setAccelZ(float az) { model.state.accel.adc = VectorFloat(0.f, 0.f, ACCEL_G + az); }

  // Advance one control tick, publishing a baro sample when one is due.
  void tick(float baroAltitude)
  {
    HostTest::advanceMicros(TICK_US);
    sinceBaroUs += TICK_US;
    if(sinceBaroUs >= BARO_US)
    {
      sinceBaroUs = 0;
      model.state.baro.altitudeRaw = baroAltitude;
      model.state.baro.sampleCount++;
    }
    est.update();
  }

  void settle(float baroAltitude, int ticks)
  {
    for(int i = 0; i < ticks; i++) tick(baroAltitude);
  }

  float z() const { return model.state.altEst.z; }
  float vz() const { return model.state.altEst.vz; }
  bool valid() const { return model.state.altEst.valid; }
};

}

void setUp() {}
void tearDown() {}

// --- convention -----------------------------------------------------------

void test_accel_sensor_declares_z_up_at_rest()
{
  // Guards the premise of everything below: if upstream ever changes the
  // at-rest default, the gravity-removal sign has to change with it.
  Model model;
  Sensor::AccelSensor accel(model);
  accel.begin();
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, ACCEL_G, model.state.accel.adc.z);
}

void test_level_and_stationary_gives_zero_vertical_acceleration()
{
  const Quaternion level;
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.f, azWorld(VectorFloat(0.f, 0.f, ACCEL_G), level));
}

void test_accelerating_upward_is_positive()
{
  const Quaternion level;
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, azWorld(VectorFloat(0.f, 0.f, ACCEL_G + 2.0f), level));
}

void test_free_fall_is_minus_one_g()
{
  const Quaternion level;
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -ACCEL_G, azWorld(VectorFloat(0.f, 0.f, 0.f), level));
}

void test_tilted_but_not_accelerating_gives_zero_vertical_acceleration()
{
  // Held at 30 degrees roll with no net acceleration. The accelerometer still
  // measures exactly 1 g, just spread across two body axes; rotated into the
  // world frame the vertical component comes back to 1 g.
  const float roll = 30.f * (float)M_PI / 180.f;
  Quaternion tilted;
  tilted.w = cosf(roll * 0.5f);
  tilted.x = sinf(roll * 0.5f);
  tilted.y = 0.f;
  tilted.z = 0.f;

  const VectorFloat body(0.f, ACCEL_G * sinf(roll), ACCEL_G * cosf(roll)); // R^T * (0,0,g)

  TEST_ASSERT_FLOAT_WITHIN(1e-2f, 0.f, azWorld(body, tilted));

  // The naive body-frame-only reading really is badly wrong in this case.
  TEST_ASSERT_FLOAT_WITHIN(1e-2f, -1.314f, body.z - ACCEL_G);
}

// --- estimator ------------------------------------------------------------

void test_starts_invalid_until_reference_converges()
{
  Rig rig;
  TEST_ASSERT_FALSE(rig.valid());
  rig.settle(100.f, 10); // a handful of baro samples
  TEST_ASSERT_FALSE(rig.valid());
  rig.settle(100.f, 3000); // plenty
  TEST_ASSERT_TRUE(rig.valid());
}

void test_reference_makes_startup_altitude_zero()
{
  // The barometer reads 137 m above sea level on the bench; the estimator must
  // report height above where it started, not above sea level.
  Rig rig;
  rig.settle(137.f, 3000);
  TEST_ASSERT_TRUE(rig.valid());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.f, rig.z());
}

void test_stationary_hover_reads_zero_climb_rate()
{
  Rig rig;
  rig.settle(10.f, 3000);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.f, rig.vz());
}

void test_steady_climb_is_tracked()
{
  // Rising at exactly 1 m/s. At constant velocity there is no inertial
  // acceleration, so the accelerometer still reads 1 g and the whole signal
  // has to come from the barometer.
  Rig rig;
  rig.settle(0.f, 3000);
  TEST_ASSERT_TRUE(rig.valid());

  float alt = 0.f;
  for(int i = 0; i < 5000; i++)
  {
    alt += 1.0f * (TICK_US * 1e-6f);
    rig.tick(alt);
  }

  TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.0f, rig.vz());
  TEST_ASSERT_FLOAT_WITHIN(0.3f, alt, rig.z());
}

void test_descent_is_negative()
{
  Rig rig;
  rig.settle(20.f, 3000);

  float alt = 20.f;
  for(int i = 0; i < 5000; i++)
  {
    alt -= 0.5f * (TICK_US * 1e-6f);
    rig.tick(alt);
  }

  TEST_ASSERT_FLOAT_WITHIN(0.1f, -0.5f, rig.vz());
}

void test_acceleration_moves_estimate_before_baro_does()
{
  // The point of blending accel in at all: a step in vertical acceleration
  // must show up in the climb rate well inside one baro interval.
  Rig rig;
  rig.settle(0.f, 3000);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.f, rig.vz());

  rig.setAccelZ(4.0f); // 4 m/s^2 up
  for(int i = 0; i < 10; i++) // 10 ms — half a baro interval
  {
    HostTest::advanceMicros(TICK_US);
    rig.est.update();
  }

  // 4 m/s^2 for 10 ms is 0.04 m/s. Require most of it to have arrived.
  TEST_ASSERT_TRUE(rig.vz() > 0.03f);
}

void test_works_when_altitude_arrives_over_mavlink()
{
  // The SITL/HIL configuration, and the regression this whole change exists
  // for. There is no baro device, so BaroSensor never runs; altitude arrives
  // from MAVLink HIL_SENSOR straight into BaroState. The estimator must still
  // produce a climb rate.
  //
  // Before the fix, vzEst was computed inside BaroSensor::updateAltitude(),
  // which never executes without a device — so the cascaded altitude
  // controller read a permanently zero velocity and had no inner-loop feedback
  // at all.
  Rig rig;
  TEST_ASSERT_NULL(rig.model.state.baro.dev); // no hardware, as in SITL
  rig.model.state.mavlink.hilMode = true;

  rig.settle(0.f, 3000);
  TEST_ASSERT_TRUE(rig.valid());

  float alt = 0.f;
  for(int i = 0; i < 5000; i++)
  {
    alt += 1.5f * (TICK_US * 1e-6f);
    rig.tick(alt);
  }

  TEST_ASSERT_FLOAT_WITHIN(0.15f, 1.5f, rig.vz());
}

void test_reset_clears_estimate()
{
  Rig rig;
  rig.settle(0.f, 3000);
  float alt = 0.f;
  for(int i = 0; i < 2000; i++) { alt += 0.002f; rig.tick(alt); }
  TEST_ASSERT_TRUE(rig.vz() > 0.5f);

  rig.est.reset();
  TEST_ASSERT_FALSE(rig.valid());
  TEST_ASSERT_EQUAL_FLOAT(0.f, rig.z());
  TEST_ASSERT_EQUAL_FLOAT(0.f, rig.vz());
}

void test_large_time_gap_does_not_explode()
{
  // A stalled loop must not turn into a huge integration step.
  Rig rig;
  rig.settle(0.f, 3000);

  rig.setAccelZ(5.0f);
  HostTest::advanceMicros(5000000); // 5 second gap
  rig.est.update();

  // dt is clamped, so at most one DT_MAX (20 ms) step of 5 m/s^2 = 0.1 m/s.
  TEST_ASSERT_TRUE(fabsf(rig.vz()) < 0.5f);
  TEST_ASSERT_TRUE(std::isfinite(rig.z()));
  TEST_ASSERT_TRUE(std::isfinite(rig.vz()));
}

void test_does_nothing_without_a_barometer()
{
  Model model;
  model.state.baro.present = false;
  AltitudeEstimator est(model);
  est.begin();

  for(int i = 0; i < 100; i++)
  {
    HostTest::advanceMicros(TICK_US);
    est.update();
  }

  TEST_ASSERT_FALSE(model.state.altEst.valid);
  TEST_ASSERT_EQUAL_FLOAT(0.f, model.state.altEst.vz);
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
  RUN_TEST(test_starts_invalid_until_reference_converges);
  RUN_TEST(test_reference_makes_startup_altitude_zero);
  RUN_TEST(test_stationary_hover_reads_zero_climb_rate);
  RUN_TEST(test_steady_climb_is_tracked);
  RUN_TEST(test_descent_is_negative);
  RUN_TEST(test_acceleration_moves_estimate_before_baro_does);
  RUN_TEST(test_works_when_altitude_arrives_over_mavlink);
  RUN_TEST(test_reset_clears_estimate);
  RUN_TEST(test_large_time_gap_does_not_explode);
  RUN_TEST(test_does_nothing_without_a_barometer);
  return UNITY_END();
}
