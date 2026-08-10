// Cascaded altitude controller tests.
//
// AltController is a two-loop controller: a 10 Hz outer loop turning altitude
// error into a climb-rate setpoint, and a loop-rate inner loop turning
// climb-rate error into a throttle delta. These tests cover the contract the
// design spec claims: output clamping, integrator anti-windup, reset on
// disarm, and — most importantly — that the inner loop actually responds to
// the velocity estimate.

#include <unity.h>

#include "HostTest.h"
#include "Control/AltController.h"
#include "Model.h"

using namespace Espfc;
using namespace Espfc::Control;

namespace {

constexpr uint32_t LOOP_RATE = 1000;
constexpr uint32_t LOOP_US = 1000000u / LOOP_RATE;

// Put a Model into the state the controller expects: loop rate known, baro
// bias converged, level attitude.
void prepare(Model& model)
{
  model.state.loopTimer.rate = LOOP_RATE;
  model.state.baro.present = true;
  model.state.baro.altitudeBiasSamples = 0;
  model.state.baro.altitudeFiltered = 0.f;
  model.state.baro.vzEst = 0.f;
}

// Run the controller for a number of loop ticks, advancing the clock.
void run(AltController& ctrl, float target, int ticks)
{
  for(int i = 0; i < ticks; i++)
  {
    HostTest::advanceMicros(LOOP_US);
    ctrl.update(target);
  }
}

}

void setUp() {}
void tearDown() {}

void test_output_starts_at_zero()
{
  Model model;
  prepare(model);
  AltController ctrl(model);
  ctrl.init();
  TEST_ASSERT_EQUAL_FLOAT(0.f, ctrl.getThrottleDelta());
}

void test_dt_matches_loop_rate()
{
  Model model;
  prepare(model);
  AltController ctrl(model);
  ctrl.init();
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f / LOOP_RATE, ctrl.getDt());
}

void test_below_target_commands_more_throttle()
{
  Model model;
  prepare(model);
  model.state.baro.altitudeFiltered = 0.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 5.0f, 500); // 500 ms, target 5 m above current altitude

  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() > 0.f);
}

void test_above_target_commands_less_throttle()
{
  Model model;
  prepare(model);
  model.state.baro.altitudeFiltered = 10.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 5.0f, 500);

  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() < 0.f);
}

void test_output_is_clamped()
{
  Model model;
  prepare(model);
  model.state.baro.altitudeFiltered = 0.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 1000.0f, 20000); // absurd target, 20 s of integration

  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() <= 0.4f);
  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() >= -0.4f);
}

void test_integrator_does_not_wind_up()
{
  Model model;
  prepare(model);
  model.state.baro.altitudeFiltered = 0.f;

  AltController ctrl(model);
  ctrl.init();

  // Saturate hard for 30 s.
  run(ctrl, 1000.0f, 30000);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.4f, ctrl.getThrottleDelta());

  // Target reached and overshot: the output must come off the rail promptly,
  // not sit saturated while a wound-up integrator unwinds.
  model.state.baro.altitudeFiltered = 1010.f;
  model.state.baro.vzEst = 0.f;
  run(ctrl, 1000.0f, 200); // 200 ms

  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() < 0.4f);
}

void test_inner_loop_responds_to_velocity_estimate()
{
  // The whole point of the cascade: climbing too fast must reduce throttle
  // even when still below the target altitude.
  Model model;
  prepare(model);
  model.state.baro.altitudeFiltered = 0.f;

  AltController slow(model);
  slow.init();
  run(slow, 5.0f, 100);
  const float deltaWithoutClimb = slow.getThrottleDelta();

  Model model2;
  prepare(model2);
  model2.state.baro.altitudeFiltered = 0.f;
  model2.state.baro.vzEst = 5.0f; // climbing much faster than commanded

  AltController fast(model2);
  fast.init();
  run(fast, 5.0f, 100);
  const float deltaWithClimb = fast.getThrottleDelta();

  TEST_ASSERT_TRUE(deltaWithClimb < deltaWithoutClimb);
}

void test_init_clears_state()
{
  Model model;
  prepare(model);
  model.state.baro.altitudeFiltered = 0.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 100.0f, 5000);
  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() > 0.1f);

  ctrl.init();
  TEST_ASSERT_EQUAL_FLOAT(0.f, ctrl.getThrottleDelta());
}

void test_outer_loop_waits_for_bias_convergence()
{
  // Before the baro bias has converged, altitude is meaningless. The outer
  // loop must not act on it.
  Model model;
  prepare(model);
  model.state.baro.altitudeBiasSamples = 40; // still converging
  model.state.baro.altitudeFiltered = 0.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 50.0f, 1000);

  // vzSp stayed 0, vzEst is 0, so there is no error to act on.
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.f, ctrl.getThrottleDelta());
}

int main()
{
  HostTest::begin();

  UNITY_BEGIN();
  RUN_TEST(test_output_starts_at_zero);
  RUN_TEST(test_dt_matches_loop_rate);
  RUN_TEST(test_below_target_commands_more_throttle);
  RUN_TEST(test_above_target_commands_less_throttle);
  RUN_TEST(test_output_is_clamped);
  RUN_TEST(test_integrator_does_not_wind_up);
  RUN_TEST(test_inner_loop_responds_to_velocity_estimate);
  RUN_TEST(test_init_clears_state);
  RUN_TEST(test_outer_loop_waits_for_bias_convergence);
  return UNITY_END();
}
