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
  model.state.altEst.valid = true;
  model.state.altEst.z = 0.f;
  model.state.altEst.vz = 0.f;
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

void test_dt_seeds_from_loop_rate()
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
  model.state.altEst.z = 0.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 5.0f, 500); // 500 ms, target 5 m above current altitude

  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() > 0.f);
}

void test_above_target_commands_less_throttle()
{
  Model model;
  prepare(model);
  model.state.altEst.z = 10.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 5.0f, 500);

  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() < 0.f);
}

void test_output_is_clamped()
{
  Model model;
  prepare(model);
  model.state.altEst.z = 0.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 1000.0f, 20000); // absurd target, 20 s of integration

  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() <= 0.8f);
  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() >= -0.8f);
}

void test_integrator_does_not_wind_up()
{
  Model model;
  prepare(model);
  model.state.altEst.z = 0.f;

  AltController ctrl(model);
  ctrl.init();

  // Saturate hard for 30 s.
  run(ctrl, 1000.0f, 30000);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.8f, ctrl.getThrottleDelta());

  // Target reached and overshot: the output must come off the rail promptly,
  // not sit saturated while a wound-up integrator unwinds.
  model.state.altEst.z = 1010.f;
  model.state.altEst.vz = 0.f;
  run(ctrl, 1000.0f, 200); // 200 ms

  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() < 0.8f);
}

void test_inner_loop_responds_to_velocity_estimate()
{
  // The whole point of the cascade: climbing too fast must reduce throttle
  // even when still below the target altitude.
  Model model;
  prepare(model);
  model.state.altEst.z = 0.f;

  AltController slow(model);
  slow.init();
  run(slow, 5.0f, 100);
  const float deltaWithoutClimb = slow.getThrottleDelta();

  Model model2;
  prepare(model2);
  model2.state.altEst.z = 0.f;
  model2.state.altEst.vz = 5.0f; // climbing much faster than commanded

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
  model.state.altEst.z = 0.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 100.0f, 5000);
  TEST_ASSERT_TRUE(ctrl.getThrottleDelta() > 0.1f);

  ctrl.init();
  TEST_ASSERT_EQUAL_FLOAT(0.f, ctrl.getThrottleDelta());
}

void test_outer_loop_waits_for_estimator_validity()
{
  // Before the estimator declares itself valid, height is meaningless. The
  // outer loop must not act on it.
  Model model;
  prepare(model);
  model.state.altEst.valid = false; // estimator has not converged yet
  model.state.altEst.z = 0.f;

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 50.0f, 1000);

  // vzSp stayed 0 and vz is 0, so there is no error to act on.
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.f, ctrl.getThrottleDelta());
}

void test_no_derivative_kick_on_setpoint_step()
{
  // Issue A10. The outer loop steps the velocity setpoint at 10 Hz. Taking the
  // derivative of the *error* differentiates that step across one loop tick,
  // multiplying it by the loop rate — at 1 kHz with altKdVz = 0.1 even a
  // 0.01 m/s step saturates the 0.8 authority clamp on its own.
  //
  // Derivative on measurement means a setpoint step contributes nothing to the
  // D term. Here the aircraft is exactly at its commanded climb rate, so P is
  // zero and I has had no time to build: any output is derivative kick.
  Model model;
  prepare(model);

  AltController ctrl(model);
  ctrl.init();

  // Settle with a steady climb, well inside the clamp, so the outer loop has
  // run at least once and the D-term history matches the measurement.
  model.state.altEst.z = 0.f;
  model.state.altEst.vz = 0.f;
  run(ctrl, 0.f, 200);

  // Now jump the target 10 m. The next outer-loop tick steps vzSp to its 2 m/s
  // clamp. Put the aircraft at exactly that climb rate so the velocity error is
  // zero: with D on measurement the output must stay small.
  model.state.altEst.vz = 2.0f;
  run(ctrl, 10.0f, 200);

  TEST_ASSERT_TRUE_MESSAGE(fabsf(ctrl.getThrottleDelta()) < 0.5f,
    "a setpoint step saturated the output with zero velocity error");
}

void test_derivative_opposes_acceleration()
{
  // The D term must still do its job: an accelerating climb should pull the
  // throttle back relative to the same climb at a steady rate.
  Model model;
  prepare(model);

  AltController ctrl(model);
  ctrl.init();
  run(ctrl, 5.0f, 200);
  model.state.altEst.vz = 1.0f;
  run(ctrl, 5.0f, 50);
  const float steady = ctrl.getThrottleDelta();

  // Same instant, but the climb rate is rising fast.
  HostTest::advanceMicros(LOOP_US);
  model.state.altEst.vz = 1.2f;
  ctrl.update(5.0f);
  const float accelerating = ctrl.getThrottleDelta();

  TEST_ASSERT_TRUE_MESSAGE(accelerating < steady,
    "D term did not oppose an increase in climb rate");
}

void test_dt_follows_measured_interval()
{
  // Issue A5. _dt used to be captured once from the nominal loop rate. The
  // estimator advances vz over the interval that actually elapsed, so a
  // controller dividing that by a period the loop does not really keep is
  // forming a ratio of two different clocks — and the D term is that ratio.
  // In SITL the mismatch was large enough to drive the output between both
  // authority clamps every tick.
  Model model;
  prepare(model);
  model.state.loopTimer.rate = LOOP_RATE; // the loop claims 1 kHz...

  AltController ctrl(model);
  ctrl.init();

  // ...but it actually ticks every 4 ms.
  constexpr uint32_t ACTUAL_US = 4000;
  for(int i = 0; i < 10; i++)
  {
    HostTest::advanceMicros(ACTUAL_US);
    ctrl.update(0.f);
  }

  TEST_ASSERT_FLOAT_WITHIN(1e-5f, ACTUAL_US * 1e-6f, ctrl.getDt());
}

int main()
{
  HostTest::begin();

  UNITY_BEGIN();
  RUN_TEST(test_output_starts_at_zero);
  RUN_TEST(test_dt_seeds_from_loop_rate);
  RUN_TEST(test_dt_follows_measured_interval);
  RUN_TEST(test_below_target_commands_more_throttle);
  RUN_TEST(test_above_target_commands_less_throttle);
  RUN_TEST(test_output_is_clamped);
  RUN_TEST(test_integrator_does_not_wind_up);
  RUN_TEST(test_inner_loop_responds_to_velocity_estimate);
  RUN_TEST(test_init_clears_state);
  RUN_TEST(test_outer_loop_waits_for_estimator_validity);
  RUN_TEST(test_no_derivative_kick_on_setpoint_step);
  RUN_TEST(test_derivative_opposes_acceleration);
  return UNITY_END();
}
