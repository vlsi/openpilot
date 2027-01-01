import itertools
import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized_class
from openpilot.cereal import log
from openpilot.selfdrive.car.cruise import VCruiseHelper, is_resume_blocked, V_CRUISE_MIN, V_CRUISE_MAX, V_CRUISE_INITIAL, \
                                              V_CRUISE_UNSET, CRUISE_LONG_PRESS, IMPERIAL_INCREMENT
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type


def run_cruise_simulation(cruise, personality, t_end=20.):
  man = Maneuver(
    '',
    duration=t_end,
    initial_speed=max(cruise - 1., 0.0),
    lead_relevancy=True,
    initial_distance_lead=100,
    cruise_values=[cruise],
    prob_lead_values=[0.0],
    breakpoints=[0.],
    personality=personality,
  )
  valid, output = man.evaluate()
  assert valid
  return output[-1, 3]


@parameterized_class(("personality", "speed"), itertools.product(
                      log.LongitudinalPersonality.schema.enumerants, # personality
                      [5,35])) # speed
class TestCruiseSpeed(OpenpilotTestCase):
  personality: str
  speed: int

  def test_cruise_speed(self):
    print(f'Testing {self.speed} m/s')
    cruise_speed = float(self.speed)

    simulation_steady_state = run_cruise_simulation(cruise_speed, self.personality)
    self.assertAlmostEqual(simulation_steady_state, cruise_speed, delta=.01, msg=f'Did not reach {self.speed} m/s')


# TODO: test pcmCruise
@parameterized_class(('pcm_cruise',), [(False,)])
class TestVCruiseHelper(OpenpilotTestCase):
  pcm_cruise: bool

  def setup_method(self):
    self.CP = car.CarParams(pcmCruise=self.pcm_cruise)
    self.v_cruise_helper = VCruiseHelper(self.CP)
    self.reset_cruise_speed_state()

  def reset_cruise_speed_state(self):
    # Two resets previous cruise speed
    for _ in range(2):
      self.v_cruise_helper.update_v_cruise(car.CarState(cruiseState={"available": False}), enabled=False, is_metric=False)

  def enable(self, v_ego):
    # Simulates user pressing set with a current speed
    self.v_cruise_helper.initialize_v_cruise(car.CarState(vEgo=v_ego), V_CRUISE_INITIAL)

  def test_adjust_speed(self):
    """
    Asserts speed changes on falling edges of buttons.
    """

    self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

    for btn in (ButtonType.accelCruise, ButtonType.decelCruise):
      for pressed in (True, False):
        CS = car.CarState(cruiseState={"available": True})
        CS.buttonEvents = [ButtonEvent(type=btn, pressed=pressed)]

        self.v_cruise_helper.update_v_cruise(CS, enabled=True, is_metric=False)
        assert pressed == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_rising_edge_enable(self):
    """
    Some car interfaces may enable on rising edge of a button,
    ensure we don't adjust speed if enabled changes mid-press.
    """

    # NOTE: enabled is always one frame behind the result from button press in controlsd
    for enabled, pressed in ((False, False),
                             (False, True),
                             (True, False)):
      CS = car.CarState(cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=ButtonType.decelCruise, pressed=pressed)]
      self.v_cruise_helper.update_v_cruise(CS, enabled=enabled, is_metric=False)
      if pressed:
        self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

      # Expected diff on enabling. Speed should not change on falling edge of pressed
      assert (not pressed) == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_resume_in_standstill(self):
    """
    Asserts we don't increment set speed if user presses resume/accel to exit cruise standstill.
    """

    self.enable(0)

    for standstill in (True, False):
      for pressed in (True, False):
        CS = car.CarState(cruiseState={"available": True, "standstill": standstill})
        CS.buttonEvents = [ButtonEvent(type=ButtonType.accelCruise, pressed=pressed)]
        self.v_cruise_helper.update_v_cruise(CS, enabled=True, is_metric=False)

        # speed should only update if not at standstill and button falling edge
        should_equal = standstill or pressed
        assert should_equal == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_set_gas_pressed(self):
    """
    Asserts pressing set while enabled with gas pressed sets
    the speed to the maximum of vEgo and current cruise speed.
    """

    for v_ego in np.linspace(0, 100, 101):
      self.reset_cruise_speed_state()
      self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

      # first decrement speed, then perform gas pressed logic
      expected_v_cruise_kph = self.v_cruise_helper.v_cruise_kph - IMPERIAL_INCREMENT
      expected_v_cruise_kph = max(expected_v_cruise_kph, v_ego * CV.MS_TO_KPH)  # clip to min of vEgo
      expected_v_cruise_kph = float(np.clip(round(expected_v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX))

      CS = car.CarState(vEgo=float(v_ego), gasPressed=True, cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
      self.v_cruise_helper.update_v_cruise(CS, enabled=True, is_metric=False)

      # TODO: fix skipping first run due to enabled on rising edge exception
      if v_ego == 0.0:
        continue
      assert expected_v_cruise_kph == self.v_cruise_helper.v_cruise_kph

  def test_initialize_v_cruise(self):
    """
    Asserts allowed cruise speeds on enabling with SET.
    """

    for v_ego in np.linspace(0, 100, 101):
      self.reset_cruise_speed_state()
      assert not self.v_cruise_helper.v_cruise_initialized

      self.enable(float(v_ego))
      assert V_CRUISE_INITIAL <= self.v_cruise_helper.v_cruise_kph <= V_CRUISE_MAX
      assert self.v_cruise_helper.v_cruise_initialized


class TestClusterSpeed(OpenpilotTestCase):
  def test_wheel_speed_held_at_a_set_speed_of_105_kph(self):
    for fingerprint, expected_kph in (("SKODA_SUPERB_MK3", 100.), ("HONDA_CIVIC", 105.)):
      with self.subTest(fingerprint=fingerprint):
        man = Maneuver('', duration=30., initial_speed=27., cruise_values=[105 * CV.KPH_TO_MS] * 2, car_fingerprint=fingerprint)
        _, output = man.evaluate()
        self.assertAlmostEqual(float(output[-1, 3]) * CV.MS_TO_KPH, expected_kph, delta=0.3)

  def test_set_button_takes_the_speed_shown_on_the_cluster(self):
    for fingerprint, expected_kph in (("SKODA_SUPERB_MK3", 105), ("HONDA_CIVIC", 100)):
      with self.subTest(fingerprint=fingerprint):
        helper = VCruiseHelper(car.CarParams(carFingerprint=fingerprint))
        helper.initialize_v_cruise(car.CarState(vEgo=100 * CV.KPH_TO_MS), V_CRUISE_INITIAL)
        self.assertEqual(helper.v_cruise_kph, expected_kph)


class TestVWStalk(OpenpilotTestCase):
  def make_engaged_helper(self, v_cruise_kph, brand="volkswagen"):
    helper = VCruiseHelper(car.CarParams(brand=brand))
    helper.v_cruise_kph = v_cruise_kph
    return helper

  def step(self, helper, button_events=(), enabled=True, is_metric=True, available=True, **car_state):
    CS = car.CarState(cruiseState={"available": available}, **car_state)
    CS.buttonEvents = [ButtonEvent(type=btn, pressed=pressed) for btn, pressed in button_events]
    helper.update_v_cruise(CS, enabled=enabled, is_metric=is_metric)

  def tap(self, helper, btn, is_metric=True):
    self.step(helper, [(btn, True)], is_metric=is_metric)
    self.step(helper, [(btn, False)], is_metric=is_metric)

  def test_tap_changes_set_speed(self):
    up, down, resume = ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.resumeCruise
    for name, btn, start, expected in (
      ("up from a multiple of 10", up, 40, 50),
      ("up between multiples of 10", up, 61, 70),
      ("up at the maximum", up, V_CRUISE_MAX, V_CRUISE_MAX),
      ("down from a multiple of 10", down, 40, 30),
      ("down between multiples of 10", down, 61, 60),
      ("down to the minimum", down, 10, V_CRUISE_MIN),
      ("resume from a multiple of 10", resume, 40, 41),
      ("resume from the minimum", resume, V_CRUISE_MIN, 9),
    ):
      with self.subTest(name):
        helper = self.make_engaged_helper(start)
        self.tap(helper, btn)
        self.assertEqual(expected, helper.v_cruise_kph)

  def test_tap_changes_set_speed_in_imperial_units(self):
    for name, btn, expected_mph in (("up", ButtonType.accelCruise, 35), ("resume", ButtonType.resumeCruise, 31)):
      with self.subTest(name):
        helper = self.make_engaged_helper(30 * IMPERIAL_INCREMENT)
        self.tap(helper, btn, is_metric=False)
        self.assertAlmostEqual(expected_mph * IMPERIAL_INCREMENT, helper.v_cruise_kph)

  def test_holding_for_two_intervals_steps_twice(self):
    for name, brand, btn, start, expected in (
      ("vw down", "volkswagen", ButtonType.decelCruise, 60, 40),
      ("vw resume", "volkswagen", ButtonType.resumeCruise, 40, 42),
      ("honda up between multiples of 5", "honda", ButtonType.accelCruise, 42, 50),
    ):
      with self.subTest(name):
        helper = self.make_engaged_helper(start, brand)
        self.step(helper, [(btn, True)])
        for _ in range(2 * CRUISE_LONG_PRESS):
          self.step(helper)
        self.step(helper, [(btn, False)])
        self.assertEqual(expected, helper.v_cruise_kph)

  def test_down_goes_below_current_speed_while_gas_is_pressed(self):
    helper = self.make_engaged_helper(60)
    for pressed in (True, False):
      self.step(helper, [(ButtonType.decelCruise, pressed)], gasPressed=True, vEgo=55 * CV.KPH_TO_MS)
    self.assertEqual(50, helper.v_cruise_kph)

  def test_button_held_while_cruise_was_off_is_ignored_on_release(self):
    helper = self.make_engaged_helper(60)
    self.step(helper, [(ButtonType.decelCruise, True)])
    self.step(helper, enabled=False, available=False)
    helper.v_cruise_kph = 60
    self.step(helper)
    self.step(helper, [(ButtonType.decelCruise, False)])
    self.assertEqual(60, helper.v_cruise_kph)

  def test_button_released_while_cruise_is_off_does_not_repeat(self):
    for btn in (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.resumeCruise):
      with self.subTest(btn):
        helper = self.make_engaged_helper(60)
        self.step(helper, [(btn, True)])
        self.step(helper, [(btn, False)], enabled=False, available=False)
        helper.v_cruise_kph = 60
        for _ in range(2 * CRUISE_LONG_PRESS):
          self.step(helper)
        self.assertEqual(60, helper.v_cruise_kph)

  def test_resume_that_engages_keeps_set_speed(self):
    helper = self.make_engaged_helper(40)
    self.step(helper, [(ButtonType.resumeCruise, True)], enabled=False)
    self.step(helper, [(ButtonType.resumeCruise, False)], enabled=True)
    self.assertEqual(40, helper.v_cruise_kph)

  def test_resume_while_engaged_is_ignored_on_other_brands(self):
    helper = self.make_engaged_helper(40, brand="honda")
    self.tap(helper, ButtonType.resumeCruise)
    self.assertEqual(40, helper.v_cruise_kph)

  def test_resume_without_set_speed_starts_at_current_or_initial_speed(self):
    for name, v_ego_kph, initial_speed, expected in (
      ("above the initial speed", 62, V_CRUISE_INITIAL, 62),
      ("below the initial speed", 45, 70, 70),
    ):
      with self.subTest(name):
        helper = VCruiseHelper(car.CarParams(brand="volkswagen"))
        CS = car.CarState(vEgo=v_ego_kph * CV.KPH_TO_MS)
        CS.buttonEvents = [ButtonEvent(type=ButtonType.resumeCruise, pressed=False)]
        helper.initialize_v_cruise(CS, initial_speed)
        self.assertEqual(expected, helper.v_cruise_kph)

  def test_resume_without_set_speed_is_allowed_only_for_vw_resume_button(self):
    accel, resume = ButtonType.accelCruise, ButtonType.resumeCruise
    for name, brand, btn, v_cruise, expected in (
      ("vw resume without a set speed", "volkswagen", resume, V_CRUISE_UNSET, False),
      ("vw accel without a set speed", "volkswagen", accel, V_CRUISE_UNSET, True),
      ("honda resume without a set speed", "honda", resume, V_CRUISE_UNSET, True),
      ("honda resume with a set speed", "honda", resume, 40, False),
    ):
      for pressed in (True, False):
        with self.subTest(name, pressed=pressed):
          CS = car.CarState(vCruise=float(v_cruise))
          CS.buttonEvents = [ButtonEvent(type=btn, pressed=pressed)]
          self.assertEqual(expected, is_resume_blocked(car.CarParams(brand=brand), CS))
