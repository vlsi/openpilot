import itertools
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized_class

from openpilot.cereal import log
from opendbc.car.structs import car

from openpilot.selfdrive.controls.lib.follow_gap import FOLLOW_GAP_MAX, get_follow_distance, get_lead_distance_bars, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_safe_obstacle_distance, get_stopped_equivalence_factor
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver


def desired_follow_distance(v_ego, v_lead, t_follow=None):
  if t_follow is None:
    t_follow = get_T_FOLLOW()
  return get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(v_lead)

def run_following_distance_simulation(v_lead, t_end=100.0, personality=0, follow_gap=2):
  man = Maneuver(
    '',
    duration=t_end,
    initial_speed=float(v_lead),
    lead_relevancy=True,
    initial_distance_lead=100,
    speed_lead_values=[v_lead],
    breakpoints=[0.],
    personality=personality,
    follow_gap=follow_gap,
  )
  valid, output = man.evaluate()
  assert valid
  return output[-1,2] - output[-1,1]


@parameterized_class(("personality", "follow_gap", "speed"), itertools.product(
                      [log.LongitudinalPersonality.relaxed, # personality
                       log.LongitudinalPersonality.standard,
                       log.LongitudinalPersonality.aggressive],
                      range(1, FOLLOW_GAP_MAX + 1), # follow_gap
                      [0,10,35])) # speed
class TestFollowingDistance(OpenpilotTestCase):
  personality: int
  follow_gap: int
  speed: int

  def test_following_distance(self):
    v_lead = float(self.speed)
    simulation_steady_state = run_following_distance_simulation(v_lead, personality=self.personality, follow_gap=self.follow_gap)
    correct_steady_state = desired_follow_distance(v_lead, v_lead, get_T_FOLLOW(self.follow_gap))
    abs_err_margin = 0.5 if v_lead > 0.0 else 1.15
    self.assertAlmostEqual(simulation_steady_state, correct_steady_state,
                           delta=0.2 * correct_steady_state + abs_err_margin)


class TestFollowGap(OpenpilotTestCase):
  def test_time_gap(self):
    self.assertEqual([get_T_FOLLOW(gap) for gap in (1, 2, 3, 4, 5)], [1.25, 1.45, 1.8, 2.2, 2.6])
    self.assertEqual(get_T_FOLLOW(0), 1.45, "followGap of a message that does not set it")

  def test_each_step_adds_distance(self):
    for v_lead, min_step in ((10., 1.), (35., 4.)):
      with self.subTest(v_lead=v_lead):
        distances = [run_following_distance_simulation(v_lead, follow_gap=gap) for gap in range(1, FOLLOW_GAP_MAX + 1)]
        steps = [round(float(far - near), 1) for near, far in itertools.pairwise(distances)]
        self.assertGreater(min(steps), min_step, f"distance added by each step in m: {steps}")

  def test_shown_distance_is_the_one_kept(self):
    for gap, v_lead in ((1, 10.), (2, 60 / 3.6), (5, 35.)):
      with self.subTest(gap=gap, v_lead=v_lead):
        self.assertAlmostEqual(get_follow_distance(gap, v_lead), run_following_distance_simulation(v_lead, follow_gap=gap), delta=1.)

  def test_personality_does_not_change_distance(self):
    distances = [run_following_distance_simulation(20., personality=p) for p in log.LongitudinalPersonality.schema.enumerants.values()]
    self.assertLess(max(distances) - min(distances), 0.5, f"distances in m: {distances}")

  def test_growing_the_gap_behind_a_moving_lead_brakes_gently(self):
    man = Maneuver(
      '',
      duration=60.,
      initial_speed=25.,
      lead_relevancy=True,
      initial_distance_lead=50.,
      speed_lead_values=[25.],
      breakpoints=[0.],
      follow_gap=[1] * 600 + [FOLLOW_GAP_MAX] * 601,
    )
    valid, output = man.evaluate()
    assert valid
    accel = output[600:, 5]
    self.assertLess(accel.min(), -0.05)
    self.assertGreater(accel.min(), -1.)

  def test_lead_distance_bars(self):
    for brand, gap, bars in (
      ("volkswagen", 0, 2),
      ("volkswagen", 1, 1),
      ("volkswagen", 5, 5),
      ("toyota", 0, 2),
      ("toyota", 1, 1),
      ("toyota", 3, 3),
      ("toyota", 5, 3),
    ):
      with self.subTest(brand=brand, gap=gap):
        self.assertEqual(get_lead_distance_bars(car.CarParams(brand=brand), gap), bars)
