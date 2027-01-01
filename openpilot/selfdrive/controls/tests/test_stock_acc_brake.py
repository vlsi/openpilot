import numpy as np

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

LongitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource

STEPS = 301  # 15 s
START, END = 100, 200  # the radar requests braking from 5 to 10 s


def run(brake_request, v_cruise=20., **kwargs):
  """Simulated ego accel from a start at 20 m/s."""
  requests = np.zeros(STEPS)
  requests[START:END] = brake_request
  man = Maneuver('', duration=(STEPS - 1) * DT_MDL, initial_speed=20., cruise_values=[v_cruise, v_cruise], stock_acc_brake_request=requests, **kwargs)
  _, output = man.evaluate()
  return output[:, 5]


class TestStockAccBrake(OpenpilotTestCase):
  def test_hard_request_is_followed(self):
    for request in (-1.0, -2.0, -3.5):
      with self.subTest(request=request):
        self.assertAlmostEqual(run(request)[START + 40], request, places=2)

  def test_medium_request_limits_acceleration_in_proportion(self):
    self.assertAlmostEqual(run(-0.75, v_cruise=40.)[START + 40], 0.5, places=2)

  def test_car_stopped_by_a_request_moves_off_only_when_the_way_is_clear(self):
    stopped_lead = {"lead_relevancy": True, "initial_distance_lead": 3., "speed_lead_values": [0., 0.]}
    for name, request_steps, lead, expected in (("request continues", 200, {}, True),
                                                ("request ended, no lead", 100, {}, False),
                                                ("request ended, stopped lead 3 m ahead", 100, stopped_lead, True)):
      with self.subTest(name):
        requests = np.where(np.arange(201) < request_steps, -2., 0.)
        man = Maneuver('', duration=10., initial_speed=0.2, cruise_values=[20., 20.], stock_acc_brake_request=requests, **lead)
        _, output = man.evaluate()
        self.assertEqual(output[100, 3], 0., "ego speed after 5 s of the request")
        self.assertEqual(man.planner.output_should_stop, expected, "shouldStop at the end")

  def test_request_is_bounded_by_the_accel_limit(self):
    self.assertAlmostEqual(run(-4.6)[START + 40], -3.5, places=2)

  def test_soft_request_does_not_limit_acceleration(self):
    accel = run(-0.5, v_cruise=40.)
    self.assertGreater(accel[START:END].min(), 1.0)
    np.testing.assert_array_equal(accel, run(0.0, v_cruise=40.))

  def test_plan_source_is_the_strongest_braking(self):
    for name, v_cruise, expected in (("radar", 20., LongitudinalPlanSource.stockAcc), ("set speed far below", 5., LongitudinalPlanSource.cruise)):
      with self.subTest(name):
        man = Maneuver('', duration=1., initial_speed=20., cruise_values=[v_cruise, v_cruise], stock_acc_brake_request=-1.0)
        man.evaluate()
        self.assertEqual(man.planner.mpc.source, expected)

  def test_braking_builds_up_and_releases_within_jerk_limits(self):
    jerk = np.diff(run(-2.0)) / DT_MDL
    self.assertAlmostEqual(jerk[:END].min(), -2.5, places=2)
    self.assertAlmostEqual(jerk[START:].max(), 1.0, places=2)

  def test_braking_for_a_stopped_lead_is_not_reduced(self):
    lead = {"lead_relevancy": True, "initial_distance_lead": 130., "speed_lead_values": [0., 0.]}
    without_request = run(0.0, **lead)
    self.assertLess(without_request[START:END].min(), -1.2)
    self.assertLessEqual(run(-1.0, **lead)[START:END].min(), without_request[START:END].min() + 0.05)

  def test_engaging_while_the_radar_requests_braking_starts_gently(self):
    accel = run(-2.0, enabled=np.arange(STEPS) >= START + 20)
    self.assertGreater(accel[START + 21], -0.3)
    self.assertAlmostEqual(accel[START + 60], -2.0, places=2)
