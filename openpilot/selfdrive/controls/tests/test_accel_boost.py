from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from opendbc.car.structs import car

BOOSTED, NOT_BOOSTED = 1.25, 1.0


class TestAccelBoostAfterLeadLost(OpenpilotTestCase):
  def setup_method(self):
    self.boost = AccelBoost()

  def drive(self, seconds, lead_one=False, lead_two=False):
    """Accel for a model request of 1 m/s^2, with a plan that speeds up from 20 to 25 m/s."""
    model = log.ModelDataV2()
    model.position.x, model.position.t = [0., 250.], [0., 10.]
    LeadData = log.RadarState.LeadData
    sm = {
      'carState': car.CarState(vEgo=20.),
      'modelV2': model,
      'radarState': log.RadarState(leadOne=LeadData(present=lead_one), leadTwo=LeadData(present=lead_two)),
      'selfdriveState': log.SelfdriveState(personality=log.LongitudinalPersonality.standard),
    }
    for _ in range(round(seconds / DT_MDL)):
      accel = self.boost.update(sm, 1., 0.)
    return round(float(accel), 2)

  def test_boost_stops_for_3_s_after_the_lead_is_lost(self):
    lead_one, lead_two, both = {"lead_one": True}, {"lead_two": True}, {"lead_one": True, "lead_two": True}
    for name, before, after in (("lead one", lead_one, {}), ("lead two", lead_two, {}), ("both", both, {}), ("lead one, lead two stays", both, lead_two)):
      with self.subTest(name):
        self.boost = AccelBoost()
        accel = [self.drive(8.), self.drive(5., **before), self.drive(0.1, **after), self.drive(2.8, **after)]
        self.assertEqual(accel, [BOOSTED, BOOSTED, NOT_BOOSTED, NOT_BOOSTED], "no lead yet, following, lost for 0.1 s, for 2.9 s")
        self.assertGreater(self.drive(0.2, **after), NOT_BOOSTED, "lost for 3.1 s")
        self.assertEqual(self.drive(7., **after), BOOSTED, "lost for 10 s")

  def test_boost_stays_off_when_the_lead_comes_back(self):
    self.drive(8., lead_one=True)
    self.drive(0.1)
    accel = [self.drive(DT_MDL, lead_one=True), self.drive(2.7, lead_one=True), self.drive(7., lead_one=True)]
    self.assertEqual(accel, [NOT_BOOSTED, NOT_BOOSTED, BOOSTED], "0.15 s, 2.85 s, 9.85 s after the loss")

  def test_boost_stays_off_for_3_s_after_the_last_of_two_losses(self):
    self.drive(8., lead_one=True)
    self.drive(2.5)
    self.drive(0.1, lead_one=True)
    self.assertEqual([self.drive(2.5), self.drive(7.5)], [NOT_BOOSTED, BOOSTED], "2.5 s, 10 s after the second loss")

  def test_boost_stays_on_while_lead_one_is_tracked(self):
    for name, before, after in (("lead two is lost", {"lead_one": True, "lead_two": True}, {"lead_one": True}),
                                ("lead two becomes lead one", {"lead_two": True}, {"lead_one": True})):
      with self.subTest(name):
        self.boost = AccelBoost()
        self.drive(8., **before)
        self.assertEqual(self.drive(0.1, **after), BOOSTED)
