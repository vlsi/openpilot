from unittest import mock

from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

ButtonType = car.CarState.ButtonEvent.Type


class TestFollowGapButtons(OpenpilotTestCase):
  """The distance buttons while openpilot is disengaged."""

  @staticmethod
  def selfdrived(stored_gap, openpilot_long=True):
    Params().put("FollowGap", stored_gap, block=True)
    sd = SelfdriveD(car.CarParams(brand="volkswagen", openpilotLongitudinalControl=openpilot_long))
    sd.initialized = True
    return sd

  @staticmethod
  def send_button(sd, button, pressed=False):
    CS = car.CarState(buttonEvents=[car.CarState.ButtonEvent(type=button, pressed=pressed)])
    sd.update_events(CS)
    sd.CS_prev = CS
    alerts = sd.events.create_alerts(sd.state_machine.current_alert_types, [sd.CP, CS, sd.sm, True, 0, sd.follow_gap])
    return sd.follow_gap, [a.alert_text_1 for a in alerts if a.alert_type.startswith("personalityChanged/")]

  def test_release_selects_and_shows_the_distance(self):
    for name, gap, button, expected in (
      ("closer", 3, ButtonType.gapDecreaseCruise, 2),
      ("closer at the closest", 1, ButtonType.gapDecreaseCruise, 1),
      ("farther", 3, ButtonType.gapIncreaseCruise, 4),
      ("farther at the farthest", 5, ButtonType.gapIncreaseCruise, 5),
      ("cycle", 3, ButtonType.gapAdjustCruise, 2),
      ("cycle from the closest", 1, ButtonType.gapAdjustCruise, 5),
    ):
      with self.subTest(name):
        self.assertEqual(self.send_button(self.selfdrived(gap), button), (expected, [f"Following Distance: {expected} of 5"]))

  def test_distance_is_unchanged(self):
    for name, button, pressed, openpilot_long in (
      ("press without release", ButtonType.gapIncreaseCruise, True, True),
      ("release of another button", ButtonType.accelCruise, False, True),
      ("stock longitudinal control", ButtonType.gapIncreaseCruise, False, False),
    ):
      with self.subTest(name):
        self.assertEqual(self.send_button(self.selfdrived(3, openpilot_long), button, pressed), (3, []))

  def test_missed_car_state_does_not_repeat_the_step(self):
    sd = self.selfdrived(3)
    self.send_button(sd, ButtonType.gapIncreaseCruise)
    sd.step()  # no carState is published, so this reuses the previous one
    self.assertEqual(sd.follow_gap, 4)

  def test_selected_distance_is_stored(self):
    Params().put("LongitudinalPersonality", 2, block=True)
    sd = self.selfdrived(3)
    self.send_button(sd, ButtonType.gapIncreaseCruise)
    sd.sync_follow_gap()
    self.assertEqual((sd.follow_gap, Params().get("FollowGap")), (4, 4), "(active, stored)")
    self.assertEqual(Params().get("LongitudinalPersonality"), 2, "LongitudinalPersonality")

  def test_distance_from_the_settings_screen_is_used(self):
    sd = self.selfdrived(2)
    Params().put("FollowGap", 5, block=True)
    sd.sync_follow_gap()
    self.assertEqual(sd.follow_gap, 5)

  def test_settings_screen_restores_the_distance_after_a_button(self):
    sd = self.selfdrived(2)
    self.send_button(sd, ButtonType.gapIncreaseCruise)
    sd.sync_follow_gap()
    Params().put("FollowGap", 2, block=True)
    sd.sync_follow_gap()
    self.assertEqual((sd.follow_gap, Params().get("FollowGap")), (2, 2), "(active, stored)")

  def test_settings_screen_wins_over_a_button_not_yet_stored(self):
    sd = self.selfdrived(2)
    self.send_button(sd, ButtonType.gapIncreaseCruise)
    Params().put("FollowGap", 5, block=True)
    sd.sync_follow_gap()
    self.assertEqual((sd.follow_gap, Params().get("FollowGap")), (5, 5), "(active, stored)")

  def test_change_while_storing_is_kept(self):
    for name, change, expected in (
      ("button", lambda sd: self.send_button(sd, ButtonType.gapIncreaseCruise), 4),
      ("settings screen", lambda sd: Params().put("FollowGap", 5, block=True), 5),
    ):
      with self.subTest(name):
        sd = self.selfdrived(2)
        self.send_button(sd, ButtonType.gapIncreaseCruise)
        put = sd.params.put

        def put_then_change(*args, sd=sd, put=put, change=change, **kwargs):
          put(*args, **kwargs)
          sd.params.put = put
          change(sd)

        sd.params.put = put_then_change
        sd.sync_follow_gap()
        sd.sync_follow_gap()
        self.assertEqual((sd.follow_gap, Params().get("FollowGap")), (expected, expected), "(active, stored)")

  def test_failed_write_keeps_the_distance_and_is_retried(self):
    sd = self.selfdrived(2)
    self.send_button(sd, ButtonType.gapIncreaseCruise)
    with mock.patch.object(sd.params, "put"):
      sd.sync_follow_gap()
      sd.sync_follow_gap()
    self.assertEqual((sd.follow_gap, Params().get("FollowGap")), (3, 2), "(active, stored) while writes fail")
    sd.sync_follow_gap()
    self.assertEqual((sd.follow_gap, Params().get("FollowGap")), (3, 3), "(active, stored)")

  def test_selected_distance_is_published(self):
    sd = self.selfdrived(3)
    self.send_button(sd, ButtonType.gapIncreaseCruise)
    with mock.patch.object(sd, "pm") as pm:
      sd.publish_selfdriveState(sd.CS_prev)
    messages = dict(call.args for call in pm.send.call_args_list)
    self.assertEqual(messages["selfdriveState"].selfdriveState.followGap, 4)
