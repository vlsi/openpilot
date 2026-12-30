import os
from unittest import mock

os.environ.setdefault("SCALE", "1")  # otherwise importing gui_app queries the monitor

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.layouts.settings.toggles import TogglesLayout
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app


class SubMasterStub(dict):
  updated = {"selfdriveState": True}


class TestFollowingDistanceRow(OpenpilotTestCase):
  def layout(self, stored_gap):
    for name in ("font", "texture"):  # loading them needs a window
      patcher = mock.patch.object(gui_app, name)
      patcher.start()
      self.addCleanup(patcher.stop)
    Params().put("FollowGap", stored_gap, block=True)
    layout = TogglesLayout()
    return layout, layout._toggles["FollowGap"].action_item

  def test_row_shows_the_distances_in_the_selected_units(self):
    layout, row = self.layout(2)
    for metric, title, labels in (
      (True, "Distance at 60 km/h", ["27 m", "30 m", "36 m", "43 m", "49 m"]),
      (False, "Distance at 40 mph", ["93 ft", "105 ft", "125 ft", "149 ft", "172 ft"]),
    ):
      with self.subTest(metric=metric), mock.patch.object(ui_state, "is_metric", metric):
        self.assertEqual((layout._toggles["FollowGap"].title, [label() for label in row.buttons]), (title, labels))

  def test_buttons_store_the_distance(self):
    _, row = self.layout(3)
    for button, expected in ((0, 1), (4, 5)):
      with self.subTest(button=button):
        row.callback(button)
        self.assertEqual(Params().get("FollowGap"), expected)

  def test_reopened_screen_shows_a_distance_changed_meanwhile(self):
    layout, row = self.layout(4)
    Params().put("FollowGap", 2, block=True)
    layout.show_event()
    self.assertEqual(row.selected_button, 1)

  def test_open_screen_follows_the_distance_switch(self):
    layout, row = self.layout(4)
    sm = SubMasterStub(selfdriveState=log.SelfdriveState(followGap=5))
    with mock.patch.object(ui_state, "sm", sm), mock.patch.object(ui_state, "started", True):
      layout._update_state()
    self.assertEqual(row.selected_button, 4)
