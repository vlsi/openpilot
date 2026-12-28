from unittest import mock

from opendbc.car.car_helpers import interfaces
from opendbc.car.volkswagen.values import CAR
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.controlsd import Controls


class TestControlsd(OpenpilotTestCase):
  def test_cluster_gets_the_selected_following_distance(self):
    CP = interfaces[CAR.SKODA_SUPERB_MK3].get_non_essential_params(CAR.SKODA_SUPERB_MK3)
    Params().put("CarParams", CP.to_bytes(), block=True)
    controls = Controls()
    for gap in (1, 5):
      with self.subTest(gap=gap):
        controls.sm.data["selfdriveState"] = log.SelfdriveState(followGap=gap, personality="standard")
        with mock.patch.object(controls, "pm") as pm:
          controls.publish(*controls.state_control())
        messages = dict(call.args for call in pm.send.call_args_list)
        self.assertEqual(messages["carControl"].carControl.hudControl.leadDistanceBars, gap)
