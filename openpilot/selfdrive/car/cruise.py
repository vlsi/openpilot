import math
import numpy as np

from opendbc.car.structs import car
from openpilot.common.constants import CV


# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
  ButtonType.resumeCruise: +1,
}
CLUSTER_SPEED_RATIO = {
  "SKODA_SUPERB_MK3": 1.05,  # 1.04 to 1.06 at 55 to 130 km/h
}


def has_vw_stalk(CP) -> bool:
  """Whether the cruise stalk steps the set speed as stock VW ACC does in a metric car.

  Up and down go to the next multiple of 10 km/h. Resume adds 1 km/h while engaged, and engages
  as the set button does when there is no set speed. With imperial units the steps are 5 mph and
  1 mph, not checked against a car.
  """
  return CP.brand == "volkswagen"


def get_cluster_speed_ratio(CP) -> float:
  """Speed shown on the instrument cluster divided by the wheel speed.

  The set speed refers to the cluster speed. The ratio is 1.0 for a car whose cluster was not measured.
  """
  return CLUSTER_SPEED_RATIO.get(CP.carFingerprint, 1.0)


def is_resume_blocked(CP, CS) -> bool:
  """Whether a button press or release has to be refused because there is no set speed.

  Resume on a VW stalk is never refused: without a set speed it engages as the set button does.
  """
  if CP.pcmCruise or CS.vCruise <= V_CRUISE_MAX:
    return False
  resume_buttons = (ButtonType.accelCruise,) if has_vw_stalk(CP) else (ButtonType.accelCruise, ButtonType.resumeCruise)
  return any(b.type in resume_buttons for b in CS.buttonEvents)


class VCruiseHelper:
  def __init__(self, CP):
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.vw_stalk = has_vw_stalk(CP)
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    if self.vw_stalk:
      self.button_timers[ButtonType.resumeCruise] = 0
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric):
    self.v_cruise_kph_last = self.v_cruise_kph

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, enabled, is_metric)
        self.v_cruise_cluster_kph = self.v_cruise_kph
        self.update_button_timers(CS, enabled)
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET
      # a release that comes while cruise is unavailable is not tracked, so forget the held buttons
      for button, timer in self.button_timers.items():
        if timer:
          self.button_timers[button] = 0
          self.button_change_states[button]["enabled"] = False

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    if self.vw_stalk:
      coarse_step = button_type != ButtonType.resumeCruise
      v_cruise_delta = v_cruise_delta * ((10 if is_metric else 5) if coarse_step else 1)
    else:
      coarse_step = long_press
      v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if coarse_step and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise) and not self.vw_stalk:
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = np.clip(round(self.v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX)

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, initial_speed: int) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      v_ego_kph = CS.vEgo * get_cluster_speed_ratio(self.CP) * CV.MS_TO_KPH
      self.v_cruise_kph = int(round(np.clip(max(v_ego_kph, initial_speed), V_CRUISE_INITIAL, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph
