"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import json

from openpilot.cereal import messaging, custom

from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

GREEN_LIGHT_X_THRESHOLD = 30
LEAD_DEPART_DIST_THRESHOLD = 1.0
TRIGGER_TIMER_THRESHOLD = 0.3
RECENT_MOVING_TIME = 2.0  # seconds, green light alert keeps this
LEAD_DEPART_MIN_STOP_TIME_MIN = 2
LEAD_DEPART_MIN_STOP_TIME_MAX = 10
# Local options for the lead departure alert, read from a plain JSON file so no new
# compiled params are needed on prebuilt release branches. Example:
#   {"min_stop_time": 5, "mode": "acc"}
# Without the file this branch uses LEAD_DEPART_DEFAULT_MODE and LEAD_DEPART_DEFAULT_MIN_STOP_TIME.
# Modes:
#   "stock":    original behavior, alert only while openpilot is not engaged
#   "acc":      alert only while the car's ACC is active (CRUISE_ACTIVE), incl. ACC hold at a stop
#   "acc_main": alert only while the ACC main switch is on, active or not
#   "always":   alert whether or not ACC or openpilot is engaged
LEAD_DEPART_CONFIG_PATH = "/data/lead_depart_alert.json"
LEAD_DEPART_MODES = ("stock", "acc", "acc_main", "always")
LEAD_DEPART_DEFAULT_MODE = "acc"
LEAD_DEPART_DEFAULT_MIN_STOP_TIME = 5


class E2EStates:
  INACTIVE = 0
  ARMED = 1
  CONSUMED = 2


class E2EAlertsHelper:
  def __init__(self):
    self._params = Params()
    self.frame = -1
    self.green_light_state = E2EStates.INACTIVE
    self.prev_green_light_state = E2EStates.INACTIVE
    self.lead_depart_state = E2EStates.INACTIVE
    self.prev_lead_depart_state = E2EStates.INACTIVE

    self.green_light_alert = False
    self.green_light_alert_enabled = self._params.get_bool("GreenLightAlert")
    self.lead_depart_alert = False
    self.lead_depart_alert_enabled = self._params.get_bool("LeadDepartAlert")
    self.lead_depart_min_stop_time, self.lead_depart_mode = self._read_lead_depart_config()

    self.green_light_trigger_timer = 0
    self.lead_depart_trigger_timer = 0
    self.last_lead_distance = -1
    self.last_moving_frame = -1

    self.allowed = False
    self.last_allowed = False
    self.lead_allowed = False
    self.last_lead_allowed = False
    self.has_lead = False

    self.lead_depart_arm_timer = 0
    self.lead_depart_confirmed_lead = False
    self.lead_depart_armed = False

  @staticmethod
  def _read_lead_depart_config() -> tuple[float, str]:
    min_stop_time = LEAD_DEPART_DEFAULT_MIN_STOP_TIME
    mode = LEAD_DEPART_DEFAULT_MODE
    try:
      with open(LEAD_DEPART_CONFIG_PATH) as f:
        cfg = json.load(f)
      min_stop_time = int(cfg.get("min_stop_time", LEAD_DEPART_DEFAULT_MIN_STOP_TIME))
      if "mode" in cfg:
        mode = str(cfg["mode"])
      elif "while_engaged" in cfg:  # earlier format of this patch
        mode = "always" if bool(cfg["while_engaged"]) else "stock"
    except Exception:
      pass
    if mode not in LEAD_DEPART_MODES:
      mode = LEAD_DEPART_DEFAULT_MODE
    min_stop_time = max(LEAD_DEPART_MIN_STOP_TIME_MIN, min(LEAD_DEPART_MIN_STOP_TIME_MAX, min_stop_time))
    return float(min_stop_time), mode

  def _read_params(self) -> None:
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.green_light_alert_enabled = self._params.get_bool("GreenLightAlert")
      self.lead_depart_alert_enabled = self._params.get_bool("LeadDepartAlert")
      self.lead_depart_min_stop_time, self.lead_depart_mode = self._read_lead_depart_config()

  def update_alert_trigger(self, sm: messaging.SubMaster):
    CS = sm['carState']
    CC = sm['carControl']

    model_x = sm['modelV2'].position.x
    max_idx = len(model_x) - 1
    self.has_lead = sm['radarState'].leadOne.present
    lead_dRel = sm['radarState'].leadOne.dRel

    standstill = CS.standstill
    moving = not standstill and CS.vEgo > 0.1

    if moving:
      self.last_moving_frame = self.frame
    stopped_time = float('inf') if self.last_moving_frame == -1 else (self.frame - self.last_moving_frame) * DT_MDL
    recent_moving = self.last_moving_frame == -1 or stopped_time < RECENT_MOVING_TIME

    # Green light alert: unchanged behavior
    self.allowed = not moving and not CS.gasPressed and not CC.enabled and not recent_moving

    # Lead departure alert: adjustable stop time, and which ACC state allows it
    lead_recent_moving = self.last_moving_frame == -1 or stopped_time < self.lead_depart_min_stop_time
    if self.lead_depart_mode == "acc":
      mode_ok = CS.cruiseState.enabled
    elif self.lead_depart_mode == "acc_main":
      mode_ok = CS.cruiseState.available
    elif self.lead_depart_mode == "always":
      mode_ok = True
    else:
      mode_ok = not CC.enabled
    self.lead_allowed = not moving and not CS.gasPressed and mode_ok and not lead_recent_moving

    # Green Light Alert
    green_light_trigger = False
    if self.green_light_state == E2EStates.ARMED:
      if model_x[max_idx] > GREEN_LIGHT_X_THRESHOLD:
        self.green_light_trigger_timer += 1
      else:
        self.green_light_trigger_timer = 0

      if self.green_light_trigger_timer * DT_MDL > TRIGGER_TIMER_THRESHOLD:
        green_light_trigger = True
    elif self.green_light_state != E2EStates.ARMED:
      self.green_light_trigger_timer = 0

    # Lead Departure Alert
    close_lead_valid = self.has_lead and lead_dRel < 8.0
    if self.lead_allowed and not self.last_lead_allowed and close_lead_valid:
      self.lead_depart_confirmed_lead = True
    elif not self.lead_allowed:
      self.lead_depart_confirmed_lead = False

    if self.lead_allowed and self.lead_depart_confirmed_lead and close_lead_valid:
      self.lead_depart_arm_timer += 1

      if self.lead_depart_arm_timer * DT_MDL >= 1.0:
        self.lead_depart_armed = True
    else:
      self.lead_depart_arm_timer = 0
      self.lead_depart_armed = False

    lead_depart_trigger = False
    if self.lead_depart_state == E2EStates.ARMED:
      if self.last_lead_distance == -1 or lead_dRel < self.last_lead_distance:
        self.last_lead_distance = lead_dRel

      if self.last_lead_distance != -1 and (lead_dRel - self.last_lead_distance > LEAD_DEPART_DIST_THRESHOLD):
        self.lead_depart_trigger_timer += 1
      else:
        self.lead_depart_trigger_timer = 0

      if self.lead_depart_trigger_timer * DT_MDL > TRIGGER_TIMER_THRESHOLD:
        lead_depart_trigger = True
    elif self.lead_depart_state != E2EStates.ARMED:
      self.last_lead_distance = -1
      self.lead_depart_trigger_timer = 0

    self.last_allowed = self.allowed
    self.last_lead_allowed = self.lead_allowed

    return green_light_trigger, lead_depart_trigger

  @staticmethod
  def update_state_machine(state: int, enabled: bool, allowed: bool, triggered: bool) -> tuple[int, bool]:
    if state != E2EStates.INACTIVE:
      if not allowed or not enabled:
        state = E2EStates.INACTIVE

      else:
        if state == E2EStates.ARMED:
          if triggered:
            state = E2EStates.CONSUMED

        elif state == E2EStates.CONSUMED:
          pass

    elif state == E2EStates.INACTIVE:
      if allowed and enabled:
        state = E2EStates.ARMED

    return state, triggered

  def update(self, sm: messaging.SubMaster, events_sp: EventsSP) -> None:
    self._read_params()

    green_light_trigger, lead_depart_trigger = self.update_alert_trigger(sm)

    self.prev_green_light_state = self.green_light_state
    self.prev_lead_depart_state = self.lead_depart_state

    self.green_light_state, self.green_light_alert = self.update_state_machine(
      self.green_light_state,
      self.green_light_alert_enabled,
      self.allowed and not self.has_lead,
      green_light_trigger
    )

    self.lead_depart_state, self.lead_depart_alert = self.update_state_machine(
      self.lead_depart_state,
      self.lead_depart_alert_enabled,
      self.lead_allowed and self.lead_depart_armed,
      lead_depart_trigger
    )

    if self.green_light_alert or self.lead_depart_alert:
      events_sp.add(custom.OnroadEventSP.EventName.e2eChime)

    self.frame += 1
