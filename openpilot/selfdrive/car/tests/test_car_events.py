from opendbc.car import DT_CTRL
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.car_events import CarEvents, STEER_RESUME_FRAMES
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, Events

EventName = log.OnroadEvent.EventName
SteerControlType = car.CarParams.SteerControlType


class TestSteerFaultEvents(OpenpilotTestCase):
  def setup_method(self):
    self.setup_car()

  def setup_car(self, brand='hyundai', steer_control_type=SteerControlType.angle):
    CP = car.CarParams.new_message(brand=brand, carFingerprint='KIA_EV9', steerControlType=steer_control_type)
    self.car_events = CarEvents(CP)
    self.CS_prev = car.CarState.new_message()

  def step(self, fault=False, pressed=True, lat_active=True, gain=0.12, standstill=False, frames=1):
    """Returns the steering fault events on each frame."""
    ret = []
    for _ in range(frames):
      CS = car.CarState.new_message(steerFaultTemporary=fault, steeringPressed=pressed, standstill=standstill, vEgo=30.)
      CC = car.CarControl.new_message(latActive=lat_active)
      CO = car.CarOutput.new_message()
      CO.actuatorsOutput.torqueOutputCan = gain
      names = self.car_events.update(CS, self.CS_prev, CC, CO).names
      self.CS_prev = CS
      ret.append([n for n in names if n in (EventName.steerTempUnavailable, EventName.steerTempUnavailableSilent)])
    return ret

  def test_warns_while_pressed(self):
    assert self.step(frames=50) == [[]] * 50
    assert self.step(fault=True, lat_active=False, gain=0, frames=15) == [[EventName.steerTempUnavailableSilent]] * 15
    # still off until we send a nonzero gain
    assert self.step(lat_active=False, gain=0, frames=2) == [[EventName.steerTempUnavailableSilent]] * 2
    assert self.step(gain=0, frames=386) == [[EventName.steerTempUnavailableSilent]] * 386
    assert self.step(gain=0.004, frames=50) == [[]] * 50

  def test_clears_when_lateral_off(self):
    self.step(frames=10)
    self.step(fault=True, lat_active=False, gain=0, frames=15)
    events = self.step(lat_active=False, gain=0, frames=100)
    assert sum(map(len, events)) <= STEER_RESUME_FRAMES
    # nothing left over for the next engagement
    assert self.step(gain=0, frames=10) == [[]] * 10

  def test_hands_off_keeps_soft_disable(self):
    self.step(pressed=False, frames=int(2 / DT_CTRL))
    assert self.step(fault=True, pressed=False, lat_active=False, gain=0, frames=20) == [[EventName.steerTempUnavailable]] * 20

  def test_quiet_without_fault(self):
    # driver override, assist ramped to zero, lateral toggled
    assert self.step(gain=0, frames=50) == [[]] * 50
    assert self.step(lat_active=False, gain=0, frames=50) == [[]] * 50

  def test_quiet_at_standstill(self):
    assert self.step(fault=True, standstill=True, lat_active=False, gain=0, frames=20) == [[]] * 20

  def test_other_cars_unchanged(self):
    for brand, control in (('hyundai', SteerControlType.torque), ('toyota', SteerControlType.angle)):
      self.setup_car(brand, control)
      self.step(frames=10)
      assert self.step(fault=True, lat_active=False, gain=0, frames=20) == [[]] * 20

  def test_shown_over_lane_change(self):
    # lane change prompts come and go around the fault, they shouldn't hide the warning
    AM = AlertManager()
    for frame in range(100):
      events = Events()
      events.add(EventName.preLaneChangeLeft if frame > 40 else EventName.laneChange)
      if 20 <= frame < 40:
        events.add(EventName.steerTempUnavailableSilent)
      AM.add_many(frame, events.create_alerts([ET.WARNING]))
      AM.process_alerts(frame, set())
      if frame >= 20:
        assert AM.current_alert.alert_type.startswith('steerTempUnavailableSilent')

    # a car in the blindspot still takes over
    events.add(EventName.laneChangeBlocked)
    AM.add_many(100, events.create_alerts([ET.WARNING]))
    AM.process_alerts(100, set())
    assert AM.current_alert.alert_type.startswith('laneChangeBlocked')
