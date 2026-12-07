from opendbc.can.packer import CANPacker
from opendbc.car import Bus
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.mercedes.mercedescan import create_steering_control
from opendbc.car.mercedes.values import CarControllerParams


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self.apply_force_last = 0

  def update(self, CC, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    # DTQ_Rq1 replaces the gateway's message on CAN E2: send it every cycle, copying the stock request when not steering
    if self.frame % self.params.STEER_STEP == 0:
      if CC.latActive:
        new_force = int(round(actuators.torque * self.params.STEER_MAX))
        apply_force = apply_driver_steer_torque_limits(new_force, self.apply_force_last, CS.out.steeringTorque * 100, self.params)
      else:
        apply_force = 0

      self.apply_force_last = apply_force
      counter = (self.frame // self.params.STEER_STEP) % 16
      can_sends.append(create_steering_control(self.packer, 0, CS.dtq_rq1_stock, counter, apply_force, CC.latActive))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_force_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_force_last

    self.frame += 1
    return new_actuators, can_sends
