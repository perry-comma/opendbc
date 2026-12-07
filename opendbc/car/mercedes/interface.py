from opendbc.car import get_safety_config, structs
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.mercedes.carcontroller import CarController
from opendbc.car.mercedes.carstate import CarState


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "mercedes"

    # Built from the Xentry K-matrix without a W166 route: message scaling, signal-group CRC coverage
    # and EPS acceptance of DTQ_Rq1 are unvalidated on a car
    ret.dashcamOnly = True

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.mercedes)]

    ret.steerControlType = structs.CarParams.SteerControlType.torque
    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 0.4
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    ret.radarUnavailable = True
    ret.alphaLongitudinalAvailable = False

    return ret
