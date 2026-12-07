import copy

from opendbc.can.parser import CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.mercedes.values import DBC, LdcDtrStat, TIRE_CIRCUMFERENCE

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

# SBW_RS_ISM.TSL_Posn_ISM, intermediate positions (N_ZW_D etc.) map to unknown
GEAR_MAP = {
  5: GearShifter.drive,
  6: GearShifter.neutral,
  7: GearShifter.reverse,
  8: GearShifter.park,
}

# STW_ACTN_RQ.SpdCtrlLvr_Stat
BUTTONS = {
  1: ButtonType.cancel,      # FWD: lever pushed away
  2: ButtonType.resumeCruise,  # RWD: lever pulled towards driver
  4: ButtonType.accelCruise,  # UP_2ND
  8: ButtonType.decelCruise,  # DN_2ND
  16: ButtonType.accelCruise,  # UP_1ST
  32: ButtonType.decelCruise,  # DN_1ST
}

STEER_THRESHOLD = 1.0  # Nm, assumed


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.dtq_rq1_stock = {}
    self.cruise_lever = 0

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    # WHL_STAT2 wheel rpm; positive regardless of direction
    whl = cp.vl["WHL_STAT2"]
    self.parse_wheel_speeds(ret, whl["WhlRPM_FL"], whl["WhlRPM_FR"], whl["WhlRPM_RL"], whl["WhlRPM_RR"],
                            unit=TIRE_CIRCUMFERENCE / 60.)
    ret.standstill = ret.vEgoRaw < 0.01

    # ENG_RS3 accelerator pedal, SNA (0xFF) also counts as pressed to match safety
    ret.gasPressed = cp.vl["ENG_RS3"]["AccelPdlPosn"] > 0
    # BRK_STAT.BrkPdl_Stat: 1 = PSD (pressed)
    ret.brakePressed = cp.vl["BRK_STAT"]["BrkPdl_Stat"] == 1
    # EPKB_STAT.PkBrk_Stat: 3 = ENGG (engaged)
    ret.parkingBrake = cp.vl["EPKB_STAT"]["PkBrk_Stat"] == 3

    # STW_ANGL_STAT is positive to the right, see opendbc/dbc/mercedes_benz_e350_2010.dbc STEER_ANGLE
    ret.steeringAngleDeg = -cp.vl["STW_ANGL_STAT"]["StW_Angl"]
    ret.steeringRateDeg = -cp.vl["STW_ANGL_STAT"]["StW_AnglSpd"]
    ret.steeringTorque = cp.vl["STA_RS"]["StW_Trq_EPS"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    # DTQ_Rs.DTQ_Can_Stat: 2-9 and 14 are TMP_OFF_* (temporary cancel) reasons
    ret.steerFaultTemporary = cp.vl["DTQ_Rs"]["DTQ_Can_Stat"] in (*range(2, 10), 14)
    # EPS_STAT.DTQ_Flt_Stat_EPS: 0 = NOT_LK (no lockout)
    ret.steerFaultPermanent = cp.vl["EPS_STAT"]["DTQ_Flt_Stat_EPS"] not in (0, 15)

    # LDC_DISP_RQ: longitudinal controller (DISTRONIC) status, sent by ESP
    ldc = cp.vl["LDC_DISP_RQ"]
    ret.cruiseState.enabled = ldc["LDC_DTR_Stat"] == LdcDtrStat.DTR_ON
    ret.cruiseState.available = ldc["LDC_DTR_Stat"] in (LdcDtrStat.DTR_ON, LdcDtrStat.DTR_PSV)
    ret.accFaulted = ldc["LDC_DTR_Stat"] in (LdcDtrStat.DTR_DEF, LdcDtrStat.CC_DEF)
    speed_unit = CV.MPH_TO_MS if ldc["LDC_SpdUnit_Rs"] else CV.KPH_TO_MS
    ret.cruiseState.speed = ldc["LDC_Spd_Dsr"] * speed_unit if ldc["LDC_Spd_Dsr"] < 255 else 0
    ret.cruiseState.standstill = False

    # BRK_STAT.ESP_Md: 0 = ON
    ret.espDisabled = cp.vl["BRK_STAT"]["ESP_Md"] != 0
    ret.espActive = bool(cp.vl["BRK_STAT"]["BrkIntrvntn_Actv_ESP"])

    ret.gearShifter = GEAR_MAP.get(int(cp.vl["SBW_RS_ISM"]["TSL_Posn_ISM"]), GearShifter.unknown)

    # BODY_R1 rotary latch states: 2 = OPN
    body = cp.vl["BODY_R1"]
    ret.doorOpen = any(body[f"DrRLtch_{d}_Stat"] == 2 for d in ("FL", "FR", "RL", "RR"))
    # ORC_A1.Bckl_Sw_D_Stat: 0 = OK (buckled)
    ret.seatbeltUnlatched = cp.vl["ORC_A1"]["Bckl_Sw_D_Stat"] != 0

    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["TURN_IND"]["TurnInd_Lt_On"] == 1,
                                                                      cp.vl["TURN_IND"]["TurnInd_Rt_On"] == 1)

    prev_cruise_lever = self.cruise_lever
    self.cruise_lever = int(cp.vl["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"])
    ret.buttonEvents = create_button_events(self.cruise_lever, prev_cruise_lever, BUTTONS)

    # stock DTQ_Rq1 from the gateway, copied while openpilot is not steering
    self.dtq_rq1_stock = copy.copy(cp_cam.vl["DTQ_Rq1"])
    ret.stockLkas = cp_cam.vl["DTQ_Rq1"]["DTQ_RfIfc_Rq"] == 1

    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
