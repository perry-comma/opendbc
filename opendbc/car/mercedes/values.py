from dataclasses import dataclass, field
from enum import IntEnum, StrEnum

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig
from opendbc.car.vin import Vin

# Bus layout with the comma harness at the N93/7 central gateway (see docs in the DBC):
#   bus 0: CAN E2 (chassis CAN 2) towards the vehicle: EPS N68, EIS N73 gateway copies of E1 frames, IC
#   bus 1: CAN H (vehicle dynamics CAN), tapped
#   bus 2: CAN E2 towards N93/7, which sends DTQ_Rq1/DTQ_Rq2 for DISTRONIC PLUS Steer Assist


# WHL_STAT2 reports wheel rpm. Rolling circumference of the stock GLE tires, e.g. 255/50 R19 (0.74 m diameter, 2.32 m
# circumference) less ~3% rolling radius loss. E-Class cars with ~2.0 m tires show the same raw scale per km/h, so the
# ESP may already convert with its own circumference: check vEgo against GPS on the first route
TIRE_CIRCUMFERENCE = 2.25  # m, assumed


class CarControllerParams:
  STEER_STEP = 2  # DTQ_Rq1 sent at 50 Hz (assumed; cycle time is not in the K-matrix)

  # DTQ_AddRf_Rq is an additional rack force request in N (scale assumed, see DBC)
  STEER_MAX = 1000
  STEER_DELTA_UP = 10
  STEER_DELTA_DOWN = 20
  STEER_DRIVER_ALLOWANCE = 100  # StW_Trq_EPS raw units (0.01 Nm, assumed)
  STEER_DRIVER_MULTIPLIER = 4
  STEER_DRIVER_FACTOR = 1

  def __init__(self, CP):
    pass


class DtqStatRdu(IntEnum):
  # DTQ_Rq1.DTQ_Stat_RDU
  OFF = 1
  READY = 2
  STEER = 3


class LdcDtrStat(IntEnum):
  # LDC_DISP_RQ.LDC_DTR_Stat
  DTR_CC_OFF = 0
  DTR_ON = 1
  DTR_DEF = 2
  DTR_OFF_GPS = 3
  DTR_OFF_RADAR = 4
  DTR_PSV = 5
  CC_ON = 6
  CC_DEF = 7
  CC_OVRRUN = 8
  SNA = 15


@dataclass
class MercedesCarDocs(CarDocs):
  package: str = "Driver Assistance Package"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


class WMI(StrEnum):
  MERCEDES_USA = "4JG"  # MBUSI Vance, Alabama


class ModelLine(StrEnum):
  # first two VDS characters of US VINs, decoded with NHTSA vPIC; W167/X167 (2020+) use FB/FF instead
  GLE = "DA"  # W166 GLE SUV (also 2012-15 ML-Class, excluded by year)
  GLE_COUPE = "ED"  # GLE: vPIC decodes AMG GLE43/GLE63 S, a code distinct from DA, so likely the C292 Coupe
  GLS = "DF"  # X166 GL/GLS


class ModelYear(StrEnum):
  G_2016 = "G"
  H_2017 = "H"
  J_2018 = "J"
  K_2019 = "K"


@dataclass
class MercedesPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'mercedes_w166'})
  wmis: set[WMI] = field(default_factory=lambda: {WMI.MERCEDES_USA})
  lines: set[ModelLine] = field(default_factory=set)
  years: set[ModelYear] = field(default_factory=lambda: set(ModelYear))


class CAR(Platforms):
  config: MercedesPlatformConfig

  MERCEDES_GLE_W166 = MercedesPlatformConfig(
    [
      MercedesCarDocs("Mercedes-Benz GLE 2016-19"),
      MercedesCarDocs("Mercedes-Benz GLE Coupe 2016-19"),
    ],
    # wheelbase 114.8 in (2017 GLE spec sheet); steerRatio is a placeholder until a route is available
    CarSpecs(wheelbase=2.915, steerRatio=15.5),
    lines={ModelLine.GLE, ModelLine.GLE_COUPE},
  )
  MERCEDES_GLS_X166 = MercedesPlatformConfig(
    [
      MercedesCarDocs("Mercedes-Benz GL 2016"),
      MercedesCarDocs("Mercedes-Benz GLS 2017-19"),
    ],
    # wheelbase 3075 mm (X166); steerRatio is a placeholder until a route is available
    CarSpecs(wheelbase=3.075, steerRatio=15.5),
    lines={ModelLine.GLS},
  )


def match_fw_to_car_fuzzy(live_fw_versions, vin, offline_fw_versions) -> set[str]:
  # No FW versions are known yet, so match on the VIN: manufacturer, model line and model year
  vin_obj = Vin(vin)
  line = vin_obj.vds[:2]
  year = vin_obj.vis[:1]

  candidates = set()
  for platform in CAR:
    if vin_obj.wmi in platform.config.wmis and line in platform.config.lines and year in platform.config.years:
      candidates.add(platform)

  return {str(c) for c in candidates}


FW_QUERY_CONFIG = FwQueryConfig(
  requests=[],
  fw_version_regex=b"",
  match_fw_to_car_fuzzy=match_fw_to_car_fuzzy,
)

DBC = CAR.create_dbc_map()
