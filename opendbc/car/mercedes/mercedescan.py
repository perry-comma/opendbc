from opendbc.car.crc import CRC8J1850
from opendbc.car.mercedes.values import DtqStatRdu

# Frames whose CRC sits in byte 0 and covers a signal group: K-matrix "{Signal Group ID xxh}".
# The group ID is appended after the protected bytes 1-7.
SIGNAL_GROUP_IDS = {
  0x0E1: 0x27,  # DTQ_Rq1
  0x0E3: 0x28,  # DTQ_Rq2
  0x0E5: 0x26,  # DTQ_Rs
}


def crc8_j1850(data: bytes | bytearray) -> int:
  crc = 0xFF
  for byte in data:
    crc = CRC8J1850[crc ^ byte]
  return crc ^ 0xFF


def mercedes_checksum(address: int, sig, d: bytearray) -> int:
  # CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF)
  if address in SIGNAL_GROUP_IDS:
    # byte 0 = CRC over bytes 1-7 followed by the one-byte signal group ID
    return crc8_j1850(bytes(d[1:8]) + bytes([SIGNAL_GROUP_IDS[address]]))
  # legacy frames: byte 7 = CRC over bytes 0-6
  return crc8_j1850(d[:7])


def create_steering_control(packer, bus, stock_values, counter, apply_force, steer_active):
  # DTQ_Rq1 (gateway -> EPS): keep the stock angle-control tuning fields, and replace the requests.
  # Stock Steer Assist is suppressed while openpilot sends this message: DTQ_STEER is only requested by openpilot.
  stock_stat = int(stock_values.get("DTQ_Stat_RDU", DtqStatRdu.READY))
  values = {s: stock_values.get(s, 0) for s in (
    "DTQ_FtWhlAnglCtrl_Rf_GradMax",
    "DTQ_FtWhlAnglCtrl_Weight",
  )}
  values.update({
    "DTQ_AnglIfc_Rq": 0,  # never request the angle interface, safety blocks it
    "SQC_DTQ_Rq1": counter,
    "DTQ_Stat_RDU": DtqStatRdu.STEER if steer_active else (DtqStatRdu.READY if stock_stat == DtqStatRdu.STEER else stock_stat),
    "DTQ_AddRf_Rq": apply_force,
    "DTQ_RfIfc_Rq": 1 if steer_active else 0,
  })
  return packer.make_can_msg("DTQ_Rq1", bus, values)
