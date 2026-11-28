"""The VCU rev5 pedal inputs, from the schematic (docs/hardware.md), as the
ADCs see them: give a voltage at the J1 connector, or a fault, get counts.

  APPS1 (J1.11, net APPS_2*)  R50 100K to GND, R48 4K7, low-pass buffer ->
                              ADS1018 AIN0, +-2.048 V range: 1 mV/count
  APPS2 (J1.12, net APPS_1*)  R46 100K to GND, R43 4K7, ... -> AIN1
  brake (J1.21, net BSE)      R59 100K to GND, R56 4K7, ... -> AIN2,
                              +-4.096 V range: 2 mV/count

  * the schematic's APPS names are swapped relative to the firmware's; these
    are the firmware's names (ADS channel 0 is what it calls APPS1)

The 100K pull-downs are what make an unplugged APPS or BSE read 0 V
(T.4.2.3, T.4.3.4). Loading of the sensors by the pull-downs is ignored
(their outputs are low impedance).
"""
from __future__ import annotations

from dataclasses import dataclass

ADS_FULL_SCALE = 2047        # counts
APPS_MV_PER_COUNT = 1        # +-2.048 V range
BSE_MV_PER_COUNT = 2         # +-4.096 V range

# The firmware's calibration (include/parameters.hpp), as sensor volts
APPS1_V = (0.670, 1.100)     # 0% .. 100% travel
APPS2_V = (0.450, 0.710)
BRAKE_V = (0.670, 1.100)     # not calibrated: APPS1's, for now


@dataclass(frozen=True)
class Input:
    """What's at the connector pin: a sensor voltage, or a wiring fault"""
    volts: float | None  # None: nothing connected

    def __str__(self):
        return "open" if self.volts is None else f"{self.volts:.3f} V"


UNPLUGGED = Input(None)
SHORT_TO_GROUND = Input(0.0)
SHORT_TO_5V = Input(5.0)      # the sensor supply
SHORT_TO_GLV = Input(12.0)    # the low voltage battery


def ads1018_counts(pin: Input, mv_per_count: int = APPS_MV_PER_COUNT) -> int:
    # Open: the 100K pull-down takes the input to 0 V. Over the range (a
    # short to 5 V, or GLV through the clamp) reads full scale
    v = 0.0 if pin.volts is None else pin.volts
    return max(0, min(ADS_FULL_SCALE, round(v * 1000 / mv_per_count)))


def apps1(travel: float) -> Input:
    lo, hi = APPS1_V
    return Input(lo + travel * (hi - lo))


def apps2(travel: float) -> Input:
    lo, hi = APPS2_V
    return Input(lo + travel * (hi - lo))


def brake(travel: float) -> Input:
    lo, hi = BRAKE_V
    return Input(lo + travel * (hi - lo))
