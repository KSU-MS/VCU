"""The SIL driven from outside (vcu-sil --driver vcan_sim), as a closed-loop
virtual car drives it: no --healthy-ts, so the SIL fakes nothing on CAN and
the rest of the car is renode/fakecar.py's ACU, inverter and dash on vcan;
the pedals come from lib/vcu_sim/sim_inputs.hpp's frames on vcan_sim.
"""
import struct
import sys
import threading
import time

import can
import pytest

from conftest import ROOT, needs_vcan
from test_e2e import SIL, Sil

sys.path.insert(0, str(ROOT / "renode"))
from fakecar import READY_TO_DRIVE, FakeCar  # noqa: E402

pytestmark = [
    needs_vcan,
    pytest.mark.skipif(not SIL.exists(), reason="build it with: pio run -e sil"),
]

SIM_DRIVER_INPUTS, SIM_RAW_INPUTS = 0x700, 0x701
MAX_TORQUE_NM = 240  # rwd_emrax, the SIL's car
START_APPS1, START_APPS2 = 670, 450  # parameters.hpp


class Driver:
    """The simulated driver on vcan_sim, 100 Hz while `talking`"""

    def __init__(self):
        self.bus = can.Bus(interface="socketcan", channel="vcan_sim")
        self.throttle = self.brake = 0.0
        self.raw = None  # (apps1, apps2, brake, steering) counts instead
        self.talking = True
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.wait(0.01):
            if not self.talking:
                continue
            if self.raw is None:
                data = struct.pack("<HHHBB", round(self.throttle * 10000),
                                   round(self.brake * 10000), 2048, 0, 0)
                self.bus.send(can.Message(arbitration_id=SIM_DRIVER_INPUTS, data=data,
                                          is_extended_id=False))
            else:
                self.bus.send(can.Message(arbitration_id=SIM_RAW_INPUTS,
                                          data=struct.pack("<4H", *self.raw),
                                          is_extended_id=False))

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2)
        self.bus.shutdown()


@pytest.fixture
def driving():
    """Ready to drive, from the outside only: the fake ACU, inverter and
    dash, and the brake held through vcan_sim"""
    sil = Sil("--driver", "vcan_sim")
    car, driver = FakeCar(), Driver()
    try:
        car.ts_healthy = True
        driver.brake = 0.6
        car.rtd_button = True
        assert car.wait_state(READY_TO_DRIVE, 10), f"no ready to drive: {car.status}"
        car.rtd_button = False
        driver.brake = 0
        yield sil, car, driver
    finally:
        driver.close()
        car.close()
        sil.stop()


def torque_after(car: FakeCar, seconds: float) -> float:
    time.sleep(seconds)
    return car.commands[-1].torque_nm


def test_the_driver_drives_it(driving):
    sil, car, driver = driving
    sil.wait_for("driver inputs heard")
    driver.throttle = 0.5
    assert torque_after(car, 0.3) == pytest.approx(0.5 * MAX_TORQUE_NM, rel=0.03)
    driver.throttle = 0
    assert torque_after(car, 0.3) == 0


def test_a_driver_gone_quiet_releases_the_pedals(driving):
    sil, car, driver = driving
    driver.throttle = 0.5
    assert torque_after(car, 0.3) > 100
    driver.talking = False
    sil.wait_for("driver inputs lost, pedals released", timeout=2)
    assert torque_after(car, 0.1) == 0


def test_raw_counts_for_a_wiring_fault(driving):
    """APPS1 unplugged (0 counts) mid-throttle: the VCU's T.4.2.10 fault"""
    sil, car, driver = driving
    driver.throttle = 0.5
    assert torque_after(car, 0.3) > 100
    driver.raw = (0, START_APPS2 + 130, 335, 2048)
    assert torque_after(car, 0.3) == 0
