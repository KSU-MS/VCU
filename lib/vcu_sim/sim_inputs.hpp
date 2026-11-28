#pragma once
// What the Teensy reads that isn't CAN, for the SIL driven from outside
// (vcu-sil --driver IF): the ADS1018's channels (both APPS, the brake,
// steering) and the BSPD's sense lines. A simulated driver, a gamepad or a
// test sends them on their own interface (vcan_sim), so they can't be
// mistaken for anything on the car's buses. Everything else a VCU hears
// comes on its CAN buses as on the car.
//
// Two frames, standard IDs, little endian. Whichever came last is in force:
//
// SIM_DRIVER_INPUTS (0x700): the driver, through the firmware's own
// calibration, both APPS agreeing
//   0-1  throttle, 0..10000 = 0..1 of the pedal's travel
//   2-3  brake, the same
//   4-5  steering, raw ADS1018 counts (AIN3; not calibrated)
//   6    bit 0: the BSPD tripped: its fault line reads high (the VCU only
//        reports it, in vcu_status; the BSPD opens the shutdown circuit)
//   7    0
//
// SIM_RAW_INPUTS (0x701): the ADC counts as they are, for wiring faults
//   0-1  APPS1 (AIN0)   2-3  APPS2 (AIN1)   4-5  brake (AIN2)
//   6-7  steering (AIN3)
//
// Nothing for SIM_INPUTS_TIMEOUT_MS: the pedals read released, so a
// simulated driver that dies doesn't leave the throttle down.
#include <stdint.h>

#include "sim_car.hpp"

namespace sim {

constexpr uint32_t SIM_DRIVER_INPUTS = 0x700;
constexpr uint32_t SIM_RAW_INPUTS = 0x701;
constexpr uint32_t SIM_INPUTS_TIMEOUT_MS = 500;

struct DriverInputs {
  double throttle = 0, brake = 0; // 0..1 of their travel
  uint16_t steering_raw = 2048;
  bool bspd_tripped = false;
};

struct RawInputs {
  uint16_t apps1 = 0, apps2 = 0, brake = 0, steering = 0;
};

inline void encode(const DriverInputs &in, uint8_t out[8]) {
  auto travel = [](double t) {
    return uint16_t(t <= 0 ? 0 : t >= 1 ? 10000 : t * 10000 + 0.5);
  };
  const uint16_t words[3] = {travel(in.throttle), travel(in.brake),
                             in.steering_raw};
  for (int i = 0; i < 3; i++) {
    out[2 * i] = uint8_t(words[i]);
    out[2 * i + 1] = uint8_t(words[i] >> 8);
  }
  out[6] = in.bspd_tripped ? 1 : 0;
  out[7] = 0;
}

inline void encode(const RawInputs &in, uint8_t out[8]) {
  const uint16_t words[4] = {in.apps1, in.apps2, in.brake, in.steering};
  for (int i = 0; i < 4; i++) {
    out[2 * i] = uint8_t(words[i]);
    out[2 * i + 1] = uint8_t(words[i] >> 8);
  }
}

// Feeds a Car (the SIL's) from those frames
class SimInputs {
public:
  // A frame from the inputs' interface. False if it isn't one of ours
  bool on_frame(const can_message &m, uint32_t now_ms) {
    if (m.is_extended || m.length != 8 ||
        (m.id != SIM_DRIVER_INPUTS && m.id != SIM_RAW_INPUTS))
      return false;
    auto word = [&m](int i) {
      return uint16_t(m.buf.byte[2 * i] | m.buf.byte[2 * i + 1] << 8);
    };
    raw_mode = m.id == SIM_RAW_INPUTS;
    if (raw_mode) {
      raw = {word(0), word(1), word(2), word(3)};
    } else {
      driver.throttle = word(0) / 10000.0;
      driver.brake = word(1) / 10000.0;
      driver.steering_raw = word(2);
      driver.bspd_tripped = m.buf.byte[6] & 1;
    }
    heard = true;
    last_ms = now_ms;
    return true;
  }

  // Before each tick: the inputs in force onto the car's ADC readings
  void apply(Car &car, uint32_t now_ms) {
    if (!fresh(now_ms)) {
      car.set_throttle(0);
      car.set_brake(0);
      car.bspd_relay_raw = 0;
      return;
    }
    if (raw_mode) {
      car.apps1_raw = raw.apps1;
      car.apps2_raw = raw.apps2;
      car.brake_raw = raw.brake;
      car.steering_raw = raw.steering;
      car.bspd_relay_raw = 0;
    } else {
      car.set_throttle(driver.throttle);
      car.set_brake(driver.brake);
      car.steering_raw = driver.steering_raw;
      // update_bspd: over 800 counts is the relay's sense high
      car.bspd_relay_raw = driver.bspd_tripped ? 990 : 0;
    }
  }

  bool fresh(uint32_t now_ms) const {
    return heard && now_ms - last_ms <= SIM_INPUTS_TIMEOUT_MS;
  }

private:
  bool heard = false, raw_mode = false;
  uint32_t last_ms = 0;
  DriverInputs driver;
  RawInputs raw;
};

} // namespace sim
