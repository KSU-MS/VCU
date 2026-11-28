#pragma once
#include <stdint.h>

// TI ADS1018 (U12), the pedal and steering ADC, read without waiting on it.
//
// Each 16 bit SPI frame clocks a config word in and the last conversion out
// (datasheet SBAS526D 8.5.7.2), so one frame both collects a channel's
// result and starts the next channel's conversion. poll() does that frame
// only once the conversion has had time to finish and returns at once
// otherwise: the loop never waits on the ADC. The old driver waited 500 us
// for every channel, ~2 ms of every loop.
//
// Every channel gets a fresh value every count * CONVERSION_US, 1.6 ms for
// the VCU's four.
//
// Hardware-free: the SPI frame is a function given to it, and the time a
// count of ticks_per_us a microsecond, so the native tests drive it with a
// fake chip in microseconds and the Teensy with ads1018_frame (main.hpp)
// and the cycle counter. Not micros(): that's SysTick's milliseconds plus a
// cycle count capped at 1000 us, which in Renode can stall and then jump.
class Ads1018 {
public:
  // One 16 bit frame: clocks `config` in, returns what came out
  using Frame = uint16_t (*)(uint16_t config);

  // 3300 SPS is 303 us a conversion, and the data rate varies up to 10% (the
  // datasheet's electrical characteristics), so up to 337 us. The rest is
  // margin for the wake from power-down that single-shot mode does
  static constexpr uint32_t CONVERSION_US = 400;
  static constexpr uint8_t CHANNELS = 4;

  // Config words, single-ended AINn, single-shot, 3300 SPS, pull-up off.
  // The full-scale range (PGA) per channel, as parameters.hpp's calibration
  // expects:
  // - AIN0/1, the APPS: +-2.048 V, 1 mV a count (the old driver's);
  // - AIN2, the BSE: +-4.096 V, 2 mV a count, so a pot swinging up to 4 V
  //   fits and a short to 5 V still reads full scale;
  // - AIN3, steering: +-6.144 V, 3 mV a count (the old driver's).
  // Bit 15 (SS) starts the conversion
  static constexpr uint16_t START = 0x8000;
  static constexpr uint16_t CONFIG[CHANNELS] = {0x45E2, 0x55E2, 0x63E2,
                                                0x71E2};

  // `channels`: the AINn to read, in order. At most CHANNELS of them
  Ads1018(Frame frame, const uint8_t *channels, uint8_t count,
          uint32_t ticks_per_us = 1)
      : frame(frame), channels(channels),
        count(count > CHANNELS ? CHANNELS : count),
        conversion(CONVERSION_US * ticks_per_us) {}

  // Starts the first conversion. `now`: the time in ticks, wrapping round
  // at 2^32
  void start(uint32_t now) {
    frame(START | CONFIG[channels[0]]);
    current = 0;
    started = now;
  }

  // Collects the conversion if it's done and starts the next channel's.
  // Returns whether it did
  bool poll(uint32_t now) {
    if (now - started < conversion) {
      return false;
    }
    uint8_t next = (current + 1) % count;
    uint16_t raw = frame(START | CONFIG[channels[next]]);
    uint8_t ain = channels[current];
    values[ain] = decode(raw);
    heard |= 1u << ain;
    current = next;
    started = now;
    return true;
  }

  // Every channel has been read at least once
  bool ready() const {
    for (uint8_t i = 0; i < count; i++) {
      if (!(heard & (1u << channels[i]))) {
        return false;
      }
    }
    return true;
  }

  // AINn's last value, in counts (0 until it's been read)
  uint16_t value(uint8_t ain) const { return ain < CHANNELS ? values[ain] : 0; }

  // 12 bit two's complement, left justified. Negative (noise around 0 V)
  // reads 0
  static uint16_t decode(uint16_t raw) {
    int16_t code = static_cast<int16_t>(raw) >> 4;
    return code < 0 ? 0 : static_cast<uint16_t>(code);
  }

private:
  Frame frame;
  const uint8_t *channels;
  uint8_t count;
  uint8_t current = 0;
  uint32_t conversion;
  uint32_t started = 0;
  uint16_t values[CHANNELS] = {};
  uint8_t heard = 0;
};
