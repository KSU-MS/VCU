// The ADS1018 driver (ads1018.hpp) against a fake chip that keeps the
// datasheet's rules (SBAS526D 8.4.2.1, 8.5.7.2): a frame clocks out the last
// finished conversion while clocking in the next config, a conversion takes
// up to 337 us (303 us, +10%), reading sooner gets the previous result, and
// starting one while another runs does nothing.
#include <sim_test_main.hpp>

#include <ads1018.hpp>

namespace {

struct FakeAds1018 {
  static constexpr uint32_t SLOWEST_US = 337;
  int16_t ain[4] = {}; // codes, as the 12 bit result
  uint32_t now_us = 0;

  uint16_t output = 0;
  bool converting = false;
  uint16_t pending = 0;
  uint32_t started_us = 0;

  int frames = 0;
  int early_reads = 0;
  int ignored_starts = 0;
  uint16_t last_config = 0;

  uint16_t frame(uint16_t config) {
    frames++;
    last_config = config;
    bool done = converting && now_us - started_us >= SLOWEST_US;
    if (done) {
      output = pending;
      converting = false;
    } else if (converting) {
      early_reads++;
    }
    uint16_t out = output;
    if (config & 0x8000) {
      if (converting) {
        ignored_starts++;
      } else {
        unsigned mux = (config >> 12) & 0x7;
        pending = static_cast<uint16_t>(ain[mux - 4] << 4);
        converting = true;
        started_us = now_us;
      }
    }
    return out;
  }
};

FakeAds1018 chip;
uint16_t fake_frame(uint16_t config) { return chip.frame(config); }

const uint8_t VCU_CHANNELS[] = {0, 1, 2, 3}; // both APPS, the BSE, steering

// The loop: poll every `step_us` for `for_us` (the driver in microseconds)
void run(Ads1018 &ads, uint32_t for_us, uint32_t step_us = 7) {
  for (uint32_t t = 0; t < for_us; t += step_us) {
    ads.poll(chip.now_us);
    chip.now_us += step_us;
  }
}

Ads1018 started() {
  chip = FakeAds1018{};
  chip.ain[0] = 670;
  chip.ain[1] = 450;
  chip.ain[2] = 999;
  chip.ain[3] = 1024;
  Ads1018 ads(fake_frame, VCU_CHANNELS, sizeof VCU_CHANNELS);
  ads.start(chip.now_us);
  return ads;
}

} // namespace

TEST_CASE("every channel reads its own input, in counts") {
  Ads1018 ads = started();
  CHECK_FALSE(ads.ready());
  run(ads, 4 * Ads1018::CONVERSION_US + 50);
  REQUIRE(ads.ready());
  CHECK(ads.value(0) == 670);
  CHECK(ads.value(1) == 450);
  CHECK(ads.value(3) == 1024);
  CHECK(ads.value(2) == 999);
}

TEST_CASE("it never reads a conversion before it's done, or restarts one") {
  Ads1018 ads = started();
  run(ads, 100000, 1);
  CHECK(chip.early_reads == 0);
  CHECK(chip.ignored_starts == 0);
}

TEST_CASE("the loop doesn't wait: poll returns at once until a result's due") {
  Ads1018 ads = started();
  int frames = chip.frames;
  CHECK_FALSE(ads.poll(chip.now_us + Ads1018::CONVERSION_US - 1));
  CHECK(chip.frames == frames);
  CHECK(ads.poll(chip.now_us + Ads1018::CONVERSION_US));
  CHECK(chip.frames == frames + 1);
}

// A change lands at most one conversion late: the one in flight has the
// old value
TEST_CASE("each channel follows its input within 5 conversions, 2 ms") {
  Ads1018 ads = started();
  run(ads, 4 * Ads1018::CONVERSION_US + 50);
  chip.ain[0] = 900;
  chip.ain[1] = 600;
  chip.ain[2] = 400;
  chip.ain[3] = 1500;
  run(ads, 5 * Ads1018::CONVERSION_US + 50);
  CHECK(ads.value(0) == 900);
  CHECK(ads.value(1) == 600);
  CHECK(ads.value(2) == 400);
  CHECK(ads.value(3) == 1500);
}

TEST_CASE("the config words, started, in the channels' order") {
  // Single-shot, 3300 SPS. The APPS at +-2.048 V and steering at +-6.144 V
  // as the old driver had them (adc_new.hpp's CONFIG_AIN0/1/3); the BSE at
  // +-4.096 V (PGA 001)
  const uint16_t want[] = {0xC5E2, 0xD5E2, 0xE3E2, 0xF1E2};
  for (int i = 0; i < 4; i++) {
    CHECK((Ads1018::START | Ads1018::CONFIG[i]) == want[i]);
  }
  Ads1018 ads = started();
  CHECK(chip.last_config == 0xC5E2); // AIN0 first
  for (uint32_t i = 1; i <= 4; i++) {
    ads.poll(i * Ads1018::CONVERSION_US);
    CHECK(chip.last_config == want[i % 4]);
  }
}

TEST_CASE("channels it isn't given are skipped") {
  chip = FakeAds1018{};
  const uint8_t apps_only[] = {0, 1};
  Ads1018 ads(fake_frame, apps_only, sizeof apps_only);
  ads.start(0);
  ads.poll(Ads1018::CONVERSION_US);
  CHECK(chip.last_config == 0xD5E2);
  ads.poll(2 * Ads1018::CONVERSION_US);
  CHECK(chip.last_config == 0xC5E2);
}

TEST_CASE("negative codes read 0, full scale 2047") {
  CHECK(Ads1018::decode(0x7FF0) == 2047);
  CHECK(Ads1018::decode(0x0010) == 1);
  CHECK(Ads1018::decode(0xFFF0) == 0);
  CHECK(Ads1018::decode(0x8000) == 0);
}

TEST_CASE("micros() wrapping round doesn't stall it") {
  chip = FakeAds1018{};
  chip.now_us = 0xFFFFFF00u;
  chip.ain[0] = 700;
  Ads1018 ads(fake_frame, VCU_CHANNELS, sizeof VCU_CHANNELS);
  ads.start(chip.now_us);
  run(ads, 4 * Ads1018::CONVERSION_US + 50);
  CHECK(ads.ready());
  CHECK(ads.value(0) == 700);
  CHECK(chip.early_reads == 0);
}

TEST_CASE("on the Teensy it counts CPU cycles: 600 a microsecond") {
  chip = FakeAds1018{};
  Ads1018 ads(fake_frame, VCU_CHANNELS, sizeof VCU_CHANNELS, 600);
  ads.start(0);
  CHECK_FALSE(ads.poll(Ads1018::CONVERSION_US * 600 - 1));
  CHECK(ads.poll(Ads1018::CONVERSION_US * 600));
}
