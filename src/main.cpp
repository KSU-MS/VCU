#include "main.hpp"

void setup() {
  consol.logln("Booting...");

  // The ADS1018, with a value on every channel before the first tick: ~1 ms
  pinMode(ADC_CS, OUTPUT);
  digitalWrite(ADC_CS, HIGH);
  SPI.begin();
  ads.start(ARM_DWT_CYCCNT);
  while (!ads.ready()) {
    ads.poll(ARM_DWT_CYCCNT);
  }

  vcu.attach_updater(&updater);
  vcu.begin();

  consol.logln("Booted");
}

void loop() {
  //
  //// ADC Stage
  // This is the only part of the loop that touches real hardware, everything
  // after it lives in VCU::tick so it can be run in the simulator
  ads.poll(ARM_DWT_CYCCNT);
  bse.update();
  vcu.pedals->update_travel(ads.value(ADC_ACCEL_1_CHANNEL),
                            ads.value(ADC_ACCEL_2_CHANNEL), bse.value.in,
                            millis());
  vcu.pedals->update_steering(ads.value(ADC_STEERING_CHANNEL));

  vsense_bspd.update();
  vsense_bspd_bse.update();
  vsense_bspd_hall.update();
  vcu.update_bspd(vsense_bspd.value.in, vsense_bspd_bse.value.in,
                  vsense_bspd_hall.value.in);

  vcu.tick(millis());
}
