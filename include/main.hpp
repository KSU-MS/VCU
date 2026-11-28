#pragma once

// ksu-fw-common
#include <adc_new.hpp>
#include <can_tools.hpp>
#include <logger.hpp>

// CAN lib stuff
#include <car.h>
can_obj_car_h_t kms_can;

// Local
#include "accumulator.hpp"
#include "ads1018.hpp"
#include "cascadia_pm100.hpp"
#include "dti_hv500.hpp"
#include "parameters.hpp"
#include "pedal_handeler.hpp"
#include "vcu.hpp"
#include "vehicle.hpp"

#include <Arduino.h>
#include <SPI.h>

// The loop timers now live in VCU (see Periodic in periodic.hpp)

//
//// Comms
// loggers
Logger consol(serial);
// FILE std_out_wrap;

// CAN controllers
canMan acc_can(TEENSY_CAN1, ACCUMULATOR_CAN_BAUD_RATE);
canMan inv_can(TEENSY_CAN2, INVERTER_CAN_BAUD_RATE);
canMan daq_can(TEENSY_CAN3, DAQ_CAN_BAUD_RATE);

// The ADS1018: both APPS and the steering angle (ads1018.hpp)
uint16_t ads1018_frame(uint16_t config) {
  // Mode 1, and at most 4 MHz (datasheet). 1 MHz: a frame is ~16 us
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(ADC_CS, LOW);
  uint16_t data = SPI.transfer16(config);
  digitalWrite(ADC_CS, HIGH);
  SPI.endTransaction();
  return data;
}
const uint8_t ADS_CHANNELS[] = {ADC_ACCEL_1_CHANNEL, ADC_ACCEL_2_CHANNEL,
                                ADC_STEERING_CHANNEL};
// Timed on the cycle counter, 600 a microsecond (ads1018.hpp)
Ads1018 ads(ads1018_frame, ADS_CHANNELS, sizeof ADS_CHANNELS,
            F_CPU / 1000000);

// Front brake pressure
adc bse(avr, A10);

//
//// Critical components
Pedals pedals(MIN_BRAKE_PEDAL, START_BRAKE_PEDAL, END_BRAKE_PEDAL,
              MAX_BRAKE_PEDAL, MIN_APPS_PEDAL, START_ACCELERATOR_PEDAL_1,
              END_ACCELERATOR_PEDAL_1, MAX_ACCELERATOR_PEDAL_1,
              START_ACCELERATOR_PEDAL_2, END_ACCELERATOR_PEDAL_2,
              MAX_ACCELERATOR_PEDAL_2);

// The car's inverters (vehicle.hpp)
#if VEHICLE_HAS_CASCADIA
CascadiaPM100 inverter(SPIN_DIR, &inv_can, &daq_can, &kms_can, -0.69314718056);
Inverter *const inverters[] = {&inverter};
#elif VEHICLE_HAS_DTI
#define HUB(i)                                                                 \
  DtiHv500(vehicle::THIS.drives[i].node, *vehicle::THIS.drives[i].motor,       \
           vehicle::THIS.drives[i].gear_ratio, &inv_can, &daq_can)
DtiHv500 hubs[] = {HUB(0), HUB(1), HUB(2), HUB(3)};
#undef HUB
Inverter *const inverters[] = {&hubs[0], &hubs[1], &hubs[2], &hubs[3]};
#endif
static_assert(sizeof inverters / sizeof inverters[0] ==
                  vehicle::THIS.drive_count,
              "an inverter for each of the vehicle's drives");
Drivetrain drivetrain(inverters, vehicle::THIS.drives,
                      vehicle::THIS.drive_count);

Accumulator accumulator(&kms_can, &acc_can);

VCU vcu(&pedals, &drivetrain, &accumulator, &kms_can, &acc_can, &inv_can,
        &daq_can);

// Firmware update over the DAQ bus, see docs/ota.md
#include "ota_teensy.hpp"
#include <ota.hpp>
TeensyFlash ota_flash;
TeensyBoard ota_board(ota_flash, vcu);
ota::Service updater(ota_board, ota_board.staging(), &daq_can);

//
//// Gizmos
// Voltage / Current sense lines
adc vsense_bspd(avr, BSPD_SENSE);
adc vsense_bspd_bse(avr, BSPD_BSE_SENSE);
adc vsense_bspd_hall(avr, BSPD_HALL_SENSE);

#ifdef VCU_REV4
adc vsense_sdc(avr, VSENSE_SDC);
adc isense_sdc(avr, ISENSE_SDC);
adc vsense_12v(avr, VSENSE_GLV);
adc isense_12v(avr, ISENSE_GLV);
adc vsense_5v(avr, VSENSE_5V);
#endif
