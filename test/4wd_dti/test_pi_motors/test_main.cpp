// The Pi in control of each hub motor (pi_motor_torque_command, 0x011;
// docs/pi-supervisor.md): its torques go out as they are, each held to its
// motor's limits and all of them together to the driver's request
// (EV.3.1.3), with the same checks, fallback and handover as its ceiling.
#include <sim_test_main.hpp>

#include <car.h>
#include <algorithm>
#include <cmath>
#include <random>
#include <pi_supervisor.hpp>
#include <sim_car.hpp>
#include <vehicle.hpp>

using sim::Car;

namespace {

const double HUB_PEAK = motors::DTI_FMOT.peak_torque_nm;
const double TO_WHEEL = vehicle::HUB_RATIO * vehicle::HUB_GEAR_EFF;

// The Pi, sending each motor's torque at 100 Hz while `talking`
struct FakePi {
  double nm[pi_frame::MOTORS] = {5, 15, 10, 20}; // FL, FR, RL, RR
  bool engage = true;
  bool talking = true;
  uint8_t counter = 0;

  void send(Car &car) {
    uint8_t d[8];
    pi_frame::encode_motors(d, nm, engage, counter++);
    car.pi_motor_frame(d);
  }

  void run(Car &car, uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
      if (talking && sim::now() % 10 == 0)
        send(car);
      car.run_for(1);
    }
  }
};

double total_wheel_nm(Car &car) {
  double t = 0;
  for (size_t i = 0; i < Car::HUBS; i++)
    t += car.last_hub_torque(i) * TO_WHEEL;
  return t;
}

// Ready to drive, the Pi healthy and in control (it takes the driver
// lifting), then the throttle at `throttle`
void pi_in_control(Car &car, FakePi &pi, double throttle = 1.0) {
  car.drive_to_rtd();
  REQUIRE(car.vcu.get_current_state() == READY_TO_DRIVE);
  pi.run(car, PI_HEALTHY_MS + 100);
  REQUIRE(car.vcu.pi.get_mode() == PiSupervisor::PI_CONTROL);
  REQUIRE(car.vcu.pi.per_motor());
  car.set_throttle(throttle);
  pi.run(car, 50);
}

} // namespace

TEST_CASE("encode_motors makes the frame the DBC describes") {
  const double nm[4] = {12.34, -5.5, 0, 40.94};
  uint8_t d[8];
  pi_frame::encode_motors(d, nm, true, 9);
  can_obj_car_h_t rx{};
  uint64_t raw = 0;
  for (int i = 0; i < 8; i++)
    raw |= uint64_t(d[i]) << (8 * i);
  REQUIRE(unpack_message(&rx, CAN_ID_PI_MOTOR_TORQUE_COMMAND, raw, 8, 0) >= 0);
  double fl, fr, rl, rr;
  uint8_t engage, counter, checksum;
  decode_can_0x011_pi_motor_torque_fl(&rx, &fl);
  decode_can_0x011_pi_motor_torque_fr(&rx, &fr);
  decode_can_0x011_pi_motor_torque_rl(&rx, &rl);
  decode_can_0x011_pi_motor_torque_rr(&rx, &rr);
  decode_can_0x011_pi_motor_engage(&rx, &engage);
  decode_can_0x011_pi_motor_counter(&rx, &counter);
  decode_can_0x011_pi_motor_checksum(&rx, &checksum);
  CHECK(fl == doctest::Approx(12.34).epsilon(0.002));
  CHECK(fr == doctest::Approx(-5.5));
  CHECK(std::fabs(rl) < 1e-9);
  CHECK(rr == doctest::Approx(40.94));
  CHECK(engage == 1);
  CHECK(counter == 9);
  CHECK(checksum == pi_frame::crc8(CAN_ID_PI_MOTOR_TORQUE_COMMAND, d, 7));
}

TEST_CASE("the Pi gets control with per-motor torques like with its ceiling: "
          "healthy for long enough, and the driver lifting") {
  Car car;
  FakePi pi;
  car.drive_to_rtd();
  car.set_throttle(0.5);
  pi.run(car, PI_HEALTHY_MS + 100);
  CHECK(car.vcu.pi.get_mode() == PiSupervisor::LOCAL_CONTROL);
  CHECK(car.vcu.pi.get_reason() == PiSupervisor::PI_WAITING_FOR_LIFT);
  car.set_throttle(0);
  pi.run(car, 20);
  CHECK(car.vcu.pi.get_mode() == PiSupervisor::PI_CONTROL);
  CHECK(car.vcu.pi.per_motor());
}

TEST_CASE("in control, each motor gets the Pi's torque") {
  Car car;
  FakePi pi;
  pi_in_control(car, pi);
  for (size_t i = 0; i < Car::HUBS; i++) {
    const auto p = size_t(vehicle::THIS.drives[i].position);
    CHECK(car.last_hub_torque(i) == doctest::Approx(pi.nm[p]).epsilon(0.01));
  }
}

TEST_CASE("the Pi can move torque between the wheels: more on the outside "
          "than the VCU's own split would give") {
  // The VCU's split puts the same on left and right; the Pi doesn't have to
  Car car;
  FakePi pi;
  pi.nm[0] = 2;  // FL
  pi.nm[1] = 25; // FR
  pi.nm[2] = 3;
  pi.nm[3] = 28;
  pi_in_control(car, pi);
  CHECK(car.last_hub_torque(1) - car.last_hub_torque(0) ==
        doctest::Approx(23).epsilon(0.01));
}

TEST_CASE("[EV.3.1.3] all of them together, never more than the driver asks "
          "for: scaled alike, so the Pi's split stands") {
  Car car;
  FakePi pi;
  for (double &m : pi.nm)
    m = HUB_PEAK;
  pi.nm[0] = HUB_PEAK / 2;
  pi_in_control(car, pi, 0.2);
  const double driver = 0.2 * car.vcu.drivetrain->max_request();
  CHECK(total_wheel_nm(car) == doctest::Approx(driver).epsilon(0.01));
  CHECK(car.last_hub_torque(0) / car.last_hub_torque(1) ==
        doctest::Approx(0.5).epsilon(0.01));

  car.set_throttle(0);
  pi.run(car, 50);
  CHECK(std::fabs(total_wheel_nm(car)) < 1e-6);
}

TEST_CASE("each motor held to what it can give: its peak, and its torque "
          "curve at speed") {
  Car car;
  FakePi pi;
  for (double &m : pi.nm)
    m = 40.9; // over the F-MOT's 31.6 N m
  pi_in_control(car, pi);
  for (size_t i = 0; i < Car::HUBS; i++)
    CHECK(car.last_hub_torque(i) <= HUB_PEAK + 0.01);

  // Fast enough to be on the constant-power part of the curve
  const double rpm = 15000;
  for (size_t i = 0; i < Car::HUBS; i++)
    car.hub_rpm(i, rpm);
  pi.run(car, 50);
  const double curve = motors::max_torque_nm(motors::DTI_FMOT, rpm);
  REQUIRE(curve < HUB_PEAK);
  for (size_t i = 0; i < Car::HUBS; i++)
    CHECK(car.last_hub_torque(i) <= curve + 0.01);
}

TEST_CASE("a negative torque is taken as none: the Pi doesn't regenerate "
          "(yet)") {
  Car car;
  FakePi pi;
  pi.nm[2] = -10;
  pi_in_control(car, pi);
  CHECK(car.last_hub_torque(2) == 0);
  CHECK(car.last_hub_torque(3) == doctest::Approx(pi.nm[3]).epsilon(0.01));
}

TEST_CASE("the brake overrides the Pi too: no drive torque") {
  Car car;
  FakePi pi;
  pi_in_control(car, pi);
  REQUIRE(total_wheel_nm(car) > 100);
  car.set_brake(0.5);
  pi.run(car, 50);
  for (size_t i = 0; i < Car::HUBS; i++)
    CHECK(car.last_hub_torque(i) <= 0);
}

TEST_CASE("a bad frame hands control back at once, the total ramping up "
          "from what the Pi had") {
  Car car;
  FakePi pi;
  pi_in_control(car, pi);
  const double before = total_wheel_nm(car);
  uint8_t d[8];
  pi_frame::encode_motors(d, pi.nm, true, pi.counter++);
  d[7] ^= 0xFF;
  car.pi_motor_frame(d);
  pi.run(car, 1);
  CHECK(car.vcu.pi.get_mode() == PiSupervisor::LOCAL_CONTROL);
  CHECK(car.vcu.pi.get_reason() == PiSupervisor::PI_BAD_CHECKSUM);
  CHECK_FALSE(car.vcu.pi.per_motor());
  double last = before, worst_step = 0;
  for (int ms = 0; ms < 300; ms++) {
    pi.run(car, 1);
    const double now = total_wheel_nm(car);
    worst_step = std::max(worst_step, now - last);
    last = now;
  }
  // Good frames again, but it's local until it's earned control back
  CHECK(car.vcu.pi.get_mode() == PiSupervisor::LOCAL_CONTROL);
  // The fallback ramp: full (wheel N m on these cars) in PI_FALLBACK_RAMP_MS,
  // one 200 Hz command at a time, not the driver's request all at once
  const double full = car.vcu.drivetrain->max_request();
  CHECK(worst_step <= full * 5.0 / PI_FALLBACK_RAMP_MS + 1);
  CHECK(last > before);
}

TEST_CASE("the per-motor command has its own counter, and changing from the "
          "ceiling to it is earned afresh") {
  Car car;
  FakePi pi;
  car.drive_to_rtd();
  // In control with the ceiling first
  uint8_t counter = 0;
  for (int t = 0; t < PI_HEALTHY_MS + 100; t += 10) {
    uint8_t d[8];
    pi_frame::encode(d, 200, true, counter++);
    car.pi_frame(d);
    car.run_for(10);
  }
  REQUIRE(car.vcu.pi.get_mode() == PiSupervisor::PI_CONTROL);
  REQUIRE_FALSE(car.vcu.pi.per_motor());

  // Then per-motor, its counter starting wherever: not a bad counter, but
  // settling again before it's in control
  pi.counter = 11;
  pi.run(car, 50);
  CHECK(car.vcu.pi.get_mode() == PiSupervisor::LOCAL_CONTROL);
  CHECK(car.vcu.pi.get_reason() == PiSupervisor::PI_SETTLING);
  CHECK(car.vcu.pi.rejected_frames() == 0);
  pi.run(car, PI_HEALTHY_MS);
  CHECK(car.vcu.pi.per_motor());
}

TEST_CASE("reserved bits set: a bad frame") {
  Car car;
  FakePi pi;
  pi_in_control(car, pi);
  uint8_t d[8];
  pi_frame::encode_motors(d, pi.nm, true, pi.counter++);
  d[6] |= 0x02; // bit 49
  d[7] = pi_frame::crc8(CAN_ID_PI_MOTOR_TORQUE_COMMAND, d, 7);
  car.pi_motor_frame(d);
  car.run_for(1);
  CHECK(car.vcu.pi.get_reason() == PiSupervisor::PI_BAD_VALUE);
  CHECK(car.vcu.pi.get_mode() == PiSupervisor::LOCAL_CONTROL);
}

TEST_CASE("each motor's commanded torque goes out on the DAQ bus at 100 Hz") {
  Car car;
  FakePi pi;
  pi_in_control(car, pi);
  const can_message *m =
      sim::bus(TEENSY_CAN3).last_sent(CAN_ID_VCU_MOTOR_TORQUE_COMMANDS);
  REQUIRE(m != nullptr);
  can_obj_car_h_t rx{};
  unpack_message(&rx, m->id, m->buf.val, m->length, 0);
  double fl, rr;
  decode_can_0x0ce_vcu_motor_torque_fl(&rx, &fl);
  decode_can_0x0ce_vcu_motor_torque_rr(&rx, &rr);
  CHECK(fl == doctest::Approx(pi.nm[0]).epsilon(0.01));
  CHECK(rr == doctest::Approx(pi.nm[3]).epsilon(0.01));
}

TEST_CASE("the ceiling on the hub cars is all the wheels' torque: anything "
          "up to full pedal, not the rear-drive car's 240 N m") {
  Car car;
  car.drive_to_rtd();
  car.set_throttle(1.0);
  uint8_t counter = 0;
  auto send = [&](double ceiling) {
    for (int t = 0; t < 50; t += 10) {
      uint8_t d[8];
      pi_frame::encode(d, ceiling, true, counter++);
      car.pi_frame(d);
      car.run_for(10);
    }
  };
  // In control (it takes a lift), then a ceiling well over 240
  car.set_throttle(0);
  for (int i = 0; i < 12; i++)
    send(1000);
  car.set_throttle(1.0);
  send(1000);
  REQUIRE(car.vcu.pi.get_mode() == PiSupervisor::PI_CONTROL);
  CHECK(car.vcu.pi.rejected_frames() == 0);
  CHECK(total_wheel_nm(car) == doctest::Approx(1000).epsilon(0.01));
}

TEST_CASE("[EV.3.1.3] nothing the Pi sends can raise the total above the "
          "driver's request (3000 ms of random frames)") {
  Car car;
  FakePi pi;
  pi_in_control(car, pi, 0);
  // Full pedal standing still, as the VCU's own request has it
  const double full = car.vcu.drivetrain->max_request();
  std::mt19937 rng(11);
  std::uniform_int_distribution<int> byte(0, 255);
  std::uniform_real_distribution<double> u(0, 1);
  double throttle = 0, before = 0;
  uint32_t changed_ms = 0;
  int checked = 0;
  int in_control = 0;
  for (uint32_t ms = 0; ms < 3000; ms++) {
    if (ms % 200 == 0) {
      before = throttle;
      throttle = u(rng) < 0.3 ? 0 : u(rng);
      changed_ms = ms;
      car.set_throttle(throttle);
    }
    // The Pi at 100 Hz with any torques at all (and more than the frame can
    // carry), now and then a frame of rubbish instead
    if (ms % 10 == 0) {
      for (double &m : pi.nm)
        m = u(rng) * 90 - 45;
      if (u(rng) < 0.03) {
        uint8_t d[8];
        for (auto &b : d)
          b = uint8_t(byte(rng));
        car.pi_motor_frame(d, uint8_t(byte(rng) % 9));
      } else {
        pi.send(car);
      }
    }
    car.run_for(1);
    // Either side of a throttle change the command can be one behind
    in_control += car.vcu.pi.per_motor();
    const double asked =
        (ms - changed_ms < 10 ? std::max(throttle, before) : throttle) * full;
    CHECK(total_wheel_nm(car) <= asked + 0.5);
    for (size_t i = 0; i < Car::HUBS; i++)
      CHECK(car.last_hub_torque(i) <= HUB_PEAK + 0.01);
    checked++;
  }
  CHECK(checked == 3000);
  // ...with the Pi in control for much of it, or it tests nothing
  MESSAGE("in per-motor control for " << in_control << " ms");
  CHECK(in_control > 500);
}
