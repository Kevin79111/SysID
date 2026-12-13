#include "SysID.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

struct Owner {
  bool identifying = false;
  unsigned claims = 0, releases = 0;
};

struct FakeMotor : Motor {
  Owner &owner;
  LibXR::CAN &bus;
  Feedback feedback{};
  unsigned updates = 0, controls = 0, relaxes = 0;
  FakeMotor(Owner &o, LibXR::CAN &b) : owner(o), bus(b) {
    feedback.state = 1;
    feedback.position = -1.5f;
  }
  LibXR::ErrorCode Update() override {
    assert(owner.identifying);
    ++updates;
    return LibXR::ErrorCode::OK;
  }
  const Feedback &GetFeedback() override {
    assert(owner.identifying);
    return feedback;
  }
  void Control(const MotorCmd &cmd) override {
    assert(owner.identifying);
    ++controls;
    const auto raw = static_cast<uint16_t>((cmd.torque + 10) * 4095 / 20);
    LibXR::CAN::ClassicPack pack;
    pack.id = 6;
    pack.data[6] = (raw >> 8) & 0xf;
    pack.data[7] = raw & 0xff;
    bus.AddMessage(pack);
  }
  void Relax() override {
    assert(owner.identifying);
    ++relaxes;
    Control({MODE_TORQUE, 0});
  }
  void Enable() override {
    assert(owner.identifying);
    feedback.state = 1;
  }
};

using Gyro = LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>;
using Euler = LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>;
using Status = SysId::Experiment::Status;

int main() {
  Owner owner;
  LibXR::CAN physical;
  auto &observed = SysID::Observe(physical);
  FakeMotor motor(owner, observed);
  SysID::Param param;
  param.feedback_id = 0x205;
  param.tx_id = 6;
  param.tx_byte_offset = 6;
  param.tx_encoding = SysId::CanCommandObserver::Encoding::UNSIGNED12;
  param.tx_torque_scale = 20.0f / 4095;
  param.tx_torque_bias = -10;
  auto control = LibXR::Callback<bool>::Create(
      [](bool, Owner *o, bool identifying) {
        assert(o->identifying != identifying);
        o->identifying = identifying;
        if (identifying) ++o->claims;
        else ++o->releases;
      }, &owner);
  SysID entry(motor, physical, param, control);
  assert(entry.ready_ && motor.relaxes == 0 && owner.claims == 0);
  auto tick = [&](bool publish = true, float omega = 0) {
    LibXR::Timebase::now += 2000;
    if (publish) {
      Eigen::Matrix<float, 3, 1> g{};
      g(2) = omega;
      Gyro::Publish(g);
      Euler::Publish({});
    }
    physical.Receive();
    entry.Update();
  };
  for (int n = 0; n < 20; ++n) tick(true, .4f);
  assert(std::fabs(entry.omega_imu_ - .4f) < .0001f);
  assert(motor.updates == 0 && motor.controls == 0 && motor.relaxes == 0);

  // A full successful run must release the motor after its last Relax.
  entry.command_ = 1;
  for (int n = 0; n < 7600 && entry.command_ != 0; ++n) tick();
  assert(entry.done_ && entry.status_ == Status::DONE);
  assert(owner.claims == 1 && owner.releases == 1 && !owner.identifying);
  assert(motor.controls > 0 && motor.relaxes == 1);
  const auto idle_controls = motor.controls;
  const auto idle_updates = motor.updates;
  for (int n = 0; n < 20; ++n) tick();
  assert(motor.controls == idle_controls && motor.updates == idle_updates);

  entry.command_ = 1;
  tick();
  assert(owner.identifying);
  entry.command_ = 0;
  tick();
  assert(entry.status_ == Status::MANUAL_STOP && !owner.identifying);
  assert(owner.claims == 2 && owner.releases == 2);

  entry.command_ = 3;
  tick();
  assert(entry.status_ == Status::INVALID_COMMAND && !owner.identifying);
  assert(owner.claims == 3 && owner.releases == 3);

  entry.command_ = 1;
  tick();
  for (int n = 0; n < 12; ++n) tick(false);
  assert(entry.status_ == Status::IMU_OFFLINE && !owner.identifying);
  assert(owner.claims == 4 && owner.releases == 4);

  physical.queue_result = LibXR::ErrorCode::FAILED;
  entry.command_ = 1;
  tick();
  assert(entry.status_ == Status::TX_QUEUE_FAILED && !owner.identifying);
  assert(owner.claims == 5 && owner.releases == 5);
  std::cout << "PASS: shared controller ownership, idle IMU observation, normal "
               "completion, manual stop, invalid command and fault release.\n";
}
