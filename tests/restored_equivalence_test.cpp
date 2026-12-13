#include "Experiment.hpp"
#include "reference/SmallYawSysId.hpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
static SmallYawSysId original;
static SysId::Experiment restored;
static void ConfiguredTorqueLimit() {
  static SysId::Experiment configured;
  configured.enable_ = true;
  configured.amplitude_ = .6f;
  configured.torque_limit_ = .6f;
  const SysId::Experiment::Input start{
      .002f, 0, 0, 0, 0, 0, 0, 30, true, true, true, true};
  configured.Step(start);
  assert(configured.status_ == SysId::Experiment::RUNNING);
  bool above_old_limit = false, clipped = false;
  for (int n = 0; n < 3000; ++n) {
    auto input = start;
    input.position = -.04f;
    const float output = configured.Step(input);
    assert(!configured.done_ && std::fabs(output) <= .6f);
    above_old_limit |= std::fabs(output) > .5f;
    clipped |= configured.capture_.header.saturation_intervals > 0;
  }
  assert(above_old_limit && clipped);
  configured.Cancel(SysId::Experiment::MANUAL_STOP);
  std::cout << "PASS: user torque limit above 0.5 accepted and output clipped "
               "to the configured value.\n";
}
static void RelativeTravelConfiguration() {
  static SysId::Experiment unlimited;
  unlimited.enable_ = true;
  unlimited.min_position_ = -1;
  unlimited.max_position_ = 1;
  SysId::Experiment::Input input{
      .002f, 0, 0, 0, 0, 0, 0, 30, true, true, true, true};
  unlimited.Step(input);
  input.position = .3f;
  unlimited.Step(input);
  assert(unlimited.Active() && !unlimited.done_);
  input.position = 1;
  unlimited.Step(input);
  assert(unlimited.status_ == SysId::Experiment::POSITION_LIMIT);

  static SysId::Experiment configured;
  configured.enable_ = true;
  configured.max_travel_ = 1.0f;
  input.position = 0;
  configured.Step(input);
  input.position = .3f;
  configured.Step(input);
  assert(configured.Active() && !configured.done_);
  input.position = 1.01f;
  configured.Step(input);
  assert(configured.status_ == SysId::Experiment::TRAVEL_LIMIT);
  std::cout << "PASS: disabled relative limit and configured travel above 0.2; "
               "absolute limits remain active.\n";
}
int main(int argc, char **argv) {
  restored.min_position_ = -2.18f;
  restored.max_position_ = -1.19f;
  restored.command_quantum_ = SmallYawSysId::COMMAND_QUANTUM;
  restored.torque_constant_ = SmallYawSysId::TORQUE_CONSTANT;
  original.enable_ = true;
  restored.enable_ = true;
  float t = 0, previous = 0;
  for (int i = 0; i < 9000 && !original.done_; ++i) {
    const float DT = .002f + static_cast<float>((i % 3) - 1) * .0001f;
    t += DT;
    const float Q = -2.08f + .01f * std::sin(5 * t) + .002f * std::sin(20 * t);
    const float W = .05f * std::cos(5 * t) + .04f * std::cos(20 * t);
    const SmallYawSysId::Input A{DT, Q,  W,    W,    previous,   0,
                                 0,  30, true, true, i % 7 != 0, i % 3 != 0};
    const SysId::Experiment::Input B{
        DT, Q, W, W, previous, 0, 0, 30, true, true, i % 7 != 0, i % 3 != 0};
    const float U = original.Step(A), V = restored.Step(B);
    assert(U == V && original.count_ == restored.count_ &&
           original.stage_ == restored.stage_);
    const int16_t RAW = static_cast<int16_t>(-U / .741f / 3.0f * 16384.0f);
    previous = static_cast<float>(RAW) * -1.0f * .741f * 3.0f / 16384.0f;
    original.CommandQueued(previous);
    restored.CommandQueued(previous);
  }
  assert(original.status_ == SmallYawSysId::DONE &&
         restored.status_ == SysId::Experiment::DONE);
  assert(restored.time_s_ >= 15 && restored.count_ > 1200);
  assert(std::memcmp(original.capture_.samples, restored.capture_.samples,
                     original.count_ * sizeof(SmallYawSysId::Sample)) == 0);
  if (argc > 1) {
    std::ofstream file(std::string(argv[1]) + "/restored.bin",
                       std::ios::binary);
    file.write(reinterpret_cast<const char *>(&restored.capture_),
               sizeof(restored.capture_));
    assert(file.good());
  }
  ConfiguredTorqueLimit();
  RelativeTravelConfiguration();
  std::cout << "PASS: all requests, stages and all 48-byte samples match "
               "yesterday's core exactly.\n";
}
