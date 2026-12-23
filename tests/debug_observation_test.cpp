#include "src/debug_observation.hpp"

#include <cassert>
#include <chrono>

using namespace std::chrono_literals;
using Observation = auto_aim::DebugObservation;

struct TestPlan
{
  bool control;
  bool fire;
  float value;
};

int main()
{
  const auto t = Observation::Clock::time_point{} + 1s;
  Observation current;
  assert(!current.fresh(t));
  current.update("detecting", t);
  assert(current.fresh(t) && !current.fresh(t - 1ms));
  current.update("tracking", t + 10ms);
  const auto measured = current;
  assert(measured.measured && measured.fresh(t + 109ms));
  TestPlan plan{true, false, 1.f};
  measured.restrict_plan(plan, measured, t + 20ms);
  assert(plan.control && !plan.fire && plan.value == 1.f);

  // 视觉持续处理新图像，但目标短暂不可见。预测不能刷新观测时间。
  current.update("temp_lost", t + 30ms);
  current.update("temp_lost", t + 90ms);
  assert(!current.measured && current.last_seen == t + 10ms);
  plan = {true, true, 1.f};
  measured.restrict_plan(plan, current, t + 90ms);
  assert(plan.control && !plan.fire);
  plan = {true, true, 1.f};
  current.restrict_plan(plan, current, t + 109ms);
  assert(!plan.fire);
  current.restrict_plan(plan, current, t + 110ms);
  assert(!plan.control && !plan.fire && plan.value == 0.f);

  // 计算期间老观测超时，新帧不能替旧计划续期。
  current.update("tracking", t + 120ms);
  assert(current.measured && current.fresh(t + 120ms));
  plan = {true, true, 1.f};
  measured.restrict_plan(plan, current, t + 120ms);
  assert(!plan.control && !plan.fire);

  const auto before_loss = current;
  current.update("lost", t + 125ms);
  plan = {true, true, 1.f};
  before_loss.restrict_plan(plan, current, t + 125ms);
  assert(!plan.control && !plan.fire && !current.last_seen);
  current.update("temp_lost", t + 130ms);
  assert(!current.fresh(t + 130ms));
}
