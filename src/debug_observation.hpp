#pragma once

#include <chrono>
#include <optional>
#include <string_view>

namespace auto_aim
{
// 调试程序的观测时间随目标一起发布，独立于预测器推进的 Target::t_。
struct DebugObservation
{
  using Clock = std::chrono::steady_clock;
  // 暂沿用 Tracker 的 100 ms 间隔上限。这里检查的是观测年龄，包含处理耗时。
  static constexpr auto max_age = std::chrono::milliseconds(100);
  std::optional<Clock::time_point> last_seen;
  bool measured = false;

  void update(std::string_view state, Clock::time_point frame_time)
  {
    // 当前单相机 Tracker 仅在匹配成功时进入 detecting 或 tracking。
    measured = state == "detecting" || state == "tracking";
    if (measured)
      last_seen = frame_time;
    else if (state != "temp_lost")
      last_seen.reset();
  }

  bool fresh(Clock::time_point now) const
  {
    return last_seen && now >= *last_seen && now - *last_seen < max_age;
  }

  // 在发送前复核，不能用更新的帧给旧计划延长有效期。
  template <typename Plan>
  void restrict_plan(Plan & plan, const DebugObservation & latest, Clock::time_point now) const
  {
    if (!fresh(now) || !latest.fresh(now))
      plan = {};
    else if (!measured || !latest.measured)
      plan.fire = false;
  }
};
}  // namespace auto_aim
