#pragma once
#include <atomic>
#include <cstdint>
#include <mutex>

namespace moveit::task_constructor
{
class Task;
}

namespace engineer_mtc
{
/// 当前任务在采样、求解和执行之间共享的信号。互斥保证同一时间只运行一个任务。
/// 跨任务的持物状态和停止确认保留在 MtcRuntime，不能随新任务重置。
struct TaskSession
{
  std::atomic<uint64_t> required_epoch{0};
  std::atomic<uint64_t> token{0};
  std::atomic<uint64_t> capture_token{0};
  std::atomic<bool> busy{false};
  std::atomic<bool> cancel_requested{false};
  std::atomic<uint8_t> required_mode{2};
  std::mutex planning_mutex;
  moveit::task_constructor::Task *active_planning_task = nullptr;
};
} // namespace engineer_mtc
