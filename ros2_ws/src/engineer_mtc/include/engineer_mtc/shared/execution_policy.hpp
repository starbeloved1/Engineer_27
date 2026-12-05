#pragma once
#include <cstddef>
#include <string>

namespace engineer_mtc
{
enum class ExecutionOutcome
{
  Succeeded,
  Failed,
  Canceled
};

/// 每份计划拥有自己的业务策略；分步等待期间保留阶段清理状态。
class ExecutionPolicy
{
public:
  virtual ~ExecutionPolicy() = default;
  virtual bool stageConfirmed(size_t index) = 0;
  /// 仅终态调用；负责业务状态、异常恢复及结果说明，不启动其他任务。
  virtual std::string finish(ExecutionOutcome outcome, size_t index, bool contact_in_progress,
                             std::string detail) = 0;
};
} // namespace engineer_mtc
