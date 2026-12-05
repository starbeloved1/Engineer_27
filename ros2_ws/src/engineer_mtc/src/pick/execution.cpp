#include "engineer_mtc/pick/execution.hpp"
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc::pick
{
namespace
{
enum class Stage
{
  Pregrasp,
  Grasp,
  Extract
};
class PickExecution final : public ExecutionPolicy
{
public:
  explicit PickExecution(MtcRuntime &runtime) : runtime_(runtime) {}

  bool stageConfirmed(size_t index) override
  {
    const bool expected = static_cast<Stage>(index) != Stage::Pregrasp;
    if (runtime_.energy_->attached() != expected)
      return false;
    // 仅确认场景状态；夹爪到位检查仍按联调约定停用。
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    runtime_.status_.object_attached = expected;
    return true;
  }
  std::string finish(ExecutionOutcome outcome, size_t, bool contact, std::string detail) override
  {
    if (outcome == ExecutionOutcome::Succeeded)
      return "矿已拔离并保持附着";
    if (contact)
      runtime_.contact_state_needs_review_ = true;
    const bool attached = runtime_.energy_->attached();
    runtime_.owned_ =
        attached || runtime_.contact_state_needs_review_ || runtime_.execution_unconfirmed_;
    {
      std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
      runtime_.status_.object_attached = attached;
    }
    return detail;
  }

private:
  MtcRuntime &runtime_;
};
} // namespace
std::unique_ptr<ExecutionPolicy> makeExecution(MtcRuntime &runtime)
{
  return std::make_unique<PickExecution>(runtime);
}
} // namespace engineer_mtc::pick
