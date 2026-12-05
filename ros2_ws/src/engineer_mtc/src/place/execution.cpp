#include "engineer_mtc/place/execution.hpp"
#include "engineer_mtc/node/mtc_runtime.hpp"
#include "engineer_mtc/shared/motion_stages.hpp"

namespace engineer_mtc::place
{
namespace
{
enum class Stage
{
  Transfer,
  Store,
  Home
};
class PlaceExecution final : public ExecutionPolicy
{
public:
  explicit PlaceExecution(MtcRuntime &runtime) : runtime_(runtime) {}

  bool stageConfirmed(size_t index) override
  {
    const auto stage = static_cast<Stage>(index);
    const bool expected = stage == Stage::Transfer;
    if (runtime_.energy_->attached() != expected ||
        (stage == Stage::Store &&
         !runtime_.energy_->stored(storedObjectId(runtime_.settings_.object_id))))
      return false;
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    runtime_.status_.object_attached = expected;
    return true;
  }
  std::string finish(ExecutionOutcome outcome, size_t index, bool contact,
                     std::string detail) override
  {
    if (outcome == ExecutionOutcome::Succeeded)
    {
      std::lock_guard<std::mutex> lock(runtime_.scene_mutex_);
      runtime_.preview_visible_ = false;
      runtime_.owned_ = false;
      return "矿已存放，机械臂已回位";
    }
    if (contact)
      runtime_.contact_state_needs_review_ = true;
    const bool attached = runtime_.energy_->attached();
    runtime_.owned_ =
        attached || runtime_.contact_state_needs_review_ || runtime_.execution_unconfirmed_;
    {
      std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
      runtime_.status_.object_attached = attached;
    }
    if (static_cast<Stage>(index) == Stage::Home)
      detail = "矿已释放并完成退爪，回位未完成：" + detail;
    return detail;
  }

private:
  MtcRuntime &runtime_;
};
} // namespace
std::unique_ptr<ExecutionPolicy> makeExecution(MtcRuntime &runtime)
{
  return std::make_unique<PlaceExecution>(runtime);
}
} // namespace engineer_mtc::place
