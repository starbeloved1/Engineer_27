#include "engineer_mtc/exchange/execution.hpp"
#include "engineer_mtc/node/mtc_runtime.hpp"

namespace engineer_mtc::exchange
{
namespace
{
class ExchangeExecution final : public ExecutionPolicy
{
public:
  explicit ExchangeExecution(MtcRuntime &runtime) : runtime_(runtime) {}

  bool stageConfirmed(size_t) override
  {
    const bool attached = runtime_.energy_->attached();
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    runtime_.status_.object_attached = attached;
    // 同 pick 保留夹爪反馈，但额外到位确认仍停用；不以矿附着表示抓住固定柱体。
    return !attached;
  }

  std::string finish(ExecutionOutcome outcome, size_t, bool contact, std::string detail) override
  {
    if (outcome == ExecutionOutcome::Succeeded)
    {
      runtime_.owned_ = false;
      return "兑矿前进夹紧动作完成";
    }
    if (contact)
      runtime_.contact_state_needs_review_ = true;
    const bool attached = runtime_.energy_->attached();
    runtime_.owned_ =
        attached || runtime_.contact_state_needs_review_ || runtime_.execution_unconfirmed_;
    std::lock_guard<std::mutex> lock(runtime_.state_mutex_);
    runtime_.status_.object_attached = attached;
    return detail;
  }

private:
  MtcRuntime &runtime_;
};
} // namespace

std::unique_ptr<ExecutionPolicy> makeExecution(MtcRuntime &runtime)
{
  return std::make_unique<ExchangeExecution>(runtime);
}
} // namespace engineer_mtc::exchange
