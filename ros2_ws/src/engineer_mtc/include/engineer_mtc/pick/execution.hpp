#pragma once
#include "engineer_mtc/shared/execution_policy.hpp"
#include <memory>

namespace engineer_mtc
{
struct MtcRuntime;
}
namespace engineer_mtc::pick
{
std::unique_ptr<ExecutionPolicy> makeExecution(MtcRuntime &runtime);
}
