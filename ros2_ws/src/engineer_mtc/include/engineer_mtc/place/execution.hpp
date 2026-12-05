#pragma once
#include "engineer_mtc/shared/execution_policy.hpp"
#include <memory>
#include <string>

namespace engineer_mtc
{
struct MtcRuntime;
}
namespace engineer_mtc::place
{
std::unique_ptr<ExecutionPolicy> makeExecution(MtcRuntime &runtime, const std::string &object_id);
}
