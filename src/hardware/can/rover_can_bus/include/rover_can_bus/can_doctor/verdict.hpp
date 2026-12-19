// Verdict: one line of the checklist of `rover can doctor`.
#pragma once

#include <string>

namespace rover_can_bus::doctor
{

/// How a check came out.
enum class VerdictLevel {kPass, kWarn, kFail};

/// PASS, WARN or FAIL.
const char * verdict_name(VerdictLevel level);

/// One line of the checklist: what was checked, and what to do about it. Made by CanDoctor.
struct Verdict
{
  VerdictLevel level = VerdictLevel::kPass;
  std::string text;
  std::string fix;  ///< empty: nothing to do
};

}  // namespace rover_can_bus::doctor
