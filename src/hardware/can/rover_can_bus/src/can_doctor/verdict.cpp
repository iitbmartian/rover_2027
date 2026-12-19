// Verdict: the names of the three levels of a checklist line.
#include "rover_can_bus/can_doctor/verdict.hpp"

namespace rover_can_bus::doctor
{

const char * verdict_name(VerdictLevel level)
{
  switch (level) {
    case VerdictLevel::kPass:
      return "PASS";
    case VerdictLevel::kWarn:
      return "WARN";
    case VerdictLevel::kFail:
      return "FAIL";
  }
  return "FAIL";
}

}  // namespace rover_can_bus::doctor
