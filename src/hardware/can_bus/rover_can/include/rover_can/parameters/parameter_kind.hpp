// How a node takes a changed parameter.
#pragma once

namespace rover_can
{

enum class ParameterKind
{
  kLive,     // applied at once, the node keeps running
  kRestart   // applied by a restart of the node's own parts
};

}  // namespace rover_can
