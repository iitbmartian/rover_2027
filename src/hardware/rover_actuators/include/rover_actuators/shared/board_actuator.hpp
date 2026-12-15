// What BoardActuatorNode holds for its one board: the part that subscribes to the command topic and
// sends the board's frames. One kind for each board class; the node picks it by parameter class.
#pragma once

namespace rover_actuators
{

// Example: the node keeps one, made for its class, for as long as it lives:
//   std::unique_ptr<BoardActuator> actuator =
//     std::make_unique<ShapeActuator<MotorPairShape<WristMotors>>>(required);
class BoardActuator
{
public:
  BoardActuator() = default;
  BoardActuator(const BoardActuator &) = delete;
  BoardActuator & operator=(const BoardActuator &) = delete;
  virtual ~BoardActuator() = default;
};

}  // namespace rover_actuators
