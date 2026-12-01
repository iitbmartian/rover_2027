# Wheel feedback from the adapter of a target (mock, simulator, real rover) to the controller.
# mobility/joint_states carries the same positions and velocities as a plain JointState.

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_MOCK=1
uint8 SOURCE_GAZEBO=2
uint8 SOURCE_UNITY=3
uint8 SOURCE_REAL=4

std_msgs/Header header        # the time this feedback stands for, frame base_link
uint8 source
uint32 seq                    # +1 per published message
WheelModuleState[] modules    # one per wheel that has data, look up by `wheel`
