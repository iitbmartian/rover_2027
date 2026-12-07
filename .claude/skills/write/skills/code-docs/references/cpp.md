# C++

Doxygen comments, as ROS 2 writes them. `///` and `/** */` document, `//` is a note inside a body or beside code.

## Format

| Part | Form |
|---|---|
| Summary | `/// One sentence.` above the declaration |
| Detail | `/** ... */` between the summary and the declaration |
| Parameters, result | `\param[in]`, `\param[out]`, `\return` |
| Errors | `\throws` |
| Example | `\code{.cpp}` to `\endcode` |
| Field, enum value | `///<` after it |

The header holds the contract. A class private to a `.cpp` is documented there. A main file opens with
`/// \file` and its header text below it.

## Class and example

For a header `include/<package>/battery/voltage_window.hpp`:

```cpp
/// Lowest voltage among the last samples, for a low battery warning.
/**
 * Holds up to `size` samples. One thread uses it.
 *
 * \code{.cpp}
 * rover_power::VoltageWindow window(2);
 * window.add(24.0);
 * window.add(23.5);
 * window.add(23.8);
 * EXPECT_EQ(window.lowest(), 23.5);  // 24.0 has left the window
 * \endcode
 */
class VoltageWindow
{
public:
  /// Keeps the last `size` samples, at least 1.
  explicit VoltageWindow(std::size_t size);
  /// Adds one sample in V.
  void add(double volts);
  /// Lowest sample held in V, NaN when empty.
  double lowest() const;
```

A plain struct gets the same treatment:

```cpp
/// Voltage limits of one pack.
/**
 * \code{.cpp}
 * const rover_power::PackLimits limits{22.0, 25.2};
 * EXPECT_TRUE(limits.is_low(21.5));
 * \endcode
 */
struct PackLimits
{
  double low;   ///< V, warn below this
  double full;  ///< V, charged
  /// Whether `volts` is below the warning limit.
  bool is_low(double volts) const {return volts < low;}
};
```

## Methods

State units, frame, sign and the failure result, such as "`nullopt` when the frame is too short". Mark an override
with `override`, and let the base declaration document it.

## Node components

A node class shows how to start it, since a program creates it through its plugin name:

```cpp
/// Lifecycle node `motor_driver`: the one owner of the motor serial port.
/**
 * \code{.sh}
 * ros2 launch rover_motor motor.launch.py                   # plugin rover_motor::MotorDriverNode
 * ros2 launch rover_motor motor.launch.py composed:=false   # the motor_driver executable
 * \endcode
 */
```

Check the plugin name against `RCLCPP_COMPONENTS_REGISTER_NODE` and the launch file. Starting it on a rover
reaches real hardware, so a person does that.

## Prove the examples

Put the example lines in the package's gtest, `src/tests/unit/<group>/<package>/test_<name>.cpp`, between two markers:

```cpp
TEST(VoltageWindow, DocExample)
{
  //! [VoltageWindow example]
  rover_power::VoltageWindow window(2);
  window.add(24.0);
  window.add(23.5);
  window.add(23.8);
  EXPECT_EQ(window.lowest(), 23.5);  // 24.0 has left the window
  //! [VoltageWindow example]
}
```

Then run `./rover test <package>`. The header block and the marked lines are two copies: compare them by eye after
each change. A new test file is registered in the suite's `CMakeLists.txt`. A node's start lines are covered by the
package's launch tests; for a new line, add or extend one.
