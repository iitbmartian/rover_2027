// BoardForm: the boxes of one board read from flat parameters, what each box refuses, and the
// forms that make no sense refused at the start. There is no limit of duty or time.
#include <gtest/gtest.h>

#include <cfloat>
#include <cmath>
#include <stdexcept>
#include <string>

#include "form_parameters.hpp"
#include "rover_bench/forms/board_form.hpp"

namespace
{

using rover_bench::BoardForm;
using rover_bench::MessageKind;
using rover_bench_test::odrive_form;
using rover_bench_test::odrive_parameters;
using rover_bench_test::servo_form;
using rover_bench_test::servo_parameters;
using rover_bench_test::stm32_form;
using rover_bench_test::stm32_parameters;

TEST(BoardForm, AnStm32FormIsReadFromItsParameters)
{
  const BoardForm form = stm32_form();
  EXPECT_EQ(form.board(), "fr");
  EXPECT_EQ(form.message(), MessageKind::kStm32);
  ASSERT_EQ(form.boxes().size(), 2u);
  EXPECT_EQ(form.boxes()[0].name, "motor1");
  EXPECT_EQ(form.boxes()[1].name, "motor2");
  EXPECT_EQ(form.box_names(), "motor1, motor2");
}

TEST(BoardForm, AServoFormHasADutyAndAPosition)
{
  const BoardForm form = servo_form();
  EXPECT_EQ(form.message(), MessageKind::kStm32Servo);
  ASSERT_TRUE(form.box("servo") != nullptr);
  EXPECT_TRUE(form.box("servo")->position());
  EXPECT_FALSE(form.box("motor1")->position());
}

TEST(BoardForm, AnOdriveFormHasTheSpeedBox)
{
  const BoardForm form = odrive_form();
  EXPECT_EQ(form.message(), MessageKind::kOdrive);
  ASSERT_EQ(form.boxes().size(), 1u);
  EXPECT_EQ(form.boxes()[0].name, "input_velocity");
}

TEST(BoardForm, ABoxIsFoundByName)
{
  const BoardForm form = stm32_form();
  ASSERT_TRUE(form.box("motor2") != nullptr);
  EXPECT_EQ(form.box("motor2")->name, "motor2");
  EXPECT_TRUE(form.box("input_velocity") == nullptr);
}

TEST(BoardForm, ADutyUpToOneEitherWayIsTaken)
{
  const BoardForm form = stm32_form();  // the box lives in the form
  const auto & box = *form.box("motor1");
  EXPECT_EQ(box.problem(1.0), "");
  EXPECT_EQ(box.problem(-1.0), "");
  EXPECT_EQ(box.problem(0.0), "");
}

TEST(BoardForm, ADutyBeyondOneIsRefused)
{
  const BoardForm form = stm32_form();  // the box lives in the form
  const auto & box = *form.box("motor1");
  EXPECT_EQ(box.problem(1.1), "motor1 is a duty, -1 to 1");
  EXPECT_EQ(box.problem(-1.1), "motor1 is a duty, -1 to 1");
}

TEST(BoardForm, AServoIsAPositionFromZeroToOne)
{
  const BoardForm form = servo_form();  // the box lives in the form
  const auto & box = *form.box("servo");
  EXPECT_EQ(box.problem(0.0), "");
  EXPECT_EQ(box.problem(1.0), "");
  EXPECT_EQ(box.problem(1.5), "servo is a position, 0 to 1");
  EXPECT_EQ(box.problem(-0.1), "servo is a position, 0 to 1");
}

TEST(BoardForm, ASpeedIsTakenAtAnySizeThatFitsAFloat)
{
  const BoardForm form = odrive_form();  // the box lives in the form
  const auto & box = *form.box("input_velocity");
  EXPECT_EQ(box.problem(0.7), "");
  EXPECT_EQ(box.problem(-25.0), "");
  EXPECT_EQ(box.problem(FLT_MAX), "");
  EXPECT_NE(box.problem(1e300), "");
  EXPECT_NE(box.problem(-1e300), "");
}

TEST(BoardForm, AValueThatIsNoNumberIsRefused)
{
  const BoardForm form = stm32_form();  // the box lives in the form
  const auto & box = *form.box("motor1");
  EXPECT_EQ(box.problem(std::nan("")), "motor1 is not a number");
  EXPECT_EQ(box.problem(INFINITY), "motor1 is not a number");
}

TEST(BoardForm, AnUnsetParameterStopsTheStart)
{
  auto p = stm32_parameters();
  p.lists_.erase("fr.boxes");
  EXPECT_THROW(BoardForm::from_parameters("fr", p), std::invalid_argument);
}

TEST(BoardForm, AnUnknownMessageIsRefused)
{
  auto p = stm32_parameters();
  p.texts_["fr.message"] = "servo";
  EXPECT_THROW(BoardForm::from_parameters("fr", p), std::invalid_argument);
}

TEST(BoardForm, ABoxThatIsNoFieldOfTheMessageIsRefused)
{
  auto odrive = odrive_parameters();
  odrive.texts_["shoulder.message"] = "stm32";
  EXPECT_THROW(BoardForm::from_parameters("shoulder", odrive), std::invalid_argument);
  auto gripper = servo_parameters();
  gripper.lists_["gripper.boxes"] = {"motor1", "motor2"};
  EXPECT_THROW(BoardForm::from_parameters("gripper", gripper), std::invalid_argument);
}

TEST(BoardForm, AFormWithoutBoxesOrTwiceTheSameBoxIsRefused)
{
  auto none = stm32_parameters();
  none.lists_["fr.boxes"] = {};
  EXPECT_THROW(BoardForm::from_parameters("fr", none), std::invalid_argument);
  auto twice = stm32_parameters();
  twice.lists_["fr.boxes"] = {"motor1", "motor1"};
  EXPECT_THROW(BoardForm::from_parameters("fr", twice), std::invalid_argument);
}

}  // namespace
