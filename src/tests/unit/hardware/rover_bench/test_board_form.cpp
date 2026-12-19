// BoardForm: the boxes of one board read from flat parameters, the limits of each box, and the
// forms that make no sense refused at the start.
#include <gtest/gtest.h>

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
using rover_bench_test::stm32_form;
using rover_bench_test::stm32_parameters;

TEST(BoardForm, AnStm32FormIsReadFromItsParameters)
{
  const BoardForm form = stm32_form();
  EXPECT_EQ(form.board(), "fr");
  EXPECT_EQ(form.message(), MessageKind::kStm32);
  EXPECT_EQ(form.seconds(), 2.0);
  ASSERT_EQ(form.boxes().size(), 2u);
  EXPECT_EQ(form.boxes()[0].name, "motor1");
  EXPECT_EQ(form.boxes()[0].unit, "duty");
  EXPECT_EQ(form.boxes()[0].max, 1.0);
  EXPECT_EQ(form.boxes()[0].default_value, 0.2);
  EXPECT_EQ(form.boxes()[0].max_seconds, 5.0);
  EXPECT_EQ(form.boxes()[1].max_seconds, 600.0);
}

TEST(BoardForm, AnOdriveFormHasTheSpeedBox)
{
  const BoardForm form = odrive_form();
  EXPECT_EQ(form.message(), MessageKind::kOdrive);
  ASSERT_EQ(form.boxes().size(), 1u);
  EXPECT_EQ(form.boxes()[0].name, "input_velocity");
  EXPECT_EQ(form.boxes()[0].unit, "turn/s");
}

TEST(BoardForm, ABoxIsFoundByName)
{
  const BoardForm form = stm32_form();
  ASSERT_TRUE(form.box("motor2") != nullptr);
  EXPECT_EQ(form.box("motor2")->name, "motor2");
  EXPECT_TRUE(form.box("input_velocity") == nullptr);
}

TEST(BoardForm, AValueUpToTheMaxEitherWayIsTaken)
{
  const BoardForm form = stm32_form();
  const auto & box = *form.box("motor1");
  EXPECT_EQ(box.problem(1.0), "");
  EXPECT_EQ(box.problem(-1.0), "");
  EXPECT_EQ(box.problem(0.0), "");
}

TEST(BoardForm, AValueOverTheMaxIsRefusedWithTheLimit)
{
  const BoardForm form = odrive_form();
  const auto & box = *form.box("input_velocity");
  EXPECT_EQ(box.problem(0.6), "input_velocity is at most 0.5 turn/s either way");
  EXPECT_EQ(box.problem(-0.6), "input_velocity is at most 0.5 turn/s either way");
}

TEST(BoardForm, AValueThatIsNoNumberIsRefused)
{
  const BoardForm form = stm32_form();
  const auto & box = *form.box("motor1");
  EXPECT_EQ(box.problem(std::nan("")), "motor1 is not a number");
  EXPECT_EQ(box.problem(INFINITY), "motor1 is not a number");
}

TEST(BoardForm, AnUnsetParameterStopsTheStart)
{
  auto p = stm32_parameters();
  p.numbers_.erase("fr.motor2.max_seconds");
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
  auto p = odrive_parameters();
  p.texts_["shoulder.message"] = "stm32";
  EXPECT_THROW(BoardForm::from_parameters("shoulder", p), std::invalid_argument);
}

TEST(BoardForm, ALimitOfZeroOrADefaultOverTheMaxIsRefused)
{
  auto zero = stm32_parameters();
  zero.numbers_["fr.motor1.max"] = 0.0;
  EXPECT_THROW(BoardForm::from_parameters("fr", zero), std::invalid_argument);
  auto over = stm32_parameters();
  over.numbers_["fr.motor1.default"] = 1.5;
  EXPECT_THROW(BoardForm::from_parameters("fr", over), std::invalid_argument);
  auto short_run = stm32_parameters();
  short_run.numbers_["fr.motor1.max_seconds"] = 0.0;
  EXPECT_THROW(BoardForm::from_parameters("fr", short_run), std::invalid_argument);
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
