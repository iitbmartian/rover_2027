// Text operations the supervisor's rows and the doctor's checks share, done as Python's str does.
#pragma once

#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

/// The parts with `separator` between each two.
std::string join(const std::vector<std::string> & parts, const std::string & separator);

/// The pieces of `text` between each `separator`, as Python's `text.split(separator)`.
std::vector<std::string> split(const std::string & text, const std::string & separator);

/// The words of `text` between runs of white space, as Python's `text.split()`.
std::vector<std::string> words(const std::string & text);

/// The lines of `text` without their line ends, as Python's `text.splitlines()`.
std::vector<std::string> lines_of(const std::string & text);

/// The part of `text` before the first `separator`, all of it when there is none.
std::string before(const std::string & text, const std::string & separator);

/// Whether `text` begins with `start`.
bool starts_with(const std::string & text, const std::string & start);

/// Whether `text` ends with `end`.
bool ends_with(const std::string & text, const std::string & end);

/// Whether `part` occurs in `text`.
bool contains(const std::string & text, const std::string & part);

/// `text` without `start` at its beginning, unchanged when it does not begin with it.
std::string without_prefix(const std::string & text, const std::string & start);

/// `text` without `end` at its end, unchanged when it does not end with it.
std::string without_suffix(const std::string & text, const std::string & end);

/// `text` without white space at either end.
std::string trimmed(const std::string & text);

/// `value` with `decimals` digits after the point, as Python's `f"{value:.1f}"`.
std::string fixed(double value, int decimals);

/// `value` in at most `digits` significant digits, as Python's `f"{value:.4g}"` (`:g` is 6).
std::string general(double value, int digits = 6);

/// The shortest text that reads back as `value`, as Python's `repr`: 2.0, 0.0001, 1e+16.
std::string shortest(double value);

}  // namespace rover_can_bus::supervisor
