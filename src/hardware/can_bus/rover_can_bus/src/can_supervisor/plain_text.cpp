// Text operations done as Python's str does them.
#include "rover_can_bus/can_supervisor/plain_text.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace rover_can_bus::supervisor
{

namespace
{

bool is_space(char c)
{
  return std::isspace(static_cast<unsigned char>(c)) != 0;
}

// printf with one value into a string of the right size.
template<typename ... Args>
std::string printed(const char * format, Args... args)
{
  const int size = std::snprintf(nullptr, 0, format, args ...);
  std::vector<char> text(static_cast<std::size_t>(size > 0 ? size : 0) + 1);
  std::snprintf(text.data(), text.size(), format, args ...);
  return text.data();
}

}  // namespace

std::string join(const std::vector<std::string> & parts, const std::string & separator)
{
  std::string text;
  for (std::size_t i = 0; i < parts.size(); ++i) {
    text += (i == 0 ? "" : separator) + parts[i];
  }
  return text;
}

std::vector<std::string> split(const std::string & text, const std::string & separator)
{
  std::vector<std::string> pieces;
  std::size_t start = 0;
  std::size_t at = text.find(separator);
  while (at != std::string::npos) {
    pieces.push_back(text.substr(start, at - start));
    start = at + separator.size();
    at = text.find(separator, start);
  }
  pieces.push_back(text.substr(start));
  return pieces;
}

std::vector<std::string> words(const std::string & text)
{
  std::vector<std::string> found;
  std::string word;
  for (const char c : text) {
    if (!is_space(c)) {
      word += c;
    } else if (!word.empty()) {
      found.push_back(word);
      word.clear();
    }
  }
  if (!word.empty()) {
    found.push_back(word);
  }
  return found;
}

std::vector<std::string> lines_of(const std::string & text)
{
  std::vector<std::string> found;
  std::string line;
  for (std::size_t i = 0; i < text.size(); ++i) {
    if (text[i] != '\n' && text[i] != '\r') {
      line += text[i];
      continue;
    }
    if (text[i] == '\r' && i + 1 < text.size() && text[i + 1] == '\n') {
      ++i;
    }
    found.push_back(line);
    line.clear();
  }
  if (!line.empty()) {
    found.push_back(line);
  }
  return found;
}

std::string before(const std::string & text, const std::string & separator)
{
  return text.substr(0, text.find(separator));
}

bool starts_with(const std::string & text, const std::string & start)
{
  return text.compare(0, start.size(), start) == 0;
}

bool ends_with(const std::string & text, const std::string & end)
{
  return text.size() >= end.size() && text.compare(text.size() - end.size(), end.size(), end) == 0;
}

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

std::string without_prefix(const std::string & text, const std::string & start)
{
  return starts_with(text, start) ? text.substr(start.size()) : text;
}

std::string without_suffix(const std::string & text, const std::string & end)
{
  return ends_with(text, end) ? text.substr(0, text.size() - end.size()) : text;
}

std::string trimmed(const std::string & text)
{
  std::size_t first = 0;
  std::size_t last = text.size();
  while (first < last && is_space(text[first])) {
    ++first;
  }
  while (last > first && is_space(text[last - 1])) {
    --last;
  }
  return text.substr(first, last - first);
}

std::string fixed(double value, int decimals)
{
  return printed("%.*f", decimals, value);
}

std::string general(double value, int digits)
{
  return printed("%.*g", digits, value);
}

std::string shortest(double value)
{
  if (std::isnan(value)) {
    return "nan";
  }
  if (std::isinf(value)) {
    return value > 0 ? "inf" : "-inf";
  }
  // the fewest digits that read back as the same number
  int digits = 0;
  std::string text = printed("%.*e", digits, value);
  while (digits < 17 && std::strtod(text.c_str(), nullptr) != value) {
    text = printed("%.*e", ++digits, value);
  }
  const std::size_t e = text.find('e');
  const int exponent = std::atoi(text.c_str() + e + 1);
  if (exponent < -4 || exponent >= 16) {
    return text.substr(0, e) + "e" + printed("%+03d", exponent);
  }
  const int decimals = digits > exponent ? digits - exponent : 0;
  return printed("%.*f", decimals, value) + (decimals == 0 ? ".0" : "");
}

}  // namespace rover_can_bus::supervisor
