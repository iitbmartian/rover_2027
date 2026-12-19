// LinkJson: iproute2's JSON, searched by key name with nlohmann_json.
#include "rover_can_bus/can_supervisor/collectors/machine/link_json.hpp"

#include <optional>
#include <string>

#include "nlohmann/json.hpp"
#include "rover_can_bus/can_supervisor/plain_text.hpp"

namespace rover_can_bus::supervisor
{

namespace
{

using Json = nlohmann::ordered_json;  // keeps the printed order, which the search follows

// The counters ip prints beside the CAN state.
constexpr const char * kExtraStats[] = {
  "restarts", "bus_error", "arbitration_lost", "error_warning", "error_passive", "bus_off"};

// As Python's truth: null, false, 0, "" and an empty list or object are false.
bool truthy(const Json * value)
{
  if (value == nullptr || value->is_null()) {
    return false;
  }
  if (value->is_boolean()) {
    return value->get<bool>();
  }
  if (value->is_number()) {
    return value->get<double>() != 0.0;
  }
  return !value->empty();
}

// The value of `key` in the object `tree` itself, nullptr when there is none.
const Json * member(const Json & tree, const std::string & key)
{
  if (!tree.is_object()) {
    return nullptr;
  }
  const auto found = tree.find(key);
  return found != tree.end() ? &*found : nullptr;
}

// The first value under `key` anywhere in a nested object or list, depth first.
const Json * find(const Json & tree, const std::string & key)
{
  if (const Json * here = member(tree, key)) {
    return here;
  }
  if (!tree.is_object() && !tree.is_array()) {
    return nullptr;
  }
  for (const Json & child : tree) {
    const Json * found = find(child, key);
    if (found != nullptr && !found->is_null()) {
      return found;
    }
  }
  return nullptr;
}

// The value as Python's str() prints it; none for a missing value or null.
std::optional<std::string> text_of(const Json * value)
{
  if (value == nullptr || value->is_null()) {
    return std::nullopt;
  }
  if (value->is_string()) {
    return value->get<std::string>();
  }
  if (value->is_boolean()) {
    return value->get<bool>() ? "True" : "False";
  }
  if (value->is_number_float()) {
    return shortest(value->get<double>());
  }
  return value->dump();
}

// A counter of the interface's rx or tx statistics.
const Json * stat(const Json & link, const std::string & way, const std::string & key)
{
  const Json * stats = member(link, "stats64");
  if (!truthy(stats)) {
    stats = member(link, "stats");
  }
  if (!truthy(stats)) {
    return nullptr;
  }
  const Json * side = member(*stats, way);
  return truthy(side) ? member(*side, key) : nullptr;
}

const Json * berr(const Json & link, const std::string & way)
{
  const Json * counter = find(link, "berr_counter");
  return truthy(counter) ? find(*counter, way) : nullptr;
}

bool has_up_flag(const Json & link)
{
  const Json * flags = member(link, "flags");
  if (!truthy(flags) || !flags->is_array()) {
    return false;
  }
  for (const Json & flag : *flags) {
    if (flag.is_string() && flag.get<std::string>() == "UP") {
      return true;
    }
  }
  return false;
}

void keep(Values & values, const std::string & key, const Json * value)
{
  if (const auto text = text_of(value)) {
    values.set(key, *text);
  }
}

}  // namespace

std::optional<LinkFacts> LinkJson::link(const std::string & text)
{
  const Json all = Json::parse(text, nullptr, false);
  if (all.is_discarded() || !all.is_array() || all.empty() || !all[0].is_object()) {
    return std::nullopt;
  }
  const Json & link = all[0];
  LinkFacts facts;
  facts.up = has_up_flag(link);
  Values & values = facts.values;
  keep(values, "iface_state", find(link, "state"));
  keep(values, "iface_bitrate", find(link, "bitrate"));
  keep(values, "iface_sample_point", find(link, "sample_point"));
  keep(values, "iface_restart_ms", find(link, "restart_ms"));
  keep(values, "iface_txqueuelen", member(link, "txqlen"));
  keep(values, "iface_berr_tx", berr(link, "tx"));
  keep(values, "iface_berr_rx", berr(link, "rx"));
  for (const char * way : {"rx", "tx"}) {
    for (const char * key : {"packets", "errors", "dropped"}) {
      keep(values, std::string("iface_") + way + "_" + key, stat(link, way, key));
    }
  }
  for (const char * key : kExtraStats) {
    keep(values, std::string("iface_") + key, find(link, key));
  }
  return facts;
}

std::optional<std::string> LinkJson::first(const std::string & text, const std::string & key)
{
  const Json all = Json::parse(text, nullptr, false);
  if (all.is_discarded()) {
    return std::nullopt;
  }
  return text_of(find(all, key));
}

}  // namespace rover_can_bus::supervisor
