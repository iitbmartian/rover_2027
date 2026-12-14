#include "buzzer_logic.h"

#include <math.h>

bool BuzzerLogic::low(float volts, float limit) const
{
  return !isnan(volts) && volts < limit;
}

void BuzzerLogic::update(uint32_t now_ms, float battery_volts, float pack_volts, bool bms_alive)
{
  // an alarm that is on ends only above the limit plus the hysteresis
  const float limit = ALARM_VOLTS + (alarm_ != ALARM_OFF ? ALARM_HYSTERESIS_V : 0.0f);
  const bool battery_low = low(battery_volts, limit);
  // both must agree while the BMS answers; without its pack voltage the battery pin decides alone
  const bool pack_known = bms_alive && !isnan(pack_volts);
  const bool wanted_low = pack_known ? (battery_low && low(pack_volts, limit)) : battery_low;
  const uint8_t wanted = !wanted_low ? ALARM_OFF :
    (bms_alive ? ALARM_UNDER_VOLTAGE : ALARM_BMS_SILENT);

  if (wanted == ALARM_OFF) {
    pending_ = false;
    alarm_ = ALARM_OFF;
    on_ = false;
    return;
  }
  if (alarm_ == ALARM_OFF) {  // a new dip: wait out the debounce
    if (!pending_) {
      pending_ = true;
      pending_ms_ = now_ms;
    }
    if (static_cast<uint32_t>(now_ms - pending_ms_) < ALARM_DEBOUNCE_MS) {
      return;
    }
    pending_ = false;
    alarm_ = wanted;
    started_ms_ = now_ms;
  } else if (alarm_ != wanted) {  // the pattern changes, and starts over
    alarm_ = wanted;
    started_ms_ = now_ms;
  }
  const bool silent = alarm_ == ALARM_BMS_SILENT;
  const uint32_t on_ms = silent ? SILENT_BEEP_ON_MS : BEEP_ON_MS;
  const uint32_t off_ms = silent ? SILENT_BEEP_OFF_MS : BEEP_OFF_MS;
  on_ = static_cast<uint32_t>(now_ms - started_ms_) % (on_ms + off_ms) < on_ms;
}
