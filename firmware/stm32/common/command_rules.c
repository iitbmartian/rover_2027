#include "command_rules.h"

#define SEQUENCE_PERIOD 255u  // the counter runs 1 to 255

void command_rules_init(CommandRules *rules){
    rules->last_sequence = 0;
    rules->timed_out = true;
    rules->last_tick = 0;
}

bool command_rules_accept(CommandRules *rules, uint8_t sequence, uint32_t now_ms){
    if (sequence != 0){
        if (rules->last_sequence != 0){
            uint32_t ahead = ((uint32_t)sequence + SEQUENCE_PERIOD - rules->last_sequence) % SEQUENCE_PERIOD;
            if (ahead == 0u || ahead > SEQUENCE_PERIOD / 2u) return false;  // a repeat or an old frame
        }
        rules->last_sequence = sequence;
    }
    rules->last_tick = now_ms;
    rules->timed_out = false;
    return true;
}

bool command_rules_expired(CommandRules *rules, uint32_t now_ms, uint32_t timeout_ms){
    if (now_ms - rules->last_tick >= timeout_ms) rules->timed_out = true;
    return rules->timed_out;
}
