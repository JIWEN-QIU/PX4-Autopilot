#pragma once
#include <cstdint>
namespace phase5_native_idle {
struct Inputs {
 bool native_zero_request{false}, armed{false}, automatic{false}, land_detected{false};
 bool record_valid{false}, rollout_enabled{false}, rollout_active{false}, rollout_landed{false};
 uint64_t armed_time{0}, record_arm_time{0}, record_timestamp{0}, record_boot{0}, record_session{0};
 uint64_t rollout_timestamp{0}, rollout_boot{0}, rollout_session{0}, landed_transition{0};
 uint64_t land_timestamp{0}, configuration_timestamp{0};
};
inline bool fresh(uint64_t stamp, uint64_t now, uint64_t max_age) {
 return stamp != 0 && stamp <= now && now - stamp <= max_age;
}
inline bool allowed(const Inputs &i, uint64_t now) {
 // Native LAND/configuration topics publish at 1Hz when unchanged.
 return i.native_zero_request && i.armed && i.automatic && i.land_detected
   && i.record_valid && i.rollout_enabled && i.rollout_active && i.rollout_landed
   && i.armed_time != 0 && i.record_arm_time >= i.armed_time && i.record_arm_time <= now
   && i.record_boot != 0 && i.record_session != 0
   && i.record_boot == i.rollout_boot && i.record_session == i.rollout_session
   && i.landed_transition >= i.record_arm_time && i.landed_transition <= now
   && i.land_timestamp >= i.armed_time && i.configuration_timestamp >= i.armed_time
   && fresh(i.record_timestamp, now, 500000) && fresh(i.rollout_timestamp, now, 500000)
   && fresh(i.land_timestamp, now, 1500000) && fresh(i.configuration_timestamp, now, 1500000);
}
}
