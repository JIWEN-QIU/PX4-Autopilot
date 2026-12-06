#pragma once
#include <cmath>
#include <cstdint>

namespace runwaytakeoff {
// PX4-only guidance around a fixed offset line, not the runway centerline.
class Phase5RolloutLine {
public:
 enum Reason : uint8_t { NOT_READY=0, TRACKING=1, STOPPED=2, STALE=3, INVALID=4 };
 struct Inputs {
  bool eligible{false}, position_valid{false}, velocity_valid{false}, heading_valid{false};
  bool heading_only{false}; // prepare locked heading before landed; no lateral correction in air
  uint64_t position_timestamp{0}, heading_timestamp{0};
  float x{NAN}, y{NAN}, vx{NAN}, vy{NAN};
  float origin_x{NAN}, origin_y{NAN}, locked_heading{NAN};
  float lookahead_time{3.f}, max_correction_rad{0.1745329252f};
 };
 struct Verdict {
  bool valid{false}, stopped{false};
  uint8_t reason{NOT_READY};
  float heading{NAN}, cross_track{NAN}, cross_speed{NAN}, lookahead{NAN};
 };
 static Verdict evaluate(const Inputs &i, uint64_t now) {
  Verdict o{};
  if (!i.eligible) { return o; }
  if (!i.position_valid || !i.velocity_valid || !i.heading_valid
      || !std::isfinite(i.x) || !std::isfinite(i.y) || !std::isfinite(i.vx) || !std::isfinite(i.vy)
      || !std::isfinite(i.origin_x) || !std::isfinite(i.origin_y) || !std::isfinite(i.locked_heading)
      || !std::isfinite(i.lookahead_time) || i.lookahead_time < 1.f || i.lookahead_time > 10.f
      || !std::isfinite(i.max_correction_rad) || i.max_correction_rad <= 0.f
      || i.max_correction_rad > 0.2617993878f) { o.reason=INVALID; return o; }
  if (i.position_timestamp==0 || i.heading_timestamp==0 || i.position_timestamp>now || i.heading_timestamp>now
      || now-i.position_timestamp>250000 || now-i.heading_timestamp>250000) { o.reason=STALE; return o; }
  const float speed=std::hypot(i.vx,i.vy);
  const float c=std::cos(i.locked_heading), s=std::sin(i.locked_heading);
  o.cross_track=-(i.x-i.origin_x)*s+(i.y-i.origin_y)*c;
  o.cross_speed=-i.vx*s+i.vy*c;
  if (speed<=0.3f) { o.stopped=true; o.reason=STOPPED; return o; }
  o.lookahead=std::fmax(3.f,speed*i.lookahead_time);
  const float predicted=o.cross_track+0.5f*i.lookahead_time*o.cross_speed;
  const float correction=i.heading_only ? 0.f :
    std::fmax(-i.max_correction_rad,std::fmin(i.max_correction_rad,-std::atan2(predicted,o.lookahead)));
  o.heading=std::atan2(std::sin(i.locked_heading+correction),std::cos(i.locked_heading+correction));
  if (o.heading <= -3.14159265358979323846f) { o.heading = 3.14159265358979323846f; }
  o.valid=true; o.reason=TRACKING;
  return o;
 }
};
}
