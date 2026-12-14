// traverse_goal.hpp - transport-agnostic "go to B" request (step 6). No ROS, no JSON library.
//
// One TraverseGoal definition, three carriers: the ROS msg/action (sparrow_traverse_ros), a JSON object on a
// rosbridge WebSocket (phone UI, step 7), and a plain C++ struct (tests, CLI). All of them end up here.
// This is a REQUEST for a plan + motion. It carries no stop/safing semantics: stop stays on the Teensy and the
// mux priority is stop > teleop > Nav2. Nothing in this file can move or stop the rover.
// Traces to: MR-531 / MR-533 TBD (go-to-point command; exact IDs to be confirmed against the requirements doc).
#pragma once
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <map>
#include <sstream>
#include <string>
#include "sparrow_traverse/traverse_planner.hpp"

namespace sparrow {

struct TraverseGoal {
  std::string frame_id = "map";  // must be the planner's global frame (local ENU metres, REP-105)
  double x = 0, y = 0;           // goal in frame_id, metres
  double tolerance_m = 1.0;      // arrival radius used by the controller. TBD - placeholder, not a requirement.
  Mode mode = Mode::Fastest;
  bool sunlight_only = false;
};

enum class GoalError { None, BadFrame, NotFinite, BadTolerance, BadMode, ParseError };

inline const char* toString(GoalError e) {
  switch (e) {
    case GoalError::None: return "none";
    case GoalError::BadFrame: return "bad_frame";
    case GoalError::NotFinite: return "not_finite";
    case GoalError::BadTolerance: return "bad_tolerance";
    case GoalError::BadMode: return "bad_mode";
    case GoalError::ParseError: return "parse_error";
  }
  return "?";
}

inline const char* toString(Mode m) { return m == Mode::Safest ? "safest" : "fastest"; }

// Cheap structural validation only. Whether the goal is reachable / inside the geofence is the planner's job
// and comes back as a Reject reason.
inline GoalError validate(const TraverseGoal& g, const std::string& expected_frame = "map",
                          double max_tolerance_m = 1000.0) {
  if (g.frame_id != expected_frame) return GoalError::BadFrame;
  if (!std::isfinite(g.x) || !std::isfinite(g.y)) return GoalError::NotFinite;
  if (!std::isfinite(g.tolerance_m) || g.tolerance_m <= 0.0 || g.tolerance_m > max_tolerance_m) return GoalError::BadTolerance;
  return GoalError::None;
}

inline TraverseRequest toRequest(const TraverseGoal& g, double start_x, double start_y, double battery_wh = -1.0) {
  TraverseRequest r;
  r.start_x = start_x; r.start_y = start_y;
  r.goal_x = g.x; r.goal_y = g.y;
  r.mode = g.mode;
  r.sunlight_only = g.sunlight_only;
  r.battery_wh = battery_wh;
  return r;
}

// ---- JSON (flat object only: string / number / bool values) ----
inline std::string toJson(const TraverseGoal& g) {
  std::ostringstream o;
  o.precision(17);
  o << "{\"frame_id\":\"" << g.frame_id << "\",\"x\":" << g.x << ",\"y\":" << g.y
    << ",\"tolerance_m\":" << g.tolerance_m << ",\"mode\":\"" << toString(g.mode)
    << "\",\"sunlight_only\":" << (g.sunlight_only ? "true" : "false") << "}";
  return o.str();
}

namespace detail {
struct JsonVal { enum Kind { Str, Num, Bool } kind = Num; std::string s; double n = 0; bool b = false; };

inline void skipWs(const std::string& t, std::size_t& i) { while (i < t.size() && std::isspace((unsigned char)t[i])) ++i; }

inline bool parseString(const std::string& t, std::size_t& i, std::string& out) {
  if (i >= t.size() || t[i] != '"') return false;
  ++i;
  out.clear();
  while (i < t.size() && t[i] != '"') {
    if (t[i] == '\\') {  // only the escapes a goal could plausibly contain
      if (++i >= t.size()) return false;
      switch (t[i]) { case '"': out += '"'; break; case '\\': out += '\\'; break; case '/': out += '/'; break; default: return false; }
    } else {
      out += t[i];
    }
    ++i;
  }
  if (i >= t.size()) return false;
  ++i;
  return true;
}

inline bool parseFlatObject(const std::string& t, std::map<std::string, JsonVal>& out) {
  std::size_t i = 0;
  skipWs(t, i);
  if (i >= t.size() || t[i] != '{') return false;
  ++i;
  skipWs(t, i);
  if (i < t.size() && t[i] == '}') { ++i; skipWs(t, i); return i == t.size(); }
  for (;;) {
    skipWs(t, i);
    std::string key;
    if (!parseString(t, i, key)) return false;
    skipWs(t, i);
    if (i >= t.size() || t[i] != ':') return false;
    ++i;
    skipWs(t, i);
    JsonVal v;
    if (i < t.size() && t[i] == '"') {
      v.kind = JsonVal::Str;
      if (!parseString(t, i, v.s)) return false;
    } else if (t.compare(i, 4, "true") == 0) {
      v.kind = JsonVal::Bool; v.b = true; i += 4;
    } else if (t.compare(i, 5, "false") == 0) {
      v.kind = JsonVal::Bool; v.b = false; i += 5;
    } else {
      const char* b = t.c_str() + i;
      char* e = nullptr;
      v.n = std::strtod(b, &e);
      if (e == b) return false;
      v.kind = JsonVal::Num;
      i += std::size_t(e - b);
    }
    out[key] = v;
    skipWs(t, i);
    if (i < t.size() && t[i] == ',') { ++i; continue; }
    if (i < t.size() && t[i] == '}') { ++i; skipWs(t, i); return i == t.size(); }
    return false;
  }
}
}  // namespace detail

// Parses the JSON form. Unknown keys are ignored. Missing keys keep the TraverseGoal defaults EXCEPT x and y,
// which are required (a goal without a position must not silently become (0,0)).
// Wrong types, bad mode strings and trailing garbage are errors. Returns GoalError::None on success; the result
// is also run through validate().
inline GoalError fromJson(const std::string& text, TraverseGoal& out, const std::string& expected_frame = "map") {
  std::map<std::string, detail::JsonVal> kv;
  if (!detail::parseFlatObject(text, kv)) return GoalError::ParseError;
  using K = detail::JsonVal;
  TraverseGoal g;
  g.frame_id = expected_frame;
  auto it = kv.find("x");
  if (it == kv.end() || it->second.kind != K::Num) return GoalError::ParseError;
  g.x = it->second.n;
  it = kv.find("y");
  if (it == kv.end() || it->second.kind != K::Num) return GoalError::ParseError;
  g.y = it->second.n;
  if ((it = kv.find("frame_id")) != kv.end()) {
    if (it->second.kind != K::Str) return GoalError::ParseError;
    g.frame_id = it->second.s;
  }
  if ((it = kv.find("tolerance_m")) != kv.end()) {
    if (it->second.kind != K::Num) return GoalError::ParseError;
    g.tolerance_m = it->second.n;
  }
  if ((it = kv.find("mode")) != kv.end()) {
    if (it->second.kind != K::Str) return GoalError::ParseError;
    if (it->second.s == "fastest") g.mode = Mode::Fastest;
    else if (it->second.s == "safest") g.mode = Mode::Safest;
    else return GoalError::BadMode;
  }
  if ((it = kv.find("sunlight_only")) != kv.end()) {
    if (it->second.kind != K::Bool) return GoalError::ParseError;
    g.sunlight_only = it->second.b;
  }
  const GoalError e = validate(g, expected_frame);
  if (e != GoalError::None) return e;
  out = g;
  return GoalError::None;
}

}  // namespace sparrow
