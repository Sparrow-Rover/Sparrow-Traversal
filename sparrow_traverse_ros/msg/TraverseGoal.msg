# "Drive to B" request. Transport-agnostic: the same fields are accepted as JSON (see
# sparrow_traverse_core/traverse_goal.hpp) so the phone UI over rosbridge, a CLI and ROS nodes share one definition.
# This only REQUESTS a plan and motion. It cannot stop the rover; stop/safing stay on the Teensy
# (mux priority: stop > teleop > Nav2).
string frame_id             # must equal the planner's global frame ("map", local ENU metres, REP-105)
float64 x                   # metres in frame_id
float64 y
float64 tolerance_m         # arrival radius for the controller. TBD - placeholder, not a requirement
string mode                 # "fastest" or "safest"
bool sunlight_only          # force the shadow constraint for this goal
