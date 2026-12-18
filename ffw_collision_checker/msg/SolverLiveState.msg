# Effective live solver settings of ffw_ik_solver_teleop (the primary),
# latched (transient_local) and republished on change on /ik_solver/live_state.
# ffw_ik_shadow_solver applies these so a parallel solve matches the primary.

# Joint-name substrings frozen in the QP: group toggles (arm_l/arm_r/lift),
# /teleop_locks per-joint locks, hard_locked_joints, and the always-frozen head.
string[] frozen_joints

# Task weight per arm; 0.0 while that arm group is disabled.
float64 left_weight_scale
float64 right_weight_scale

# Keep-out zones placed from the live female row (include/smtm_zones.hpp): 6 numbers per box,
# center xyz then half sizes xyz, world frame. Empty = none placed.
float64[] zone_boxes
