# Per-tick internal state of ffw_ik_solver_teleop, published on /ik_solver/debug
# (one message per control tick) so a passive bag recording can reconstruct
# what the solver did and why. Poses are in the solver's MuJoCo world frame.

std_msgs/Header header
uint64 tick

# Timing
float64 loop_dt            # s since the previous tick started
float64 solve_time         # s spent in this tick's solveStep (0 when it did not run)

# Mode / gating
string mode                # ARM or BASE
bool rail_mode             # external qpos rail owns the tick
bool solving_to_home       # pose load / home reset homing in progress
bool solved                # solveStep ran this tick (false = idle sleep or rail)
bool ee_settled            # solver considers the EE settled (sleeps next tick)
bool operator_recently_active
int32 ticks_since_raw_move

# Step result
float64 step_size
bool converged
bool early_converged
bool stalled
float64 error              # weighted EE task error
float64 min_dist           # closest contact distance (m)
float64 min_clearance      # closest contact distance minus its d_safe (m)
float64 objective_total
float64 nullspace_weight   # active manipulability null-space weight
float64 fold_leak          # arm-fold projection leak alpha (0..1)

# Goals
geometry_msgs/Pose raw_target_l    # operator goal before the leash
geometry_msgs/Pose raw_target_r
geometry_msgs/Pose target_l        # goal solveStep chased this tick (after the leash)
geometry_msgs/Pose target_r

# Solver joint state
string[] frozen_joints     # joint-name substrings frozen in the QP
string[] joint_names       # one per qpos / dq entry
float64[] qpos             # solver qpos after this tick
float64[] dq               # last QP joint velocity (rad/s, m/s)
