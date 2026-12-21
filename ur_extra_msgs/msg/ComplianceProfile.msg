# How compliant the arm is during a ComplianceWindow:
# a spring-damper at the TCP around the planned motion.
# The TCP is the one active on the robot controller (its installation's TCP
# offset from the flange). Axis order: x, y, z, rx, ry, rz of the TCP frame.
# The sender keeps values in range; the driver only ignores a schedule with a
# value that is not finite or beyond +-21 million (the packet's range).

# Each >= 0. [N/m, N/m, N/m, N*m/rad, N*m/rad, N*m/rad]
float64[6] stiffness
# Each >= 0. [N*s/m, N*s/m, N*s/m, N*m*s/rad, N*m*s/rad, N*m*s/rad]
float64[6] damping
# Saturation of the spring-damper's linear force, >= 0. [N]
float64 max_force
# The spring force ramps linearly to zero over this long before compliance
# ends (damping kept), >= 0. In scaled time, as ComplianceWindow's times.
# 0 is a step: compliance ends at full spring force, for windows that last
# until the arm is back on the plan. A longer ramp is for windows that end
# with the spring loaded, so servoj takes over from an unloaded one.
# The ramp ends at the window's end, including an end cut short by a later
# schedule: a cut less than this far ahead starts it part-way down, one on
# receipt skips it, and windows lasting less than this start below full force.
duration dt_spring_fade

# Early exit: over the last `dt_early_exit` before compliance ends (in scaled
# time, as `dt_spring_fade`), the robot script switches to servoj on the first
# cycle the arm tracks the plan within both limits, and stays there. Each limit
# bounds the Euclidean norm over the six joints of actual minus planned.
# Without that cycle, compliance ends when its window does. All three 0 never
# exits early; otherwise each is > 0.
duration dt_early_exit
# [rad/s]
float64 early_exit_max_joint_speed_error
# [rad]
float64 early_exit_max_joint_position_error
