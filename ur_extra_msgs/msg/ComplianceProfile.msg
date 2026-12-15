# How compliant the arm is during a ComplianceWindow:
# a tool-frame spring-damper around the planned motion.
# Tool-frame order: x, y, z, rx, ry, rz.

# [N/m, N/m, N/m, N·m/rad, N·m/rad, N·m/rad]
float64[6] stiffness
# [N·s/m, N·s/m, N·s/m, N·m·s/rad, N·m·s/rad, N·m·s/rad]
float64[6] damping
# Saturation of the spring-damper's linear force.
float64 max_force  # [N]
# The spring force ramps linearly to zero over this long before compliance
# ends (damping kept), so servoj takes over from an unloaded spring.
# 0 ends compliance at full spring force.
float64 spring_fade_duration  # [s]

# Early exit: over the last `early_exit_duration` before compliance ends,
# the robot script switches to servoj on the first cycle the arm tracks the
# plan within both limits, and stays there. Each limit bounds the Euclidean
# norm over the six joints of actual minus planned. Without that cycle,
# compliance ends when its window does. All three 0 never exits early.
float64 early_exit_duration  # [s]
float64 early_exit_max_joint_speed_error  # [rad/s]
float64 early_exit_max_joint_position_error  # [rad]
