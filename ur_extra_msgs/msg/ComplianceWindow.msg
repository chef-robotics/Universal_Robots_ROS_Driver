# Span of a trajectory during which the arm is compliant.
# Timing only; the profile says how compliant.
# NOTE: A span, not a (profile, time_from_start) point like a trajectory's, so
# the driver knows when compliance ends without looking ahead. The cost is
# that windows can overlap by mistake; the sender must keep them in order and
# apart, which the driver does not check.

# Relative to the owning message's stamp, like `time_from_start`, and like it
# in scaled time: when the robot runs below full speed or pauses, the window
# stretches with the motion it was planned for.
# 0 <= begin < end.
duration dt_stamp_to_begin
duration dt_stamp_to_end
# 0-based index into the owning message's compliance profiles.
# Windows may share a profile.
uint8 profile_idx
