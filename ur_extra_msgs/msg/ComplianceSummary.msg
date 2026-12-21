# Outcome of one ComplianceWindow,
# published by the driver once compliance for that window has ended.

# Stamped when published.
Header header
# `header.seq` of the ComplianceSchedule the window came from.
uint32 schedule_seq
# 0-based index into that schedule's profiles.
uint8 profile_idx
# When the window began and ended. All times here are wall times, so at reduced
# speed the window is longer than scheduled. A time not reached before the
# summary was published is the expected one.
time t_window_start
# When a later schedule cut the window short, the time of the cut.
time t_window_end

# Whether the robot script reported compliant at least once.
bool was_compliant
# First and last compliant cycle (zero if never compliant).
time t_compliance_start
time t_compliance_end

# The arm was compliant (`was_compliant`), so there is no reason to give.
uint8 NOT_COMPLIANT_NOT_APPLICABLE=0
# The schedule was replaced or cleared (e.g. the motion was cancelled or
# aborted) before the robot script confirmed it was compliant: before the
# window began, or just after.
uint8 NOT_COMPLIANT_CANCELLED=1
# The window passed without the robot script reporting compliant
# (e.g. the arm controller or the robot program was not running).
uint8 NOT_COMPLIANT_NOT_REPORTED=2
# The driver sent servoj for some or all of the window, because the arm
# controller wrote no planned velocities and accelerations.
uint8 NOT_COMPLIANT_NO_PLANNED_MOTION=3
# Why the arm was never compliant.
uint8 not_compliant_reason

# The window ended.
uint8 END_WINDOW=0
# The schedule was replaced or cleared mid-window.
uint8 END_CANCELLED=1
# The robot script stopped reporting compliant before the window ended.
uint8 END_EARLY=2
# The robot script still reported compliant well after the window ended
# (e.g. a protective stop ended the script).
uint8 END_NOT_REPORTED=3
# The arm tracked the plan within the profile's early-exit limits, so the
# robot script switched to servoj before the window ended.
uint8 END_ON_PLAN=4
# How compliance ended; only meaningful when `was_compliant`.
uint8 end_reason

# Peak magnitude of the TCP force the robot measured (RTDE
# `actual_TCP_force`), from the window's start until the summary. Not the
# spring-damper's commanded force, so it can exceed the profile's
# `max_force`. [N]
float64 max_measured_tcp_force
# TCP position error: the robot script's target minus the actual TCP position,
# while compliant. The target is the planned motion through a first-order lag
# (servoj's lookahead time, 30 ms by default), and the error is along that
# target's TCP axes. Rotation error is not reported. With no TCP offset the
# TCP is the flange, not the tool tip. It is the distance from the planned
# motion, not from a pick target. [m]
# Peak magnitudes.
float64 max_tcp_position_error_x
float64 max_tcp_position_error_y
# Peak in +z only: the tool held short along its axis.
float64 max_tcp_position_error_z
# At the last compliant cycle; positive is held short.
float64 exit_tcp_position_error_z
