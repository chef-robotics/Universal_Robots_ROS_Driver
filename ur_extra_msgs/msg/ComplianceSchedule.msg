# Compliance for one trajectory, sent to the driver.
# Applied from `header.stamp`, as a joint trajectory controller applies a new
# goal from its start time: held windows that end by then are kept, one
# running across it is cut there, later ones are dropped, then these windows
# are added. So an empty schedule clears from its stamp. Stamp 0 means on
# receipt, for the cut-off and the windows alike. The driver rejects an
# invalid schedule (and clears on receipt).
# Clearing on receipt (an empty schedule stamped 0, as sent on a cancel or
# abort) ends a running window at once, at full spring force: the spring fade
# is skipped, and the robot script must hand the arm back to servoj smoothly.

# Window times are relative to `stamp`, which is in wall time, as a trajectory
# goal's is. The publisher fills `seq`, which
# ComplianceSummary.schedule_seq refers to. `frame_id` is unused.
Header header
ComplianceProfile[] profiles
# Ordered and non-overlapping.
ComplianceWindow[] windows
