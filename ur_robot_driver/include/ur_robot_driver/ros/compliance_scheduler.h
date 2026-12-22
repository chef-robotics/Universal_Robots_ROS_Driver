#ifndef UR_DRIVER_ROS_COMPLIANCE_SCHEDULER_H_INCLUDED
#define UR_DRIVER_ROS_COMPLIANCE_SCHEDULER_H_INCLUDED

#include <array>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include <boost/optional.hpp>
#include <ros/time.h>
#include <ur_extra_msgs/ComplianceSchedule.h>
#include <ur_extra_msgs/ComplianceSummary.h>

#include "ur_robot_driver/comm/compliance_parameters.h"
#include "ur_robot_driver/ur/version_information.h"

namespace ur_driver
{
/*!
 * \brief Values of the compliant robot script's state register.
 */
enum class ComplianceScriptState : int32_t
{
  // Anything else: servoj, speedj, a cycle with no setpoint, the servo thread
  // not running, or the stock script, which never writes the register.
  TORQUE_INACTIVE = 0,
  // The script ran `direct_torque` this cycle.
  TORQUE_ACTIVE = 1,
  // Torque control ended early because the arm tracked the plan within the
  // profile's early-exit limits; reported until compliance ends.
  TORQUE_EXITED_ON_PLAN = 2,
};

/*!
 * \brief What the compliant robot script reports each cycle, read back over
 * RTDE output registers, plus the TCP force the robot measures.
 */
struct ComplianceScriptStatus
{
  // A ComplianceScriptState value; any other value counts as not compliant.
  int32_t state = 0;
  // The script's lagged plan minus the actual TCP position, along the lagged
  // plan's TCP axes; see ComplianceSummary.msg [m].
  std::array<double, 3> tcp_position_error = { { 0.0, 0.0, 0.0 } };
  // Magnitude of RTDE `actual_TCP_force` [N].
  double measured_tcp_force = 0.0;
};

/*!
 * \brief One instant on two clocks.
 *
 * Compliance windows are timed in `scaled`, so they stay on the motion they
 * were planned for when the robot slows down or pauses. What is reported to
 * the outside is in `wall`.
 */
struct ScheduleTime
{
  ros::Time wall;
  // Advances at the speed scaling times wall time.
  ros::Time scaled;
};

/*!
 * \brief Keeps time as the scaled joint trajectory controller does, whose
 * trajectory advances by the speed scaling times the period each cycle.
 */
class ScaledClock
{
public:
  /*!
   * \brief Advance by one control cycle, with the values that the trajectory
   * controller used in it. The first call starts the scaled clock at `time`.
   */
  void advance(const ros::Time& time, const ros::Duration& period, double speed_scaling);

  /*!
   * \brief The latest control cycle's time.
   */
  const ScheduleTime& now() const
  {
    return now_;
  }

private:
  ScheduleTime now_;
};

/*!
 * \brief A profile's early exit (see ur_extra_msgs/ComplianceProfile); all 0
 * when it has none.
 */
struct ComplianceEarlyExit
{
  // In scaled time, as the windows.
  ros::Duration dt_early_exit;
  double max_joint_speed_error = 0.0;     // [rad/s]
  double max_joint_position_error = 0.0;  // [rad]
};

/*!
 * \brief Holds the compliance schedule: says at each control cycle whether a
 * window is active and with which profile values, and builds one
 * ComplianceSummary per window from the robot script's status.
 *
 * Not thread-safe; the caller serializes access.
 */
class ComplianceScheduler
{
public:
  // The script leaves compliance within a few cycles of the window's end
  // (one RTDE round trip); a summary still compliant this long after its
  // window's end closes with END_NOT_REPORTED. In wall time.
  static constexpr double k_max_end_report_delay = 0.5;  // [s]

  /*!
   * \brief Apply `schedule` from its stamp, as a joint trajectory controller
   * applies a new goal from its start time; a zero stamp means `now`.
   *
   * The stamp is in wall time. It is moved onto the scaled clock here, once,
   * as the trajectory controller does with a goal's start time.
   *
   * Held windows that end by then are kept, one running across it is cut
   * there, later ones are dropped; then the new windows are added. A window
   * cut or dropped at or before `now` has its summary closed as cancelled.
   *
   * The sender validates schedules (window order and timing, value ranges);
   * this only refuses what the driver cannot apply.
   *
   * Same as applySchedule(prepareSchedule(schedule, now), now).
   *
   * \throws std::invalid_argument If a window's profile index is out of range,
   * a window time is outside `ros::Time`'s range, or a profile value is not
   * finite or beyond the packet's range; nothing changes then.
   */
  void setSchedule(const ur_extra_msgs::ComplianceSchedule& schedule, const ScheduleTime& now);

  /*!
   * \brief Clear every window from `now`, as an empty schedule stamped 0
   * received at `now` would.
   */
  void clearSchedule(const ScheduleTime& now);

  /*!
   * \brief Profile values of the window active at `now`, with the spring
   * weight of its fade, or none outside every window.
   *
   * Compliance ends at the end of the last window that follows without a
   * gap; the spring fades over that window's `dt_spring_fade` before it,
   * and the early-exit limits are that window's over its `dt_early_exit`
   * before it, else 0.
   */
  boost::optional<comm::ComplianceParameters> calculateActiveParameters(const ScheduleTime& now) const;

  /*!
   * \brief Record that the driver sent servoj at `now` for lack of planned
   * motion, as the reason if the window active then is never compliant.
   */
  void recordNoPlannedMotion(const ScheduleTime& now);

  /*!
   * \brief Account the script's status at `now` into the open summaries, and
   * drop the windows that ended by then.
   *
   * Call every control cycle, with `now` never decreasing.
   */
  void updateSummaries(const ScheduleTime& now, const ComplianceScriptStatus& status);

  /*!
   * \brief Remove and return the summaries closed so far, oldest first.
   */
  std::vector<ur_extra_msgs::ComplianceSummary> popClosedSummaries();

private:
  // Times are on the scaled clock.
  struct Window
  {
    ros::Time start;
    ros::Time end;
    comm::ComplianceParameters parameters;
    ros::Duration dt_spring_fade;
    ComplianceEarlyExit early_exit;
  };

  // The summary of a window that has not been closed yet.
  struct OpenSummary
  {
    // The window, on the scaled clock.
    ros::Time start;
    ros::Time end;
    ur_extra_msgs::ComplianceSummary message;
  };

  // Set the window's wall times that are still ahead of `now`, assuming full
  // speed from here. Repeated every cycle, so each is right once it is reached.
  static void updateWindowWallTimes(OpenSummary& summary, const ScheduleTime& now);
  // Keep what ends by `cutoff` (scaled), cut what runs across it, drop the rest.
  void cutWindows(const ros::Time& cutoff, const ScheduleTime& now);
  void closeCancelledSummary(OpenSummary& summary, const ScheduleTime& now);
  // Stamp the front open summary and move it to the closed ones.
  void closeFrontSummary(const ScheduleTime& now);

public:
  // A schedule checked and converted by prepareSchedule(), for applySchedule().
  struct PreparedSchedule
  {
    // On the scaled clock.
    ros::Time stamp;
    std::vector<Window> windows;
    std::vector<OpenSummary> summaries;
  };

  /*!
   * \brief The checking and conversion half of setSchedule(), which reads no
   * state, so a caller can run it without holding the lock it takes for
   * applySchedule().
   *
   * \throws std::invalid_argument As setSchedule().
   */
  static PreparedSchedule prepareSchedule(const ur_extra_msgs::ComplianceSchedule& schedule, const ScheduleTime& now);

  /*!
   * \brief The applying half of setSchedule(). `now` may be later than the one
   * `prepared` was made with, by the time the caller waited for its lock.
   */
  void applySchedule(PreparedSchedule prepared, const ScheduleTime& now);

private:
  // Ordered and non-overlapping; those not ended as of the last
  // `updateSummaries`.
  std::vector<Window> windows_;
  // Ordered by window start; the front one receives the script's status.
  std::deque<OpenSummary> open_summaries_;
  std::vector<ur_extra_msgs::ComplianceSummary> closed_summaries_;
};

/*!
 * \brief Whether the robot software runs the compliant robot script, which
 * needs `direct_torque` (PolyScope >= 5.23).
 */
bool isComplianceSupported(const VersionInformation& version);

/*!
 * \brief How loudly a closed summary should be logged.
 */
enum class ComplianceSummarySeverity
{
  NONE,     ///< Normal outcome: compliance ended with the window or on the plan, or the window was cancelled
            ///< before it was compliant.
  WARNING,  ///< Compliance ended early other than on the plan, or never ran for want of planned motion.
  ERROR,    ///< Something is wrong: a planned compliant contact ran stiff (the script never reported torque
            ///< control), or the script still reported it well after the window ended.
};

ComplianceSummarySeverity classifyComplianceSummary(const ur_extra_msgs::ComplianceSummary& summary);

/*!
 * \brief One-line description of a summary's window and outcome, for logs.
 */
std::string describeComplianceSummary(const ur_extra_msgs::ComplianceSummary& summary);

}  // namespace ur_driver

#endif  // UR_DRIVER_ROS_COMPLIANCE_SCHEDULER_H_INCLUDED
