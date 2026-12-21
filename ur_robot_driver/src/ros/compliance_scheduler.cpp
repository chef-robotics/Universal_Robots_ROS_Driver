#include "ur_robot_driver/ros/compliance_scheduler.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace ur_driver
{
using ur_extra_msgs::ComplianceSchedule;
using ur_extra_msgs::ComplianceSummary;

namespace
{
// The sender validates schedules; the driver only refuses values the packet
// cannot carry.
void requireRepresentableProfileValue(double value, const char* name, size_t profile_idx,
                                      int32_t multiplier = comm::k_compliance_multiplier)
{
  if (!comm::isComplianceValueRepresentable(value, multiplier))
  {
    std::ostringstream message;
    message << "profile " << profile_idx << " " << name << " " << value << " is not finite or too large";
    throw std::invalid_argument(message.str());
  }
}

comm::ComplianceParameters parametersFromProfile(const ur_extra_msgs::ComplianceProfile& profile, size_t profile_idx)
{
  comm::ComplianceParameters parameters;
  for (size_t i = 0; i < parameters.stiffness.size(); ++i)
  {
    requireRepresentableProfileValue(profile.stiffness[i], "stiffness", profile_idx);
    requireRepresentableProfileValue(profile.damping[i], "damping", profile_idx);
    parameters.stiffness[i] = profile.stiffness[i];
    parameters.damping[i] = profile.damping[i];
  }
  requireRepresentableProfileValue(profile.max_force, "max_force", profile_idx);
  parameters.max_force = profile.max_force;
  return parameters;
}

// `ros::Time` throws std::runtime_error outside [0, 2^32) s.
ros::Time calculateWindowTime(const ros::Time& stamp, const ros::Duration& dt_stamp_to_time, const std::string& where)
{
  const double time = stamp.toSec() + dt_stamp_to_time.toSec();
  if (time < 0.0 || time >= 4294967296.0)
  {
    throw std::invalid_argument(where + ": time out of range");
  }
  return stamp + dt_stamp_to_time;
}

ComplianceEarlyExit earlyExitFromProfile(const ur_extra_msgs::ComplianceProfile& profile, size_t profile_idx)
{
  ComplianceEarlyExit early_exit;
  early_exit.dt_early_exit = profile.dt_early_exit;
  early_exit.max_joint_speed_error = profile.early_exit_max_joint_speed_error;
  early_exit.max_joint_position_error = profile.early_exit_max_joint_position_error;
  requireRepresentableProfileValue(early_exit.max_joint_speed_error, "early_exit_max_joint_speed_error", profile_idx,
                                   comm::k_compliance_early_exit_multiplier);
  requireRepresentableProfileValue(early_exit.max_joint_position_error, "early_exit_max_joint_position_error",
                                   profile_idx, comm::k_compliance_early_exit_multiplier);
  return early_exit;
}

const char* describeEndReason(uint8_t end_reason)
{
  switch (end_reason)
  {
    case ComplianceSummary::END_WINDOW:
      return "window ended";
    case ComplianceSummary::END_CANCELLED:
      return "cancelled";
    case ComplianceSummary::END_EARLY:
      return "robot script stopped being compliant before the window ended";
    case ComplianceSummary::END_NOT_REPORTED:
      return "robot script did not report the end";
    case ComplianceSummary::END_ON_PLAN:
      return "exited to servoj within the profile's early-exit limits";
    default:
      return "unknown end reason";
  }
}

const char* describeNotCompliantReason(uint8_t not_compliant_reason)
{
  switch (not_compliant_reason)
  {
    case ComplianceSummary::NOT_COMPLIANT_CANCELLED:
      return "cancelled before the robot script confirmed it was compliant";
    case ComplianceSummary::NOT_COMPLIANT_NOT_REPORTED:
      return "robot script did not report compliant";
    case ComplianceSummary::NOT_COMPLIANT_NO_PLANNED_MOTION:
      return "the arm controller wrote no planned motion, so the driver sent servoj";
    default:
      return "unknown reason";
  }
}

// For a window that passed without compliance: the reason recorded during it,
// otherwise that the script did not report compliant.
uint8_t calculatePassedWindowReason(const ComplianceSummary& summary)
{
  return summary.not_compliant_reason == ComplianceSummary::NOT_COMPLIANT_NO_PLANNED_MOTION ?
             ComplianceSummary::NOT_COMPLIANT_NO_PLANNED_MOTION :
             ComplianceSummary::NOT_COMPLIANT_NOT_REPORTED;
}

// A schedule's wall-time stamp on the scaled clock; 0 means `now`, as for
// trajectory goals.
ros::Time calculateScaledStamp(const ros::Time& stamp, const ScheduleTime& now)
{
  if (stamp.isZero())
  {
    return now.scaled;
  }
  const double scaled_stamp = now.scaled.toSec() + (stamp - now.wall).toSec();
  // `ros::Time` throws on negative times.
  return scaled_stamp < 0.0 ? ros::Time() : now.scaled + (stamp - now.wall);
}

}  // namespace

void ScaledClock::advance(const ros::Time& time, const ros::Duration& period, double speed_scaling)
{
  now_.scaled = now_.wall.isZero() ? time : now_.scaled + ros::Duration(speed_scaling * period.toSec());
  now_.wall = time;
}

void ComplianceScheduler::setSchedule(const ComplianceSchedule& schedule, const ScheduleTime& now)
{
  applySchedule(prepareSchedule(schedule, now), now);
}

ComplianceScheduler::PreparedSchedule ComplianceScheduler::prepareSchedule(const ComplianceSchedule& schedule,
                                                                           const ScheduleTime& now)
{
  PreparedSchedule prepared;
  std::vector<comm::ComplianceParameters> profiles;
  std::vector<ComplianceEarlyExit> early_exits;
  for (size_t i = 0; i < schedule.profiles.size(); ++i)
  {
    profiles.push_back(parametersFromProfile(schedule.profiles[i], i));
    early_exits.push_back(earlyExitFromProfile(schedule.profiles[i], i));
  }
  prepared.stamp = calculateScaledStamp(schedule.header.stamp, now);
  for (size_t i = 0; i < schedule.windows.size(); ++i)
  {
    const ur_extra_msgs::ComplianceWindow& window = schedule.windows[i];
    std::ostringstream where;
    where << "window " << i << " [" << window.dt_stamp_to_start << ", " << window.dt_stamp_to_end << "] s";
    if (window.profile_idx >= profiles.size())
    {
      throw std::invalid_argument(where.str() + ": profile_idx " + std::to_string(window.profile_idx) + " of " +
                                  std::to_string(profiles.size()));
    }
    const Window prepared_window{ calculateWindowTime(prepared.stamp, window.dt_stamp_to_start, where.str()),
                                  calculateWindowTime(prepared.stamp, window.dt_stamp_to_end, where.str()),
                                  profiles.at(window.profile_idx),
                                  schedule.profiles.at(window.profile_idx).dt_spring_fade,
                                  early_exits.at(window.profile_idx) };
    prepared.windows.push_back(prepared_window);
    OpenSummary summary;
    summary.start = prepared_window.start;
    summary.end = prepared_window.end;
    summary.message.schedule_seq = schedule.header.seq;
    summary.message.profile_idx = window.profile_idx;
    // Holds for windows already past too, which no later update changes.
    summary.message.t_window_start = now.wall + (summary.start - now.scaled);
    summary.message.t_window_end = now.wall + (summary.end - now.scaled);
    prepared.summaries.push_back(summary);
  }
  return prepared;
}

void ComplianceScheduler::applySchedule(PreparedSchedule prepared, const ScheduleTime& now)
{
  cutWindows(prepared.stamp, now);
  windows_.insert(windows_.end(), prepared.windows.begin(), prepared.windows.end());
  open_summaries_.insert(open_summaries_.end(), prepared.summaries.begin(), prepared.summaries.end());
}

void ComplianceScheduler::clearSchedule(const ScheduleTime& now)
{
  // TODO(sharanya): A cancel or abort mid-window ends compliance here at full
  // spring force, with no fade; decide how windows should end when a
  // trajectory is cancelled.
  cutWindows(now.scaled, now);
}

boost::optional<comm::ComplianceParameters>
ComplianceScheduler::calculateActiveParameters(const ScheduleTime& now) const
{
  for (size_t i = 0; i < windows_.size(); ++i)
  {
    if (!(windows_[i].start <= now.scaled && now.scaled < windows_[i].end))
    {
      continue;
    }
    size_t last_idx = i;
    while (last_idx + 1 < windows_.size() && windows_[last_idx + 1].start == windows_[last_idx].end)
    {
      ++last_idx;
    }
    comm::ComplianceParameters parameters = windows_[i].parameters;
    const ros::Duration dt_until_end = windows_[last_idx].end - now.scaled;
    const ros::Duration& dt_spring_fade = windows_[last_idx].dt_spring_fade;
    if (!dt_spring_fade.isZero())
    {
      parameters.spring_weight = std::min(1.0, dt_until_end.toSec() / dt_spring_fade.toSec());
    }
    const ComplianceEarlyExit& early_exit = windows_[last_idx].early_exit;
    if (dt_until_end <= early_exit.dt_early_exit)
    {
      parameters.early_exit_max_joint_speed_error = early_exit.max_joint_speed_error;
      parameters.early_exit_max_joint_position_error = early_exit.max_joint_position_error;
    }
    return parameters;
  }
  return boost::none;
}

void ComplianceScheduler::recordNoPlannedMotion(const ScheduleTime& now)
{
  for (OpenSummary& summary : open_summaries_)
  {
    if (summary.start <= now.scaled && now.scaled < summary.end && !summary.message.was_compliant)
    {
      summary.message.not_compliant_reason = ComplianceSummary::NOT_COMPLIANT_NO_PLANNED_MOTION;
    }
  }
}

void ComplianceScheduler::updateSummaries(const ScheduleTime& now, const ComplianceScriptStatus& status)
{
  // Ended windows are never active again; without this the list, scanned every
  // control cycle, would grow with every schedule.
  windows_.erase(std::remove_if(windows_.begin(), windows_.end(),
                                [&now](const Window& window) { return window.end <= now.scaled; }),
                 windows_.end());
  for (OpenSummary& summary : open_summaries_)
  {
    updateWindowWallTimes(summary, now);
  }

  // Once the next window starts, the script's status belongs to it.
  while (open_summaries_.size() >= 2 && now.scaled >= open_summaries_[1].start)
  {
    ComplianceSummary& superseded = open_summaries_.front().message;
    if (superseded.was_compliant)
    {
      superseded.end_reason = ComplianceSummary::END_WINDOW;
    }
    else
    {
      superseded.not_compliant_reason = calculatePassedWindowReason(superseded);
    }
    closeFrontSummary(now);
  }
  if (open_summaries_.empty() || now.scaled < open_summaries_.front().start)
  {
    return;
  }
  const bool has_window_ended = now.scaled >= open_summaries_.front().end;
  ComplianceSummary& summary = open_summaries_.front().message;
  summary.max_measured_tcp_force = std::max(summary.max_measured_tcp_force, status.measured_tcp_force);

  if (status.state == static_cast<int32_t>(ComplianceScriptState::TORQUE_ACTIVE))
  {
    if (!summary.was_compliant)
    {
      summary.was_compliant = true;
      summary.not_compliant_reason = ComplianceSummary::NOT_COMPLIANT_NOT_APPLICABLE;
      summary.t_compliance_start = now.wall;
    }
    summary.t_compliance_end = now.wall;
    summary.max_tcp_position_error_x =
        std::max(summary.max_tcp_position_error_x, std::abs(status.tcp_position_error[0]));
    summary.max_tcp_position_error_y =
        std::max(summary.max_tcp_position_error_y, std::abs(status.tcp_position_error[1]));
    summary.max_tcp_position_error_z = std::max(summary.max_tcp_position_error_z, status.tcp_position_error[2]);
    summary.exit_tcp_position_error_z = status.tcp_position_error[2];
    if (has_window_ended && now.wall >= summary.t_window_end + ros::Duration(k_max_end_report_delay))
    {
      summary.end_reason = ComplianceSummary::END_NOT_REPORTED;
      closeFrontSummary(now);
    }
    return;
  }
  if (summary.was_compliant)
  {
    // The script ends compliance before the window does only by an early
    // exit.
    if (status.state == static_cast<int32_t>(ComplianceScriptState::TORQUE_EXITED_ON_PLAN))
    {
      summary.end_reason = ComplianceSummary::END_ON_PLAN;
    }
    else
    {
      summary.end_reason = has_window_ended ? ComplianceSummary::END_WINDOW : ComplianceSummary::END_EARLY;
    }
    closeFrontSummary(now);
    return;
  }
  if (has_window_ended)
  {
    summary.not_compliant_reason = calculatePassedWindowReason(summary);
    closeFrontSummary(now);
  }
}

std::vector<ComplianceSummary> ComplianceScheduler::popClosedSummaries()
{
  std::vector<ComplianceSummary> closed;
  closed.swap(closed_summaries_);
  return closed;
}

void ComplianceScheduler::updateWindowWallTimes(OpenSummary& summary, const ScheduleTime& now)
{
  if (now.scaled < summary.start)
  {
    summary.message.t_window_start = now.wall + (summary.start - now.scaled);
  }
  if (now.scaled < summary.end)
  {
    summary.message.t_window_end = now.wall + (summary.end - now.scaled);
  }
}

void ComplianceScheduler::cutWindows(const ros::Time& cutoff, const ScheduleTime& now)
{
  std::vector<Window> kept_windows;
  for (Window window : windows_)
  {
    if (window.start >= cutoff)
    {
      continue;
    }
    window.end = std::min(window.end, cutoff);
    kept_windows.push_back(window);
  }
  windows_.swap(kept_windows);

  // A window cut to end later still ends normally then; one cut at or
  // before `now` (or dropped) is cancelled now.
  std::deque<OpenSummary> kept_summaries;
  for (OpenSummary& summary : open_summaries_)
  {
    if (summary.end <= cutoff)
    {
      kept_summaries.push_back(summary);
    }
    else if (summary.start < cutoff && cutoff > now.scaled)
    {
      summary.end = cutoff;
      updateWindowWallTimes(summary, now);
      kept_summaries.push_back(summary);
    }
    else
    {
      closeCancelledSummary(summary, now);
    }
  }
  open_summaries_.swap(kept_summaries);
}

void ComplianceScheduler::closeCancelledSummary(OpenSummary& summary, const ScheduleTime& now)
{
  if (summary.message.was_compliant)
  {
    summary.message.end_reason = ComplianceSummary::END_CANCELLED;
  }
  else
  {
    summary.message.not_compliant_reason = ComplianceSummary::NOT_COMPLIANT_CANCELLED;
  }
  summary.message.header.stamp = now.wall;
  closed_summaries_.push_back(summary.message);
}

void ComplianceScheduler::closeFrontSummary(const ScheduleTime& now)
{
  open_summaries_.front().message.header.stamp = now.wall;
  closed_summaries_.push_back(open_summaries_.front().message);
  open_summaries_.pop_front();
}

bool isComplianceSupported(const VersionInformation& version)
{
  return version.major > 5 || (version.major == 5 && version.minor >= 23);
}

ComplianceSummarySeverity classifyComplianceSummary(const ComplianceSummary& summary)
{
  if (!summary.was_compliant)
  {
    switch (summary.not_compliant_reason)
    {
      case ComplianceSummary::NOT_COMPLIANT_CANCELLED:
        return ComplianceSummarySeverity::NONE;
      case ComplianceSummary::NOT_COMPLIANT_NOT_REPORTED:
        return ComplianceSummarySeverity::ERROR;
      default:
        // No planned motion also logs its own throttled error.
        return ComplianceSummarySeverity::WARNING;
    }
  }
  switch (summary.end_reason)
  {
    case ComplianceSummary::END_WINDOW:
    case ComplianceSummary::END_ON_PLAN:
      return ComplianceSummarySeverity::NONE;
    case ComplianceSummary::END_NOT_REPORTED:
      return ComplianceSummarySeverity::ERROR;
    default:
      return ComplianceSummarySeverity::WARNING;
  }
}

std::string describeComplianceSummary(const ComplianceSummary& summary)
{
  std::ostringstream description;
  // One absolute time, to match against other logs; the rest relative to it.
  description << std::fixed << std::setprecision(3) << "Compliance window at " << summary.t_window_start.toSec()
              << " s, " << (summary.t_window_end - summary.t_window_start).toSec() << " s long (profile "
              << static_cast<int>(summary.profile_idx) << "): ";
  if (!summary.was_compliant)
  {
    description << "never ran: " << describeNotCompliantReason(summary.not_compliant_reason);
    return description.str();
  }
  description << std::showpos << "compliant from " << (summary.t_compliance_start - summary.t_window_start).toSec()
              << " s to " << (summary.t_compliance_end - summary.t_window_start).toSec() << std::noshowpos
              << " s, ended: " << describeEndReason(summary.end_reason);
  return description.str();
}

}  // namespace ur_driver
