#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <ur_robot_driver/ros/compliance_scheduler.h>

using ur_driver::ComplianceScheduler;
using ur_driver::ComplianceScriptState;
using ur_driver::ComplianceScriptStatus;
using ur_driver::ComplianceSummarySeverity;
using ur_driver::ScaledClock;
using ur_driver::ScheduleTime;
using ur_extra_msgs::ComplianceProfile;
using ur_extra_msgs::ComplianceSchedule;
using ur_extra_msgs::ComplianceSummary;
using ur_extra_msgs::ComplianceWindow;

namespace
{
const ros::Time k_stamp(100.0);

ComplianceProfile makeProfile(double stiffness_z)
{
  ComplianceProfile profile;
  profile.stiffness = { { 20000.0, 20000.0, stiffness_z, 600.0, 600.0, 600.0 } };
  profile.damping = { { 630.0, 630.0, 490.0, 11.0, 11.0, 11.0 } };
  profile.max_force = 250.0;
  return profile;
}

ComplianceWindow makeWindow(double start, double end, uint8_t profile_idx = 0)
{
  ComplianceWindow window;
  window.dt_stamp_to_start = ros::Duration(start);
  window.dt_stamp_to_end = ros::Duration(end);
  window.profile_idx = profile_idx;
  return window;
}

// One window [k_stamp + 1.0, k_stamp + 1.5) with one profile.
ComplianceSchedule makeSchedule()
{
  ComplianceSchedule schedule;
  schedule.header.seq = 7;
  schedule.header.stamp = k_stamp;
  schedule.profiles.push_back(makeProfile(12000.0));
  schedule.windows.push_back(makeWindow(1.0, 1.5));
  return schedule;
}

// At full speed, where both clocks agree.
ScheduleTime at(double seconds_after_stamp)
{
  const ros::Time time = k_stamp + ros::Duration(seconds_after_stamp);
  return ScheduleTime{ time, time };
}

ComplianceScriptStatus makeStatus(ComplianceScriptState state, double tcp_position_error_z = 0.0)
{
  ComplianceScriptStatus status;
  status.state = static_cast<int32_t>(state);
  status.tcp_position_error = { { 0.003, -0.004, tcp_position_error_z } };
  return status;
}

bool isActive(const ComplianceScheduler& scheduler, const ScheduleTime& time)
{
  return scheduler.calculateActiveParameters(time).is_initialized();
}

void expectRejected(const ComplianceSchedule& schedule)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  EXPECT_THROW(scheduler.setSchedule(schedule, at(0.0)), std::invalid_argument);
  // The previous schedule is unchanged.
  EXPECT_TRUE(isActive(scheduler, at(1.2)));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
}

// One control cycle of `runCycles`.
struct Cycle
{
  double wall;             // [s after k_stamp]
  double trajectory_time;  // How far the scaled JTC is into the trajectory [s].
  double spring_weight;    // NaN when not compliant.
};

// Run the control loop for `duration` with the speed scaling that
// `speed_scaling` gives for the wall time after `k_stamp`, and a robot script
// that does as told. `schedule` is received in the first cycle, at `k_stamp`
// minus `dt_receipt_to_stamp`.
std::vector<Cycle> runCycles(ComplianceScheduler& scheduler, const ComplianceSchedule& schedule, double duration,
                             const std::function<double(double)>& speed_scaling, double dt_receipt_to_stamp = 0.0)
{
  const double period = 0.002;
  const double start = -dt_receipt_to_stamp;
  ScaledClock clock;
  clock.advance(at(start).wall, ros::Duration(period), 1.0);
  scheduler.setSchedule(schedule, clock.now());
  double trajectory_time = start;
  ComplianceScriptStatus status = makeStatus(ComplianceScriptState::TORQUE_INACTIVE);
  std::vector<Cycle> cycles;
  for (int i = 1; start + i * period <= duration; ++i)
  {
    const double wall = start + i * period;
    scheduler.updateSummaries(clock.now(), status);
    clock.advance(at(wall).wall, ros::Duration(period), speed_scaling(wall));
    trajectory_time += speed_scaling(wall) * period;
    const auto parameters = scheduler.calculateActiveParameters(clock.now());
    status = makeStatus(parameters ? ComplianceScriptState::TORQUE_ACTIVE : ComplianceScriptState::TORQUE_INACTIVE);
    cycles.push_back({ wall, trajectory_time,
                       parameters ? parameters->spring_weight : std::numeric_limits<double>::quiet_NaN() });
  }
  return cycles;
}

// Compliant exactly while the trajectory is inside `makeSchedule`'s window.
void expectCompliantOnTheMotion(const std::vector<Cycle>& cycles)
{
  const double tolerance = 1e-4;  // [s], far below a cycle
  int compliant_count = 0;
  for (const Cycle& cycle : cycles)
  {
    const bool is_compliant = !std::isnan(cycle.spring_weight);
    compliant_count += is_compliant;
    if (std::abs(cycle.trajectory_time - 1.0) < tolerance || std::abs(cycle.trajectory_time - 1.5) < tolerance)
    {
      continue;
    }
    EXPECT_EQ(is_compliant, 1.0 < cycle.trajectory_time && cycle.trajectory_time < 1.5)
        << "wall " << cycle.wall << " trajectory " << cycle.trajectory_time;
  }
  EXPECT_GT(compliant_count, 0);
}

}  // namespace

TEST(ComplianceScheduler, activeOnlyInsideWindow)
{
  ComplianceScheduler scheduler;
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  scheduler.setSchedule(makeSchedule(), at(0.0));
  EXPECT_FALSE(isActive(scheduler, at(0.999)));
  const boost::optional<ur_driver::comm::ComplianceParameters> parameters =
      scheduler.calculateActiveParameters(at(1.0));
  ASSERT_TRUE(parameters.is_initialized());
  EXPECT_EQ(parameters->stiffness[2], 12000.0);
  EXPECT_EQ(parameters->damping[3], 11.0);
  EXPECT_EQ(parameters->max_force, 250.0);
  EXPECT_EQ(parameters->spring_weight, 1.0);
  EXPECT_TRUE(isActive(scheduler, at(1.499)));
  EXPECT_FALSE(isActive(scheduler, at(1.5)));
}

TEST(ComplianceScheduler, eachWindowUsesItsProfile)
{
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles.push_back(makeProfile(3000.0));
  schedule.windows.push_back(makeWindow(2.0, 2.5, 1));
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.2))->stiffness[2], 12000.0);
  EXPECT_EQ(scheduler.calculateActiveParameters(at(2.2))->stiffness[2], 3000.0);
}

TEST(ComplianceScheduler, emptyScheduleClears)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.setSchedule(ComplianceSchedule(), at(0.0));
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
}

TEST(ComplianceScheduler, rejectsWhatItCannotApply)
{
  ComplianceSchedule missing_profile = makeSchedule();
  missing_profile.windows[0].profile_idx = 1;
  expectRejected(missing_profile);

  // Before time 0.
  ComplianceSchedule time_out_of_range = makeSchedule();
  time_out_of_range.windows[0] = makeWindow(-200.0, 1.0);
  expectRejected(time_out_of_range);

  ComplianceSchedule not_finite = makeSchedule();
  not_finite.profiles[0].stiffness[0] = std::numeric_limits<double>::quiet_NaN();
  expectRejected(not_finite);

  ComplianceSchedule too_large = makeSchedule();
  too_large.profiles[0].damping[1] = 1e8;
  expectRejected(too_large);
}

// The sender validates these; the driver applies them as given and keeps
// running.
TEST(ComplianceScheduler, acceptsWhatTheSenderValidates)
{
  std::vector<ComplianceSchedule> schedules(8, makeSchedule());
  schedules[0].windows[0] = makeWindow(1.0, 1.0);
  schedules[1].windows[0] = makeWindow(1.5, 1.0);
  schedules[2].windows[0] = makeWindow(-0.1, 1.0);
  schedules[3].windows.push_back(makeWindow(1.4, 2.0));
  schedules[4].windows.insert(schedules[4].windows.begin(), makeWindow(2.0, 2.5));
  schedules[5].profiles[0].dt_spring_fade = ros::Duration(-0.1);
  schedules[6].profiles[0].stiffness[2] = -1.0;
  schedules[6].profiles[0].damping[2] = -1.0;
  schedules[7].profiles[0].max_force = -1.0;
  for (size_t i = 0; i < schedules.size(); ++i)
  {
    ComplianceScheduler scheduler;
    EXPECT_NO_THROW(scheduler.setSchedule(schedules[i], at(0.0))) << i;
    for (double t = 0.0; t < 3.0; t += 0.1)
    {
      scheduler.calculateActiveParameters(at(t));
      scheduler.updateSummaries(at(t), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
    }
    EXPECT_FALSE(scheduler.popClosedSummaries().empty()) << i;
  }
}

TEST(ComplianceScheduler, summarizesWindowEnd)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus servoj = makeStatus(ComplianceScriptState::TORQUE_INACTIVE);
  scheduler.updateSummaries(at(0.5), servoj);
  scheduler.updateSummaries(at(1.0), servoj);
  ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::TORQUE_ACTIVE, 0.030);
  compliant.measured_tcp_force = 80.0;
  scheduler.updateSummaries(at(1.002), compliant);
  compliant.tcp_position_error[2] = 0.010;
  compliant.measured_tcp_force = 40.0;
  // The script leaves compliance a few cycles after the window end.
  scheduler.updateSummaries(at(1.55), compliant);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(1.6), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));

  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  const ComplianceSummary& summary = summaries[0];
  EXPECT_EQ(summary.header.stamp, at(1.6).wall);
  EXPECT_EQ(summary.schedule_seq, 7u);
  EXPECT_EQ(summary.t_window_start, at(1.0).wall);
  EXPECT_EQ(summary.t_window_end, at(1.5).wall);
  EXPECT_EQ(summary.profile_idx, 0);
  EXPECT_TRUE(summary.was_compliant);
  EXPECT_EQ(summary.not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NOT_APPLICABLE);
  EXPECT_EQ(summary.t_compliance_start, at(1.002).wall);
  EXPECT_EQ(summary.t_compliance_end, at(1.55).wall);
  EXPECT_EQ(summary.end_reason, ComplianceSummary::END_WINDOW);
  EXPECT_EQ(summary.max_measured_tcp_force, 80.0);
  EXPECT_DOUBLE_EQ(summary.max_tcp_position_error_z, 0.030);
  EXPECT_DOUBLE_EQ(summary.max_tcp_position_error_x, 0.003);
  EXPECT_DOUBLE_EQ(summary.max_tcp_position_error_y, 0.004);
  EXPECT_DOUBLE_EQ(summary.exit_tcp_position_error_z, 0.010);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summary), ComplianceSummarySeverity::NONE);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
}

TEST(ComplianceScheduler, warnsWhenComplianceEndsEarly)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.1), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  scheduler.updateSummaries(at(1.3), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_EARLY);
  EXPECT_EQ(summaries[0].t_compliance_end, at(1.1).wall);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
  EXPECT_NE(ur_driver::describeComplianceSummary(summaries[0]).find("before the window ended"), std::string::npos);
  // The window itself still runs to its end.
  EXPECT_TRUE(isActive(scheduler, at(1.4)));
}

TEST(ComplianceScheduler, errorsWhenScriptNeverReportsCompliant)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus servoj = makeStatus(ComplianceScriptState::TORQUE_INACTIVE);
  scheduler.updateSummaries(at(1.2), servoj);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(1.5), servoj);
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_FALSE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NOT_REPORTED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::ERROR);
}

TEST(ComplianceScheduler, closesWindowNeverCompliantWhenTheNextStarts)
{
  ComplianceScheduler scheduler;
  ComplianceSchedule schedule = makeSchedule();
  schedule.windows.push_back(makeWindow(1.5, 2.0));
  scheduler.setSchedule(schedule, at(0.0));
  const ComplianceScriptStatus inactive = makeStatus(ComplianceScriptState::TORQUE_INACTIVE);
  const ComplianceScriptStatus active = makeStatus(ComplianceScriptState::TORQUE_ACTIVE);
  scheduler.updateSummaries(at(1.0), inactive);
  scheduler.updateSummaries(at(1.4), inactive);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  // The second window starts, and the script's status is now its own.
  scheduler.updateSummaries(at(1.5), active);
  std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_FALSE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NOT_REPORTED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::ERROR);
  scheduler.updateSummaries(at(1.9), active);
  scheduler.updateSummaries(at(2.002), inactive);
  summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_TRUE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].t_compliance_start, at(1.5).wall);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_WINDOW);
}

TEST(ComplianceScheduler, reportsMissingPlannedMotion)
{
  ComplianceScheduler scheduler;
  ComplianceSchedule schedule = makeSchedule();
  schedule.windows.push_back(makeWindow(1.5, 2.0));
  scheduler.setSchedule(schedule, at(0.0));
  const ComplianceScriptStatus servoj = makeStatus(ComplianceScriptState::TORQUE_INACTIVE);
  scheduler.updateSummaries(at(1.2), servoj);
  scheduler.recordNoPlannedMotion(at(1.2));
  // The next window starts, and is not affected by the first one's reason.
  scheduler.updateSummaries(at(1.5), servoj);
  scheduler.updateSummaries(at(2.0), servoj);
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 2u);
  EXPECT_FALSE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NO_PLANNED_MOTION);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
  EXPECT_NE(ur_driver::describeComplianceSummary(summaries[0]).find("no planned motion"), std::string::npos);
  EXPECT_EQ(summaries[1].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NOT_REPORTED);
}

TEST(ComplianceScheduler, reportsMissingPlannedMotionInLastWindow)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.recordNoPlannedMotion(at(1.2));
  scheduler.updateSummaries(at(1.5), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NO_PLANNED_MOTION);
}

TEST(ComplianceScheduler, dropsMissingPlannedMotionOnceCompliant)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.recordNoPlannedMotion(at(1.1));
  scheduler.updateSummaries(at(1.2), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  scheduler.updateSummaries(at(1.5), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_TRUE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NOT_APPLICABLE);
}

TEST(ComplianceScheduler, closesWhenScriptStaysCompliant)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::TORQUE_ACTIVE);
  scheduler.updateSummaries(at(1.1), compliant);
  scheduler.updateSummaries(at(1.99), compliant);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(2.0), compliant);
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_NOT_REPORTED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::ERROR);
}

TEST(ComplianceScheduler, cancelsPendingWindowQuietly)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  ComplianceSchedule replacement = makeSchedule();
  replacement.windows[0] = makeWindow(2.0, 2.5);
  scheduler.setSchedule(replacement, at(0.5));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].header.stamp, at(0.5).wall);
  EXPECT_FALSE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_CANCELLED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::NONE);
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  EXPECT_TRUE(isActive(scheduler, at(2.2)));
}

TEST(ComplianceScheduler, cancelsBegunWindowBeforeScriptReports)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.002), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  scheduler.clearSchedule(at(1.004));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_FALSE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_CANCELLED);
  EXPECT_NE(ur_driver::describeComplianceSummary(summaries[0]).find("before the robot script confirmed"),
            std::string::npos);
}

TEST(ComplianceScheduler, warnsOnCancelMidWindow)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.1), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  scheduler.clearSchedule(at(1.2));
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_TRUE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_CANCELLED);
  EXPECT_EQ(summaries[0].t_compliance_end, at(1.1).wall);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
}

TEST(ComplianceScheduler, keepsEndedWindowOpenAcrossReplacement)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::TORQUE_ACTIVE);
  scheduler.updateSummaries(at(1.1), compliant);
  scheduler.updateSummaries(at(1.52), compliant);
  // A new schedule arrives before the script has left compliance.
  scheduler.clearSchedule(at(1.53));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(1.6), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_WINDOW);
}

TEST(ComplianceScheduler, replacementKeepsOldWindowUntilNewStamp)
{
  // The old trajectory runs until the new one's stamp, like a joint
  // trajectory controller's goal replacement.
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.05), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  ComplianceSchedule replacement;
  replacement.header.stamp = at(1.2).wall;
  replacement.profiles.push_back(makeProfile(3000.0));
  replacement.windows.push_back(makeWindow(0.0, 0.3));
  scheduler.setSchedule(replacement, at(1.1));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.15))->stiffness[2], 12000.0);
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.2))->stiffness[2], 3000.0);
  EXPECT_FALSE(isActive(scheduler, at(1.5)));

  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::TORQUE_ACTIVE);
  scheduler.updateSummaries(at(1.15), compliant);
  scheduler.updateSummaries(at(1.2), compliant);
  const std::vector<ComplianceSummary> old_window = scheduler.popClosedSummaries();
  ASSERT_EQ(old_window.size(), 1u);
  EXPECT_EQ(old_window[0].t_window_end, at(1.2).wall);
  EXPECT_EQ(old_window[0].end_reason, ComplianceSummary::END_WINDOW);
  scheduler.updateSummaries(at(1.52), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  const std::vector<ComplianceSummary> new_window = scheduler.popClosedSummaries();
  ASSERT_EQ(new_window.size(), 1u);
  EXPECT_EQ(new_window[0].t_window_start, at(1.2).wall);
  EXPECT_EQ(new_window[0].t_compliance_start, at(1.2).wall);
  EXPECT_EQ(new_window[0].end_reason, ComplianceSummary::END_WINDOW);
}

TEST(ComplianceScheduler, emptyScheduleClearsFromItsStamp)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.05), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  ComplianceSchedule clear_later;
  clear_later.header.stamp = at(1.3).wall;
  scheduler.setSchedule(clear_later, at(1.1));
  EXPECT_TRUE(isActive(scheduler, at(1.29)));
  EXPECT_FALSE(isActive(scheduler, at(1.3)));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(1.32), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].t_window_end, at(1.3).wall);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_WINDOW);
}

TEST(ComplianceScheduler, emptyScheduleStampedZeroClearsOnReceipt)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.05), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  scheduler.setSchedule(ComplianceSchedule(), at(1.2));
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].header.stamp, at(1.2).wall);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_CANCELLED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
}

TEST(ComplianceScheduler, stampZeroWindowsRunFromReceipt)
{
  ComplianceSchedule unstamped = makeSchedule();
  unstamped.header.stamp = ros::Time();
  ComplianceScheduler scheduler;
  scheduler.setSchedule(unstamped, at(0.5));
  EXPECT_FALSE(isActive(scheduler, at(1.49)));
  EXPECT_TRUE(isActive(scheduler, at(1.5)));
  EXPECT_FALSE(isActive(scheduler, at(2.0)));
}

TEST(ComplianceScheduler, pastStampCancelsRunningWindowAndStartsNewOne)
{
  // A schedule stamped before `time` takes over at once.
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.05), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  ComplianceSchedule late;
  late.header.stamp = at(0.9).wall;
  late.profiles.push_back(makeProfile(3000.0));
  late.windows.push_back(makeWindow(0.0, 0.5));
  scheduler.setSchedule(late, at(1.1));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_CANCELLED);
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.1))->stiffness[2], 3000.0);
}

TEST(ComplianceScheduler, backToBackWindowsSwitchProfileWithoutGap)
{
  // E.g. a grasp window then a lift window with a stiffer profile.
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles.push_back(makeProfile(3000.0));
  schedule.windows.push_back(makeWindow(1.5, 2.0, 1));
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.499))->stiffness[2], 12000.0);
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.5))->stiffness[2], 3000.0);

  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::TORQUE_ACTIVE);
  scheduler.updateSummaries(at(1.4), compliant);
  scheduler.updateSummaries(at(1.5), compliant);
  const std::vector<ComplianceSummary> first = scheduler.popClosedSummaries();
  ASSERT_EQ(first.size(), 1u);
  EXPECT_EQ(first[0].t_window_end, at(1.5).wall);
  EXPECT_EQ(first[0].end_reason, ComplianceSummary::END_WINDOW);
  scheduler.updateSummaries(at(2.1), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  const std::vector<ComplianceSummary> second = scheduler.popClosedSummaries();
  ASSERT_EQ(second.size(), 1u);
  EXPECT_EQ(second[0].profile_idx, 1);
  EXPECT_EQ(second[0].t_compliance_start, at(1.5).wall);
  EXPECT_EQ(second[0].end_reason, ComplianceSummary::END_WINDOW);
}

TEST(ComplianceScheduler, springFadesOverLastFadeDuration)
{
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].dt_spring_fade = ros::Duration(0.1);
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  EXPECT_DOUBLE_EQ(scheduler.calculateActiveParameters(at(1.0))->spring_weight, 1.0);
  EXPECT_DOUBLE_EQ(scheduler.calculateActiveParameters(at(1.4))->spring_weight, 1.0);
  EXPECT_NEAR(scheduler.calculateActiveParameters(at(1.45))->spring_weight, 0.5, 1e-9);
  EXPECT_NEAR(scheduler.calculateActiveParameters(at(1.49))->spring_weight, 0.1, 1e-9);
}

TEST(ComplianceScheduler, springFadesOnlyBeforeComplianceEnds)
{
  // Back-to-back windows: no fade at the seam, only before the last end.
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].dt_spring_fade = ros::Duration(0.1);
  schedule.profiles.push_back(makeProfile(3000.0));
  schedule.profiles[1].dt_spring_fade = ros::Duration(0.2);
  schedule.windows.push_back(makeWindow(1.5, 1.6, 1));
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  EXPECT_DOUBLE_EQ(scheduler.calculateActiveParameters(at(1.3))->spring_weight, 1.0);
  // The last window's fade reaches back into the first one.
  const boost::optional<ur_driver::comm::ComplianceParameters> first =
      scheduler.calculateActiveParameters(at(1.45));
  EXPECT_EQ(first->stiffness[2], 12000.0);
  EXPECT_NEAR(first->spring_weight, 0.75, 1e-9);
  EXPECT_NEAR(scheduler.calculateActiveParameters(at(1.55))->spring_weight, 0.25, 1e-9);
}

TEST(ComplianceScheduler, cutDuringSpringFadeRestartsItFromTheCut)
{
  // Window [1.0, 1.5] s fading over its last 0.2 s.
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].dt_spring_fade = ros::Duration(0.2);
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  EXPECT_NEAR(scheduler.calculateActiveParameters(at(1.4))->spring_weight, 0.5, 1e-9);
  // An empty schedule stamped 1.45 s cuts the window there: the fade
  // continues toward the cut, a step down from 0.5.
  ComplianceSchedule cut;
  cut.header.stamp = at(1.45).wall;
  scheduler.setSchedule(cut, at(1.4));
  EXPECT_NEAR(scheduler.calculateActiveParameters(at(1.4))->spring_weight, 0.25, 1e-9);
  EXPECT_NEAR(scheduler.calculateActiveParameters(at(1.44))->spring_weight, 0.05, 1e-9);
  EXPECT_FALSE(isActive(scheduler, at(1.45)));
}

TEST(ComplianceScheduler, clearDuringSpringFadeEndsComplianceAtOnce)
{
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].dt_spring_fade = ros::Duration(0.2);
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  EXPECT_NEAR(scheduler.calculateActiveParameters(at(1.4))->spring_weight, 0.5, 1e-9);
  // A cancel or abort: no fade, compliance ends this cycle (see the TODO in
  // clearSchedule).
  scheduler.clearSchedule(at(1.4));
  EXPECT_FALSE(isActive(scheduler, at(1.4)));
}

TEST(ComplianceScheduler, dropsEndedWindows)
{
  ComplianceScheduler scheduler;
  const ComplianceScriptStatus servoj = makeStatus(ComplianceScriptState::TORQUE_INACTIVE);
  const int schedule_count = 1000;
  for (int i = 0; i < schedule_count; ++i)
  {
    ComplianceSchedule schedule = makeSchedule();
    schedule.header.stamp = at(2.0 * i).wall;
    scheduler.setSchedule(schedule, at(2.0 * i));
    scheduler.updateSummaries(at(2.0 * i + 1.2), servoj);
    EXPECT_TRUE(isActive(scheduler, at(2.0 * i + 1.2))) << i;
    scheduler.updateSummaries(at(2.0 * i + 1.5), servoj);
    ASSERT_EQ(scheduler.popClosedSummaries().size(), 1u) << i;
  }
  // A window still held would be active at a time inside it.
  for (int i = 0; i < schedule_count; ++i)
  {
    EXPECT_FALSE(isActive(scheduler, at(2.0 * i + 1.2))) << i;
  }
}

TEST(ComplianceScheduler, dropsOnlyTheEndedWindowOfASchedule)
{
  ComplianceScheduler scheduler;
  ComplianceSchedule schedule = makeSchedule();
  schedule.windows.push_back(makeWindow(1.5, 2.0));
  scheduler.setSchedule(schedule, at(0.0));
  scheduler.updateSummaries(at(1.5), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  EXPECT_TRUE(isActive(scheduler, at(1.5)));
  EXPECT_TRUE(isActive(scheduler, at(1.9)));
}

TEST(ComplianceScheduler, describesTimesRelativeToTheWindowStart)
{
  ComplianceSummary summary;
  summary.t_window_start = ros::Time(1765432100.123);
  summary.t_window_end = ros::Time(1765432100.623);
  summary.was_compliant = true;
  summary.t_compliance_start = ros::Time(1765432100.125);
  summary.t_compliance_end = ros::Time(1765432100.580);
  summary.end_reason = ComplianceSummary::END_WINDOW;
  const std::string description = ur_driver::describeComplianceSummary(summary);
  EXPECT_EQ(description.rfind("Compliance window at 1765432100.123 s, 0.500 s long (profile 0): "
                              "compliant from +0.002 s to +0.457 s, ended: ",
                              0),
            0u)
      << description;
}

TEST(ComplianceScheduler, preparesWithoutChangingAnything)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  ComplianceSchedule bad = makeSchedule();
  bad.windows[0].profile_idx = 1;
  EXPECT_THROW(ComplianceScheduler::prepareSchedule(bad, at(1.1)), std::invalid_argument);
  // Prepared but not applied.
  ComplianceSchedule empty = makeSchedule();
  empty.header.stamp = at(1.1).wall;
  empty.windows.clear();
  ComplianceScheduler::PreparedSchedule prepared = ComplianceScheduler::prepareSchedule(empty, at(1.1));
  EXPECT_TRUE(isActive(scheduler, at(1.2)));
  EXPECT_TRUE(isActive(scheduler, at(1.05)));
  // Applied a cycle later, as after waiting for the lock: the stamp (1.1) is
  // where it was prepared, so the running window is cut there.
  scheduler.applySchedule(std::move(prepared), at(1.102));
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  EXPECT_TRUE(isActive(scheduler, at(1.05)));
}

TEST(ComplianceSupport, startsAtPolyScope5_23)
{
  const auto version = [](uint32_t major, uint32_t minor) {
    ur_driver::VersionInformation version;
    version.major = major;
    version.minor = minor;
    return version;
  };
  EXPECT_FALSE(ur_driver::isComplianceSupported(version(5, 22)));
  EXPECT_FALSE(ur_driver::isComplianceSupported(version(3, 15)));
  EXPECT_TRUE(ur_driver::isComplianceSupported(version(5, 23)));
  EXPECT_TRUE(ur_driver::isComplianceSupported(version(5, 25)));
  EXPECT_TRUE(ur_driver::isComplianceSupported(version(6, 0)));
}

TEST(ScaledClock, advancesAtTheSpeedScaling)
{
  ScaledClock clock;
  clock.advance(at(0.0).wall, ros::Duration(0.5), 0.3);
  EXPECT_EQ(clock.now().wall, at(0.0).wall);
  EXPECT_EQ(clock.now().scaled, at(0.0).wall);
  clock.advance(at(1.0).wall, ros::Duration(1.0), 1.0);
  EXPECT_EQ(clock.now().scaled, at(1.0).wall);
  clock.advance(at(2.0).wall, ros::Duration(1.0), 0.5);
  EXPECT_EQ(clock.now().scaled, at(1.5).wall);
  clock.advance(at(3.0).wall, ros::Duration(1.0), 0.0);
  EXPECT_EQ(clock.now().wall, at(3.0).wall);
  EXPECT_EQ(clock.now().scaled, at(1.5).wall);
}

TEST(ComplianceScheduler, staysOnTheMotionAtFullSpeed)
{
  ComplianceScheduler scheduler;
  expectCompliantOnTheMotion(runCycles(scheduler, makeSchedule(), 2.0, [](double) { return 1.0; }));
}

TEST(ComplianceScheduler, staysOnTheMotionAtHalfSpeed)
{
  ComplianceScheduler scheduler;
  expectCompliantOnTheMotion(runCycles(scheduler, makeSchedule(), 4.0, [](double) { return 0.5; }));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_WINDOW);
  // Reported in wall time.
  EXPECT_NEAR(summaries[0].t_window_start.toSec(), at(2.0).wall.toSec(), 0.005);
  EXPECT_NEAR(summaries[0].t_window_end.toSec(), at(3.0).wall.toSec(), 0.005);
  EXPECT_NEAR(summaries[0].t_compliance_start.toSec(), at(2.0).wall.toSec(), 0.005);
  EXPECT_NEAR(summaries[0].t_compliance_end.toSec(), at(3.0).wall.toSec(), 0.005);
}

TEST(ComplianceScheduler, waitsThroughAPauseBeforeTheWindow)
{
  ComplianceScheduler scheduler;
  expectCompliantOnTheMotion(
      runCycles(scheduler, makeSchedule(), 7.0, [](double wall) { return 0.8 < wall && wall < 5.8 ? 0.0 : 1.0; }));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_TRUE(summaries[0].was_compliant);
  EXPECT_NEAR(summaries[0].t_window_start.toSec(), at(6.0).wall.toSec(), 0.005);
}

TEST(ComplianceScheduler, resumesTheWindowAfterAPauseInIt)
{
  ComplianceScheduler scheduler;
  expectCompliantOnTheMotion(
      runCycles(scheduler, makeSchedule(), 7.0, [](double wall) { return 1.2 < wall && wall < 6.2 ? 0.0 : 1.0; }));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  // Not END_NOT_REPORTED, though compliant for longer than scheduled.
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_WINDOW);
  EXPECT_NEAR(summaries[0].t_window_start.toSec(), at(1.0).wall.toSec(), 0.005);
  EXPECT_NEAR(summaries[0].t_window_end.toSec(), at(6.5).wall.toSec(), 0.005);
}

TEST(ComplianceScheduler, staysOnTheMotionWhenSpeedChangesBeforeTheStamp)
{
  ComplianceScheduler scheduler;
  expectCompliantOnTheMotion(runCycles(
      scheduler, makeSchedule(), 4.0, [](double wall) { return wall < -0.2 ? 0.4 : (wall < 1.1 ? 1.0 : 0.6); }, 0.8));
}

TEST(ComplianceScheduler, springFadeStretchesAtHalfSpeed)
{
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].dt_spring_fade = ros::Duration(0.1);
  ComplianceScheduler scheduler;
  for (const Cycle& cycle : runCycles(scheduler, schedule, 4.0, [](double) { return 0.5; }))
  {
    if (!std::isnan(cycle.spring_weight))
    {
      EXPECT_NEAR(cycle.spring_weight, std::min(1.0, (1.5 - cycle.trajectory_time) / 0.1), 1e-3) << cycle.wall;
    }
  }
}

TEST(ComplianceScheduler, waitsForTheEndReportInWallTime)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::TORQUE_ACTIVE);
  scheduler.updateSummaries(at(1.5), compliant);
  // Paused right after the window, with the script's state stuck.
  scheduler.updateSummaries(ScheduleTime{ at(1.99).wall, at(1.5).scaled }, compliant);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(ScheduleTime{ at(2.0).wall, at(1.5).scaled }, compliant);
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_NOT_REPORTED);
}

TEST(ComplianceScheduler, acceptsStampFarInThePast)
{
  ComplianceScheduler scheduler;
  ComplianceSchedule schedule = makeSchedule();
  schedule.header.stamp = ros::Time(1.0);
  // Long paused, so the stamp falls before zero on the scaled clock.
  scheduler.setSchedule(schedule, ScheduleTime{ at(0.0).wall, at(-50.0).scaled });
  EXPECT_FALSE(isActive(scheduler, at(0.0)));
}

TEST(ComplianceScheduler, sendsEarlyExitLimitsOverLastExitDuration)
{
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].dt_early_exit = ros::Duration(0.2);
  schedule.profiles[0].early_exit_max_joint_speed_error = 0.5;
  schedule.profiles[0].early_exit_max_joint_position_error = 0.1;
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  const boost::optional<ur_driver::comm::ComplianceParameters> before = scheduler.calculateActiveParameters(at(1.25));
  EXPECT_EQ(before->early_exit_max_joint_speed_error, 0.0);
  EXPECT_EQ(before->early_exit_max_joint_position_error, 0.0);
  const boost::optional<ur_driver::comm::ComplianceParameters> during = scheduler.calculateActiveParameters(at(1.35));
  EXPECT_EQ(during->early_exit_max_joint_speed_error, 0.5);
  EXPECT_EQ(during->early_exit_max_joint_position_error, 0.1);
  // Unlike the spring, nothing fades.
  EXPECT_EQ(during->spring_weight, 1.0);
}

TEST(ComplianceScheduler, sendsNoEarlyExitLimitsWithoutEarlyExit)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const boost::optional<ur_driver::comm::ComplianceParameters> parameters =
      scheduler.calculateActiveParameters(at(1.499));
  EXPECT_EQ(parameters->early_exit_max_joint_speed_error, 0.0);
  EXPECT_EQ(parameters->early_exit_max_joint_position_error, 0.0);
}

TEST(ComplianceScheduler, earlyExitIsOfTheLastBackToBackWindow)
{
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].dt_early_exit = ros::Duration(0.1);
  schedule.profiles[0].early_exit_max_joint_speed_error = 0.5;
  schedule.profiles[0].early_exit_max_joint_position_error = 0.1;
  schedule.profiles.push_back(makeProfile(3000.0));
  schedule.windows.push_back(makeWindow(1.5, 1.6, 1));
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  // The last window has no early exit, so neither does the seam.
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.45))->early_exit_max_joint_speed_error, 0.0);
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.55))->early_exit_max_joint_speed_error, 0.0);
}

TEST(ComplianceScheduler, rejectsEarlyExitLimitsItCannotSend)
{
  ComplianceSchedule not_finite = makeSchedule();
  not_finite.profiles[0].dt_early_exit = ros::Duration(0.2);
  not_finite.profiles[0].early_exit_max_joint_speed_error = std::numeric_limits<double>::quiet_NaN();
  not_finite.profiles[0].early_exit_max_joint_position_error = 0.1;
  expectRejected(not_finite);

  // Beyond +-21 thousand at the early-exit resolution.
  ComplianceSchedule too_large = makeSchedule();
  too_large.profiles[0].dt_early_exit = ros::Duration(0.2);
  too_large.profiles[0].early_exit_max_joint_speed_error = 0.5;
  too_large.profiles[0].early_exit_max_joint_position_error = 1e5;
  expectRejected(too_large);
}

// The sender validates these; the driver applies them as given.
TEST(ComplianceScheduler, acceptsPartialEarlyExit)
{
  ComplianceSchedule no_duration = makeSchedule();
  no_duration.profiles[0].early_exit_max_joint_speed_error = 0.5;
  no_duration.profiles[0].early_exit_max_joint_position_error = 0.1;
  ComplianceScheduler scheduler;
  EXPECT_NO_THROW(scheduler.setSchedule(no_duration, at(0.0)));
  // No duration: the limits are never sent.
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.499))->early_exit_max_joint_speed_error, 0.0);

  ComplianceSchedule negative_limit = makeSchedule();
  negative_limit.profiles[0].dt_early_exit = ros::Duration(0.2);
  negative_limit.profiles[0].early_exit_max_joint_speed_error = -0.5;
  EXPECT_NO_THROW(scheduler.setSchedule(negative_limit, at(0.0)));
}

TEST(ComplianceScheduler, summarizesEarlyExitOnPlan)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.1), makeStatus(ComplianceScriptState::TORQUE_ACTIVE));
  scheduler.updateSummaries(at(1.3), makeStatus(ComplianceScriptState::TORQUE_EXITED_ON_PLAN));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_ON_PLAN);
  EXPECT_EQ(summaries[0].t_compliance_end, at(1.1).wall);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::NONE);
  EXPECT_NE(ur_driver::describeComplianceSummary(summaries[0]).find("early-exit limits"), std::string::npos);
  // The window still runs to its end, and later reports change nothing.
  EXPECT_TRUE(isActive(scheduler, at(1.4)));
  scheduler.updateSummaries(at(1.4), makeStatus(ComplianceScriptState::TORQUE_EXITED_ON_PLAN));
  scheduler.updateSummaries(at(1.5), makeStatus(ComplianceScriptState::TORQUE_INACTIVE));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
}

TEST(ComplianceScheduler, peakForceCountsBeforeCompliance)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  ComplianceScriptStatus servoj = makeStatus(ComplianceScriptState::TORQUE_INACTIVE);
  servoj.measured_tcp_force = 300.0;
  // Before the window: not counted.
  scheduler.updateSummaries(at(0.9), servoj);
  servoj.measured_tcp_force = 120.0;
  scheduler.updateSummaries(at(1.1), servoj);
  scheduler.updateSummaries(at(1.5), servoj);
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].max_measured_tcp_force, 120.0);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
