#include <endian.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include <ur_robot_driver/comm/reverse_interface.h>
#include <ur_robot_driver/ros/compliance_scheduler.h>

using ur_driver::ComplianceScheduler;
using ur_driver::ComplianceScriptState;
using ur_driver::ComplianceScriptStatus;
using ur_driver::ComplianceSummarySeverity;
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

ComplianceWindow makeWindow(double begin, double end, uint8_t profile = 0)
{
  ComplianceWindow window;
  window.begin = ros::Duration(begin);
  window.end = ros::Duration(end);
  window.profile = profile;
  return window;
}

// One window [k_stamp + 1.0, k_stamp + 1.5) with one profile.
ComplianceSchedule makeSchedule()
{
  ComplianceSchedule schedule;
  schedule.stamp = k_stamp;
  schedule.profiles.push_back(makeProfile(12000.0));
  schedule.windows.push_back(makeWindow(1.0, 1.5));
  return schedule;
}

ros::Time at(double seconds_after_stamp)
{
  return k_stamp + ros::Duration(seconds_after_stamp);
}

ComplianceScriptStatus makeStatus(ComplianceScriptState state, double deflection_z = 0.0)
{
  ComplianceScriptStatus status;
  status.state = static_cast<int32_t>(state);
  status.deflection = { { 0.003, 0.004, deflection_z } };
  return status;
}

bool isActive(const ComplianceScheduler& scheduler, const ros::Time& time)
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

int32_t extractPacketInt(const uint8_t* buffer, size_t idx)
{
  int32_t value;
  std::memcpy(&value, buffer + idx * sizeof(int32_t), sizeof(int32_t));
  return static_cast<int32_t>(be32toh(value));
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

TEST(ComplianceScheduler, rejectsInvalidWindows)
{
  ComplianceSchedule empty_window = makeSchedule();
  empty_window.windows[0] = makeWindow(1.0, 1.0);
  expectRejected(empty_window);

  ComplianceSchedule negative_begin = makeSchedule();
  negative_begin.windows[0] = makeWindow(-0.1, 1.0);
  expectRejected(negative_begin);

  ComplianceSchedule overlapping = makeSchedule();
  overlapping.windows.push_back(makeWindow(1.4, 2.0));
  expectRejected(overlapping);

  ComplianceSchedule out_of_order = makeSchedule();
  out_of_order.windows.insert(out_of_order.windows.begin(), makeWindow(2.0, 2.5));
  expectRejected(out_of_order);

  ComplianceSchedule negative_fade = makeSchedule();
  negative_fade.profiles[0].spring_fade_duration = -0.1;
  expectRejected(negative_fade);

  ComplianceSchedule missing_profile = makeSchedule();
  missing_profile.windows[0].profile = 1;
  expectRejected(missing_profile);
}

TEST(ComplianceScheduler, rejectsUnrepresentableProfileValues)
{
  ComplianceSchedule not_finite = makeSchedule();
  not_finite.profiles[0].stiffness[0] = std::numeric_limits<double>::quiet_NaN();
  expectRejected(not_finite);

  ComplianceSchedule too_large = makeSchedule();
  too_large.profiles[0].damping[1] = 1e8;
  expectRejected(too_large);
}

TEST(ComplianceScheduler, summarizesWindowEnd)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus servoj = makeStatus(ComplianceScriptState::SERVOJ);
  scheduler.updateSummaries(at(0.5), servoj);
  scheduler.updateSummaries(at(1.0), servoj);
  ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::COMPLIANT, 0.030);
  compliant.force = 80.0;
  scheduler.updateSummaries(at(1.002), compliant);
  compliant.deflection[2] = 0.010;
  compliant.force = 40.0;
  // The script leaves compliance a few cycles after the window end.
  scheduler.updateSummaries(at(1.55), compliant);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(1.6), makeStatus(ComplianceScriptState::SERVOJ));

  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  const ComplianceSummary& summary = summaries[0];
  EXPECT_EQ(summary.header.stamp, at(1.6));
  EXPECT_EQ(summary.window_begin, at(1.0));
  EXPECT_EQ(summary.window_end, at(1.5));
  EXPECT_EQ(summary.profile, 0);
  EXPECT_TRUE(summary.was_compliant);
  EXPECT_EQ(summary.not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NONE);
  EXPECT_EQ(summary.compliance_begin, at(1.002));
  EXPECT_EQ(summary.compliance_end, at(1.55));
  EXPECT_EQ(summary.end_reason, ComplianceSummary::END_WINDOW);
  EXPECT_EQ(summary.max_force, 80.0);
  EXPECT_DOUBLE_EQ(summary.max_deflection_z, 0.030);
  EXPECT_DOUBLE_EQ(summary.max_deflection_xy, 0.005);
  EXPECT_DOUBLE_EQ(summary.exit_deflection_z, 0.010);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summary), ComplianceSummarySeverity::NONE);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
}

TEST(ComplianceScheduler, warnsWhenComplianceEndsEarly)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.1), makeStatus(ComplianceScriptState::COMPLIANT));
  scheduler.updateSummaries(at(1.3), makeStatus(ComplianceScriptState::SERVOJ));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_EARLY);
  EXPECT_EQ(summaries[0].compliance_end, at(1.1));
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
  EXPECT_NE(ur_driver::describeComplianceSummary(summaries[0]).find("before the window ended"), std::string::npos);
  // The window itself still runs to its end.
  EXPECT_TRUE(isActive(scheduler, at(1.4)));
}

TEST(ComplianceScheduler, warnsWhenScriptNeverReportsCompliant)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus servoj = makeStatus(ComplianceScriptState::SERVOJ);
  scheduler.updateSummaries(at(1.2), servoj);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(1.5), servoj);
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_FALSE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_NOT_REPORTED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
}

TEST(ComplianceScheduler, closesWhenScriptStaysCompliant)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::COMPLIANT);
  scheduler.updateSummaries(at(1.1), compliant);
  scheduler.updateSummaries(at(1.99), compliant);
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(2.0), compliant);
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_NOT_REPORTED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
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
  EXPECT_EQ(summaries[0].header.stamp, at(0.5));
  EXPECT_FALSE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].not_compliant_reason, ComplianceSummary::NOT_COMPLIANT_CANCELLED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::NONE);
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  EXPECT_TRUE(isActive(scheduler, at(2.2)));
}

TEST(ComplianceScheduler, warnsOnCancelMidWindow)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.1), makeStatus(ComplianceScriptState::COMPLIANT));
  scheduler.clearSchedule(at(1.2));
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_TRUE(summaries[0].was_compliant);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_CANCELLED);
  EXPECT_EQ(summaries[0].compliance_end, at(1.1));
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
}

TEST(ComplianceScheduler, keepsEndedWindowOpenAcrossReplacement)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::COMPLIANT);
  scheduler.updateSummaries(at(1.1), compliant);
  scheduler.updateSummaries(at(1.52), compliant);
  // A new schedule arrives before the script has left compliance.
  scheduler.clearSchedule(at(1.53));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(1.6), makeStatus(ComplianceScriptState::SERVOJ));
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
  scheduler.updateSummaries(at(1.05), makeStatus(ComplianceScriptState::COMPLIANT));
  ComplianceSchedule replacement;
  replacement.stamp = at(1.2);
  replacement.profiles.push_back(makeProfile(3000.0));
  replacement.windows.push_back(makeWindow(0.0, 0.3));
  scheduler.setSchedule(replacement, at(1.1));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.15))->stiffness[2], 12000.0);
  EXPECT_EQ(scheduler.calculateActiveParameters(at(1.2))->stiffness[2], 3000.0);
  EXPECT_FALSE(isActive(scheduler, at(1.5)));

  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::COMPLIANT);
  scheduler.updateSummaries(at(1.15), compliant);
  scheduler.updateSummaries(at(1.2), compliant);
  const std::vector<ComplianceSummary> old_window = scheduler.popClosedSummaries();
  ASSERT_EQ(old_window.size(), 1u);
  EXPECT_EQ(old_window[0].window_end, at(1.2));
  EXPECT_EQ(old_window[0].end_reason, ComplianceSummary::END_WINDOW);
  scheduler.updateSummaries(at(1.52), makeStatus(ComplianceScriptState::SERVOJ));
  const std::vector<ComplianceSummary> new_window = scheduler.popClosedSummaries();
  ASSERT_EQ(new_window.size(), 1u);
  EXPECT_EQ(new_window[0].window_begin, at(1.2));
  EXPECT_EQ(new_window[0].compliance_begin, at(1.2));
  EXPECT_EQ(new_window[0].end_reason, ComplianceSummary::END_WINDOW);
}

TEST(ComplianceScheduler, emptyScheduleClearsFromItsStamp)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.05), makeStatus(ComplianceScriptState::COMPLIANT));
  ComplianceSchedule clear_later;
  clear_later.stamp = at(1.3);
  scheduler.setSchedule(clear_later, at(1.1));
  EXPECT_TRUE(isActive(scheduler, at(1.29)));
  EXPECT_FALSE(isActive(scheduler, at(1.3)));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
  scheduler.updateSummaries(at(1.32), makeStatus(ComplianceScriptState::SERVOJ));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].window_end, at(1.3));
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_WINDOW);
}

TEST(ComplianceScheduler, emptyScheduleStampedZeroClearsOnReceipt)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.05), makeStatus(ComplianceScriptState::COMPLIANT));
  scheduler.setSchedule(ComplianceSchedule(), at(1.2));
  EXPECT_FALSE(isActive(scheduler, at(1.2)));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].header.stamp, at(1.2));
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_CANCELLED);
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::WARNING);
}

TEST(ComplianceScheduler, stampZeroWindowsRunFromReceipt)
{
  ComplianceSchedule unstamped = makeSchedule();
  unstamped.stamp = ros::Time();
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
  scheduler.updateSummaries(at(1.05), makeStatus(ComplianceScriptState::COMPLIANT));
  ComplianceSchedule late;
  late.stamp = at(0.9);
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

  const ComplianceScriptStatus compliant = makeStatus(ComplianceScriptState::COMPLIANT);
  scheduler.updateSummaries(at(1.4), compliant);
  scheduler.updateSummaries(at(1.5), compliant);
  const std::vector<ComplianceSummary> first = scheduler.popClosedSummaries();
  ASSERT_EQ(first.size(), 1u);
  EXPECT_EQ(first[0].window_end, at(1.5));
  EXPECT_EQ(first[0].end_reason, ComplianceSummary::END_WINDOW);
  scheduler.updateSummaries(at(2.1), makeStatus(ComplianceScriptState::SERVOJ));
  const std::vector<ComplianceSummary> second = scheduler.popClosedSummaries();
  ASSERT_EQ(second.size(), 1u);
  EXPECT_EQ(second[0].profile, 1);
  EXPECT_EQ(second[0].compliance_begin, at(1.5));
  EXPECT_EQ(second[0].end_reason, ComplianceSummary::END_WINDOW);
}

TEST(ComplianceScheduler, springFadesOverLastFadeDuration)
{
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].spring_fade_duration = 0.1;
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
  schedule.profiles[0].spring_fade_duration = 0.1;
  schedule.profiles.push_back(makeProfile(3000.0));
  schedule.profiles[1].spring_fade_duration = 0.2;
  schedule.windows.push_back(makeWindow(1.5, 1.6, 1));
  ComplianceScheduler scheduler;
  scheduler.setSchedule(schedule, at(0.0));
  EXPECT_DOUBLE_EQ(scheduler.calculateActiveParameters(at(1.3))->spring_weight, 1.0);
  // The last window's fade reaches back into the first one.
  const boost::optional<ur_driver::comm::ComplianceParameters> first =
      scheduler.calculateActiveParameters(at(1.5) - ros::Duration(0.05));
  EXPECT_EQ(first->stiffness[2], 12000.0);
  EXPECT_NEAR(first->spring_weight, 0.75, 1e-9);
  EXPECT_NEAR(scheduler.calculateActiveParameters(at(1.55))->spring_weight, 0.25, 1e-9);
}

TEST(ComplianceScheduler, sendsEarlyExitLimitsOverLastExitDuration)
{
  ComplianceSchedule schedule = makeSchedule();
  schedule.profiles[0].early_exit_duration = 0.2;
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
  schedule.profiles[0].early_exit_duration = 0.1;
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

TEST(ComplianceScheduler, rejectsPartialEarlyExit)
{
  ComplianceSchedule no_duration = makeSchedule();
  no_duration.profiles[0].early_exit_max_joint_speed_error = 0.5;
  no_duration.profiles[0].early_exit_max_joint_position_error = 0.1;
  expectRejected(no_duration);

  ComplianceSchedule no_position_limit = makeSchedule();
  no_position_limit.profiles[0].early_exit_duration = 0.2;
  no_position_limit.profiles[0].early_exit_max_joint_speed_error = 0.5;
  expectRejected(no_position_limit);

  // Below the packet's resolution, so it would be sent as 0.
  ComplianceSchedule tiny_speed_limit = makeSchedule();
  tiny_speed_limit.profiles[0].early_exit_duration = 0.2;
  tiny_speed_limit.profiles[0].early_exit_max_joint_speed_error = 1e-7;
  tiny_speed_limit.profiles[0].early_exit_max_joint_position_error = 0.1;
  expectRejected(tiny_speed_limit);

  ComplianceSchedule negative_duration = makeSchedule();
  negative_duration.profiles[0].early_exit_duration = -0.2;
  negative_duration.profiles[0].early_exit_max_joint_speed_error = 0.5;
  negative_duration.profiles[0].early_exit_max_joint_position_error = 0.1;
  expectRejected(negative_duration);
}

TEST(ComplianceScheduler, summarizesEarlyExitOnPlan)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  scheduler.updateSummaries(at(1.1), makeStatus(ComplianceScriptState::COMPLIANT));
  scheduler.updateSummaries(at(1.3), makeStatus(ComplianceScriptState::EXITED_ON_PLAN));
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].end_reason, ComplianceSummary::END_ON_PLAN);
  EXPECT_EQ(summaries[0].compliance_end, at(1.1));
  EXPECT_EQ(ur_driver::classifyComplianceSummary(summaries[0]), ComplianceSummarySeverity::NONE);
  EXPECT_NE(ur_driver::describeComplianceSummary(summaries[0]).find("early-exit limits"), std::string::npos);
  // The window still runs to its end, and later reports change nothing.
  EXPECT_TRUE(isActive(scheduler, at(1.4)));
  scheduler.updateSummaries(at(1.4), makeStatus(ComplianceScriptState::EXITED_ON_PLAN));
  scheduler.updateSummaries(at(1.5), makeStatus(ComplianceScriptState::SERVOJ));
  EXPECT_TRUE(scheduler.popClosedSummaries().empty());
}

TEST(ComplianceScheduler, peakForceCountsBeforeCompliance)
{
  ComplianceScheduler scheduler;
  scheduler.setSchedule(makeSchedule(), at(0.0));
  ComplianceScriptStatus servoj = makeStatus(ComplianceScriptState::SERVOJ);
  servoj.force = 300.0;
  // Before the window: not counted.
  scheduler.updateSummaries(at(0.9), servoj);
  servoj.force = 120.0;
  scheduler.updateSummaries(at(1.1), servoj);
  scheduler.updateSummaries(at(1.5), servoj);
  const std::vector<ComplianceSummary> summaries = scheduler.popClosedSummaries();
  ASSERT_EQ(summaries.size(), 1u);
  EXPECT_EQ(summaries[0].max_force, 120.0);
}

TEST(ReverseInterface, packsPlannedMotionBeforeModeAndComplianceAfter)
{
  using ur_driver::comm::ReverseInterface;
  const size_t packet_size = ReverseInterface::k_command_packet_size;
  ASSERT_EQ(packet_size, 36 * sizeof(int32_t));
  ur_driver::comm::ComplianceParameters compliance;
  compliance.stiffness = { { 20000.0, 20000.0, 12000.0, 600.0, 600.0, 600.0 } };
  compliance.damping = { { 630.0, 630.0, 490.0, 11.0, 11.0, 11.0 } };
  // Rounded, not truncated: -2.6 -> -3.
  compliance.max_force = -0.026;
  compliance.spring_weight = 0.123456;
  compliance.early_exit_max_joint_speed_error = 0.5;
  compliance.early_exit_max_joint_position_error = 0.1;
  const ur_driver::vector6d_t positions = { { 0.1, -0.2, 0.3, -0.4, 0.5, -0.6 } };
  ur_driver::comm::PlannedMotion planned_motion;
  planned_motion.velocities = { { 1.5, -0.25, 0.0, 0.0, 0.0, -3.0 } };
  planned_motion.accelerations = { { 40.0, -12.5, 0.0, 0.0, 0.0, -0.75 } };
  std::vector<uint8_t> buffer(packet_size);
  ReverseInterface::packCommand(buffer.data(), &positions, &planned_motion,
                                ur_driver::comm::ControlMode::MODE_SERVOJ_COMPLIANT, &compliance);
  EXPECT_EQ(extractPacketInt(buffer.data(), 0), 1);
  EXPECT_EQ(extractPacketInt(buffer.data(), 2), -200000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 7), 1500000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 8), -250000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 12), -3000000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 13), 40000000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 14), -12500000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 18), -750000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 19), 3);
  EXPECT_EQ(extractPacketInt(buffer.data(), 20), 2000000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 22), 1200000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 26), 63000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 31), 1100);
  EXPECT_EQ(extractPacketInt(buffer.data(), 32), -3);
  EXPECT_EQ(extractPacketInt(buffer.data(), 33), 12346);
  EXPECT_EQ(extractPacketInt(buffer.data(), 34), 50000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 35), 10000);

  ReverseInterface::packCommand(buffer.data(), &positions, nullptr, ur_driver::comm::ControlMode::MODE_SERVOJ,
                                nullptr);
  EXPECT_EQ(extractPacketInt(buffer.data(), 2), -200000);
  EXPECT_EQ(extractPacketInt(buffer.data(), 19), 1);
  for (size_t i = 7; i < 19; ++i)
  {
    EXPECT_EQ(extractPacketInt(buffer.data(), i), 0) << i;
  }
  for (size_t i = 20; i < 36; ++i)
  {
    EXPECT_EQ(extractPacketInt(buffer.data(), i), 0) << i;
  }
}

TEST(ComplianceParameters, representableRange)
{
  EXPECT_TRUE(ur_driver::comm::isComplianceValueRepresentable(21474836.0));
  EXPECT_TRUE(ur_driver::comm::isComplianceValueRepresentable(-21474836.0));
  EXPECT_FALSE(ur_driver::comm::isComplianceValueRepresentable(21474837.0));
  EXPECT_FALSE(ur_driver::comm::isComplianceValueRepresentable(std::numeric_limits<double>::infinity()));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
