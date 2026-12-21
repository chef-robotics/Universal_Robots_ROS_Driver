#ifndef UR_CONTROLLERS_PLANNED_MOTION_INTERFACE_H_INCLUDED
#define UR_CONTROLLERS_PLANNED_MOTION_INTERFACE_H_INCLUDED

#include <cassert>
#include <string>

#include <hardware_interface/hardware_interface.h>
#include <hardware_interface/internal/hardware_resource_manager.h>

namespace ur_controllers
{
/*!
 * \brief Planned joint velocity of a trajectory played at speed scaling s:
 * for q(tau(t)) with dtau/dt = s, dq/dt = s v.
 *
 * \param scaling_factor s.
 * \param velocity v, the trajectory's velocity in trajectory time [rad/s].
 */
inline double calculatePlannedVelocity(double scaling_factor, double velocity)
{
  return scaling_factor * velocity;
}

/*!
 * \brief Wall-time acceleration [rad/s^2] of a trajectory played at a speed
 * scaling s that may be changing: for q(tau(t)) with dtau/dt = s,
 * d2q/dt2 = s^2 a + (ds/dt) v.
 *
 * \param scaling_factor s.
 * \param scaling_factor_rate ds/dt [1/s].
 * \param velocity v, the trajectory's velocity in trajectory time [rad/s].
 * \param acceleration a, the trajectory's acceleration in trajectory time [rad/s^2].
 */
inline double calculatePlannedAcceleration(double scaling_factor, double scaling_factor_rate, double velocity,
                                           double acceleration)
{
  return scaling_factor * scaling_factor * acceleration + scaling_factor_rate * velocity;
}

/*!
 * \brief Handle to one joint's planned motion: the velocity [rad/s] and
 * acceleration [rad/s^2] of the position command a trajectory controller
 * writes this cycle, in wall time.
 *
 * The hardware sends them to the robot beside the position command.
 * Setting them marks them written; the hardware clears that mark after
 * each write, so a controller must set them every cycle.
 */
class PlannedMotionHandle
{
public:
  PlannedMotionHandle() = default;
  PlannedMotionHandle(const std::string& name, double* velocity, double* acceleration, bool* is_written)
    : name_(name), velocity_(velocity), acceleration_(acceleration), is_written_(is_written)
  {
    if (velocity_ == nullptr || acceleration_ == nullptr || is_written_ == nullptr)
    {
      throw hardware_interface::HardwareInterfaceException("Cannot create handle '" + name +
                                                           "'. Planned motion pointer is null.");
    }
  }

  std::string getName() const
  {
    return name_;
  }

  void setMotion(double velocity, double acceleration)
  {
    assert(velocity_ && acceleration_ && is_written_);
    *velocity_ = velocity;
    *acceleration_ = acceleration;
    *is_written_ = true;
  }

private:
  std::string name_;
  double* velocity_ = nullptr;
  double* acceleration_ = nullptr;
  bool* is_written_ = nullptr;
};

/*!
 * \brief Hardware interface for writing planned joint motion, one handle
 * per joint name; claims nothing, as the position command's interface
 * already claims the joints.
 */
class PlannedMotionInterface : public hardware_interface::HardwareResourceManager<PlannedMotionHandle>
{
};
}  // namespace ur_controllers

#endif  // ifndef UR_CONTROLLERS_PLANNED_MOTION_INTERFACE_H_INCLUDED
