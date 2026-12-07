#ifndef UR_CONTROLLERS_PLANNED_VELOCITY_INTERFACE_H_INCLUDED
#define UR_CONTROLLERS_PLANNED_VELOCITY_INTERFACE_H_INCLUDED

#include <cassert>
#include <string>

#include <hardware_interface/hardware_interface.h>
#include <hardware_interface/internal/hardware_resource_manager.h>

namespace ur_controllers
{
/*!
 * \brief Handle to one joint's planned velocity: the velocity of the
 * position command a trajectory controller writes this cycle, in wall
 * time [rad/s].
 *
 * The hardware sends it to the robot beside the position command.
 * Setting it marks it written; the hardware clears that mark after each
 * write, so a controller must set it every cycle.
 */
class PlannedVelocityHandle
{
public:
  PlannedVelocityHandle() = default;
  PlannedVelocityHandle(const std::string& name, double* velocity, bool* is_written)
    : name_(name), velocity_(velocity), is_written_(is_written)
  {
    if (velocity_ == nullptr || is_written_ == nullptr)
    {
      throw hardware_interface::HardwareInterfaceException("Cannot create handle '" + name +
                                                           "'. Planned velocity pointer is null.");
    }
  }

  std::string getName() const
  {
    return name_;
  }

  void setVelocity(double velocity)
  {
    assert(velocity_ && is_written_);
    *velocity_ = velocity;
    *is_written_ = true;
  }

private:
  std::string name_;
  double* velocity_ = nullptr;
  bool* is_written_ = nullptr;
};

/*!
 * \brief Hardware interface for writing planned joint velocities, one
 * handle per joint name; claims nothing, as the position command's
 * interface already claims the joints.
 */
class PlannedVelocityInterface : public hardware_interface::HardwareResourceManager<PlannedVelocityHandle>
{
};
}  // namespace ur_controllers

#endif  // ifndef UR_CONTROLLERS_PLANNED_VELOCITY_INTERFACE_H_INCLUDED
