#ifndef UR_RTDE_DRIVER_PLANNED_MOTION_H_INCLUDED
#define UR_RTDE_DRIVER_PLANNED_MOTION_H_INCLUDED

#include "ur_robot_driver/types.h"

namespace ur_driver
{
namespace comm
{
/*!
 * \brief Velocity and acceleration of a servo mode's joint positions, in
 * wall time, sent to the robot script beside them.
 */
struct PlannedMotion
{
  vector6d_t velocities;     // [rad/s]
  vector6d_t accelerations;  // [rad/s^2]
};

}  // namespace comm
}  // namespace ur_driver

#endif  // UR_RTDE_DRIVER_PLANNED_MOTION_H_INCLUDED
