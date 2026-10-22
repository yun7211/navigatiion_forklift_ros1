#include <cstdlib> // abs()

#include "commandSender.h"


/**
 * @brief Constructor
 *
 * @param[in,out] thread_data thread data.
 */
commandSender::commandSender(threadData *thread_data) 
{
    prev_velocity = 0.0;
    max_car_velocity_change = convertVelocity(thread_data->parameters.max_steering_wheel_velocity_delta);
    max_car_steer_angle_change = convertAngle(thread_data->parameters.max_steer_angular_velocity_delta);

    ros_publisher = thread_data->ros_node.advertise<geometry_msgs::Twist>(
            thread_data->parameters.topic_simulation_command, 1);
}


/**
 * @brief Convert angle to centidegrees.
 *
 * @param[in] angle angle in radians
 *
 * @return angle in centidegrees as integer
 */
int commandSender::convertAngle(const double angle)
{
    return (static_cast<int> (SW_STEER_RESOLUTION_PI * angle));
}


/**
 * @brief Convert velocity to mm/s
 *
 * @param[in] velocity velocity in m/s
 *
 * @return velocity in mm/s as integer
 */
int commandSender::convertVelocity(const double velocity)
{
    return (static_cast<int> (SW_VELOCITY_RESOLUTION * velocity));
}


/**
 * @brief Send command.
 *
 * @param[in] current_state the current state.
 * @param[in] command command.
 *
 * In simulation command is sent in geometry_msgs::Twist message, which is published on 
 * ROS topic swParameters#topic_simulation_command. Message includes two velocities.
 */
void commandSender::send(const State & current_state, const Command & command)
{
    if (convertVelocity(abs(prev_velocity - command.getVelocity()))
            > max_car_velocity_change)
    {
        SW_THROW_MSG("Velocity change limit is violated.");
    }
    if (convertAngle(abs(current_state.phi() - command.getSteeringAngle()))
            > max_car_steer_angle_change)
    {
        SW_THROW_MSG("Steering angle change limit is violated.");
    }
    prev_velocity = command.getVelocity();


    geometry_msgs::Twist cmd_msg;
    cmd_msg.linear.x = command.getVelocity();
    cmd_msg.angular.z = command.getSteeringVelocity();
    ros_publisher.publish(cmd_msg);
}



/**
 * @brief Checks if given command can be neglected.
 *
 * @param[in] command command
 *
 * @return true if command is insignificant, false otherwise.
 */
bool commandSender::isNegligible(const Command &command)
{
    if ((fabs(command.getTangentialVelocity()) < SW_VELOCITY_COMMAND_TOL) &&
        (fabs(command.getSteeringVelocity()) < SW_VELOCITY_COMMAND_TOL))
    {
        return (true);
    }
    else
    {
        return (false);
    }
}
