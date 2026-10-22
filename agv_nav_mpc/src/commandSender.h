#pragma once

#include "commonDefines.h"
#include "command.h"
#include "threadData.h"
#include "state.h"
#include "headers_ros.h"


/**
 * @brief Sends commands to a car.
 */
class commandSender
{
    public:
        commandSender (threadData *);
        void send(const State &, const Command &);
        bool isNegligible(const Command &);


    private:
        /// Velocity, which was sent on the previous invocation
        double prev_velocity;
        /// Maximal change of the velocity
        int max_car_velocity_change;
        /// Maximal change of the steering angle
        int max_car_steer_angle_change;


        int convertAngle(const double);
        int convertVelocity(const double);
        ros::Publisher ros_publisher;
};
