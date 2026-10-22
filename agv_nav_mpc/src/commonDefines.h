#pragma once

#include <stdexcept>
#include <string>
#include <stdint.h>

#include "config.h"

using namespace std;


#define SW_THROW_MSG(s) throw runtime_error(string("In ") + __func__ + "() // " + (s))


// Constants
const double SW_PI = 3.14159265358979323846;

const double SW_SAMPLING_PERIOD_SEC              = 0.060;
const double SW_SAMPLING_PERIOD_MICROSEC        = 60000;


// MPC
const unsigned int SW_CONTROL_VAR_N      = 2;
const unsigned int SW_STATE_VAR_N        = 4;
const unsigned int SW_STATE_CONCAT_LEN   = SW_STATE_VAR_N*SW_PREVIEW_WINDOW_LEN;
const unsigned int SW_CONTROL_CONCAT_LEN = SW_CONTROL_VAR_N*SW_PREVIEW_WINDOW_LEN;
/// Extended preview window also includes the preceding trajectory step.
const unsigned int SW_PREVIEW_WINDOW_LEN_EXT = SW_PREVIEW_WINDOW_LEN + 1;


// These types are used for interation with other ROS mudules.
typedef int32_t trajectoryID;

/*
 ****************************************************************************
 * The following constants are local for the respective files and should not 
 * be used elsewhere. They are gathered here for convenience.
 ****************************************************************************
 */

//---------------------
// commandSender
/// Is used to convert m/s to mm/s
const unsigned int SW_VELOCITY_RESOLUTION = 1000;
/// Is used to convert radian to centidegrees
const double SW_STEER_RESOLUTION_PI = 180*100/SW_PI;
/// Is used to determine, when given command is negligible.
const double SW_VELOCITY_COMMAND_TOL = 1e-2;
//---------------------


//---------------------
// qpConstraints
/// Tolerance for the angular velocity of a car.
/// (Used for computation of constraints on centripetal acceleration).
const double SW_ANGULAR_VELOCITY_TOL = 1e-2;
//---------------------


//---------------------
// qpProblem
/// To compensate for delays in the servo use a future control value (v/w).
/// The delay corresponds to [SW_SAMPLING_PERIOD*OFFSET].
/// (Only used if the SW_CITITRUCK_TIME_OFFSET is set).
const double SW_CITITRUCK_TIME_OFFSET_V = 3;
const double SW_CITITRUCK_TIME_OFFSET_W = 3;
//---------------------


//---------------------
// ROSSensorSubscriber
const unsigned int SW_SIM_UPDATES_PER_SAMPLING_PERIOD = 60;
const double SW_SIM_CALLBACK_WAIT_SEC = 0.2;
//---------------------


//---------------------
// SnowWhite
const unsigned int SW_THREAD_WAIT_TIME = 500000;
//---------------------


//---------------------
// swLogger
#ifdef SW_ENABLE_LOGGING
const char SW_ROBOT_ID_PREFIX_LOG_FILE[] = "robot";
const char SW_SENSOR_LOG_FILE[]          = "sensor.log";
const char SW_CONTROLLER_LOG_FILE[]      = "controller.log";
const char SW_TRAJECTORY_LOG_FILE[]      = "trajectory.log";
const char SW_EVALUATION_LOG_FILE[]      = "evaluation.log";

const char QP_LOG_FILE[]                 = "failed_qp.log";
#endif
//---------------------


//---------------------
// trajectoryCache
/// Must be >= #SW_PREVIEW_WINDOW_LEN_EXT.
const unsigned int SW_TRAJECTORY_CACHE_LEN = SW_PREVIEW_WINDOW_LEN_EXT;
//---------------------


//---------------------
// threadPool
const unsigned int SW_SCHED_PRIORITY = 50;
//---------------------


//---------------------
// trajectoryReader
const double SW_TRAJECTORY_CALLBACK_WAIT_SEC = SW_SAMPLING_PERIOD_SEC;
const double SW_HEARBEAT_TIMEOUT_SEC = 2.0;
const double SW_START_TIME_ALLOWED_ERROR_SEC = 0.1;
//---------------------


