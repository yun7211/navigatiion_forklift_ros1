#include <ros/ros.h>

#include <visualization_msgs/Marker.h>
#include <agv_nav_rviz/agv_nav_rviz.h>

#include <agv_nav_generic/path_utils.h>
#include <agv_nav_generic/io.h>
#include <agv_nav_generic/utils.h>

#include <agv_nav_msgs/SetTask.h>
#include <agv_nav_msgs/ComputeTask.h>
#include <agv_nav_msgs/UpdateTask.h>
#include <agv_nav_msgs/ExecuteTask.h>

#include <agv_nav_msgs/RobotTarget.h>

#include <boost/thread/condition.hpp>
#include <boost/thread/mutex.hpp>
#include <boost/thread/thread.hpp>
#include <boost/archive/text_iarchive.hpp>
#include <boost/archive/text_oarchive.hpp>
#include <boost/serialization/vector.hpp>
#include <boost/serialization/utility.hpp> // for std::pair
#include <iostream>
#include <fstream>
#include <map>
#include <cmath>


class CoordinatorFakeNode {

private:
  ros::NodeHandle nh_;
  ros::ServiceServer service_set_;
  ros::ServiceServer service_update_;

  ros::Publisher marker_pub_;

  boost::mutex inputs_mutex_, run_mutex_;
  boost::thread client_thread_;
  boost::condition_variable cond_;

  bool visualize_;
  ros::Timer heartbeat_slow_visualization_;
  bool b_shutdown_;
  agv_nav_msgs::Task task_;
  int task_id_inc_;
  double start_time_offset_;
  bool slowest_dts_;
  bool alter_fast_slow_dts_;
  int cts_hole_width_;
  bool multiple_vehicles_;
  bool use_ct_;
  std::string execute_task_name_;

  // ---- Real coordination state ----
  // Latest active task per robot, keyed by robot_id. Conflicts are checked
  // against every other robot's current task.
  std::map<int, agv_nav_msgs::Task> active_tasks_;
  bool use_real_coordination_;
  double safety_distance_;   // [m] spatial conflict threshold
  double time_threshold_;    // [s] temporal conflict threshold

 public:
  CoordinatorFakeNode(ros::NodeHandle &paramHandle) : task_id_inc_(0)
  {
      // Parameters
      paramHandle.param<bool>("visualize", visualize_,false);
      paramHandle.param<double>("start_time_offset", start_time_offset_, 3.);
      paramHandle.param<bool>("slowest_dts", slowest_dts_, false);
      paramHandle.param<bool>("alter_fast_slow_dts", alter_fast_slow_dts_, false);
      paramHandle.param<int>("cts_hole_width", cts_hole_width_, 0);
      paramHandle.param<bool>("multiple_vehicles", multiple_vehicles_, false);
      paramHandle.param<bool>("use_ct", use_ct_, true);
      paramHandle.param<std::string>("execute_task_name", execute_task_name_, std::string("/execute_task"));
      // Real coordination parameters
      paramHandle.param<bool>("use_real_coordination", use_real_coordination_, true);
      paramHandle.param<double>("safety_distance", safety_distance_, 1.5);
      paramHandle.param<double>("time_threshold", time_threshold_, 2.0);

      // Services
      service_set_ = nh_.advertiseService("set_task", &CoordinatorFakeNode::setTaskCB, this);
      service_update_ = nh_.advertiseService("update_task", &CoordinatorFakeNode::updateTaskCB, this);

      heartbeat_slow_visualization_   = nh_.createTimer(ros::Duration(1.0),&CoordinatorFakeNode::publish_visualization_slow,this);

      //call worker thread
      client_thread_ = boost::thread(boost::bind(&CoordinatorFakeNode::run,this));
      b_shutdown_ = false;
    }

  CoordinatorFakeNode() {
    b_shutdown_ = true;
    cond_.notify_one();
    client_thread_.join();
  }


  void publish_visualization_slow(const ros::TimerEvent &event) {

    if (!visualize_)
      return;

  }

  agv_nav_msgs::CoordinatorTime computeCTSDirectlyWithoutDoingAnyCoordinationAtAll(const agv_nav_msgs::DeltaTVec &dts) {
    agv_nav_generic::CoordinatedTimes ct;
    std::vector<double> d;

    d = agv_nav_conversions::getDoubleVecFromDeltaTMsg(dts.dts[0]); // [0] -> fastest

    if (slowest_dts_) {
      ROS_ERROR("[USING SLOWEST DTS AS CTS INPUT]");
      d = agv_nav_conversions::getDoubleVecFromDeltaTMsg(dts.dts[1]);
    }

    if (alter_fast_slow_dts_) {
      std::vector<double> d1 = agv_nav_conversions::getDoubleVecFromDeltaTMsg(dts.dts[0]);
      std::vector<double> d2 = agv_nav_conversions::getDoubleVecFromDeltaTMsg(dts.dts[1]);
      d.resize(d1.size());
      assert (d1.size() == d2.size());
      for (size_t i = 0; i < d1.size(); i++) {
        if (i % 2 == 0) {
          d[i] = d1[i];
        }
        else {
          d[i] = d2[i];
        }
        ROS_INFO_STREAM("d[" << i << "] : " << d[i]);
      }
    }
    ct = agv_nav_generic::computeCoordinatedTimesFromDeltaTs(d);


    if (cts_hole_width_ > 0) {
      ct.createHoles(cts_hole_width_);
    }

    ct.addOffset(ros::Time::now().toSec()+start_time_offset_);
    return agv_nav_conversions::getCoordinatorTimeFromDoubleVec(ct);
  }

  // -------------------------------------------------------------------------
  // Real coordination: delay the new task's CTS if it conflicts (spatially and
  // temporally) with any other robot's active task. New vehicle yields to the
  // already-dispatched vehicle (first-come-first-served).
  // -------------------------------------------------------------------------
  double computeConflictDelay(const agv_nav_msgs::Task &new_task) {
    if (new_task.cts.ts.empty() || new_task.path.path.size() != new_task.cts.ts[0].t.size()) {
      return 0.0;
    }
    double max_delay = 0.0;
    const auto &p1 = new_task.path.path;
    const auto &t1 = new_task.cts.ts[0].t;

    for (const auto &kv : active_tasks_) {
      const agv_nav_msgs::Task &other = kv.second;
      if (other.cts.ts.empty() || other.path.path.size() != other.cts.ts[0].t.size()) {
        continue;
      }
      const auto &p2 = other.path.path;
      const auto &t2 = other.cts.ts[0].t;

      for (size_t i = 0; i < p1.size(); ++i) {
        for (size_t j = 0; j < p2.size(); ++j) {
          const double dx = p1[i].pose.position.x - p2[j].pose.position.x;
          const double dy = p1[i].pose.position.y - p2[j].pose.position.y;
          const double dist = std::sqrt(dx * dx + dy * dy);
          if (dist >= safety_distance_) {
            continue;
          }
          // Spatially close; check temporal overlap.
          const double dt = t1[i] - t2[j];
          if (std::fabs(dt) < time_threshold_) {
            // Conflict: the new vehicle must wait until the other one has passed.
            const double delay = time_threshold_ - dt;
            if (delay > max_delay) {
              max_delay = delay;
            }
          }
        }
      }
    }
    return max_delay;
  }

  void delayCTS(agv_nav_msgs::CoordinatorTime &cts, double delay) {
    for (auto &t : cts.t) {
      t += delay;
    }
  }

  bool validTaskMsg(const agv_nav_msgs::Task &task) const {
    // Any path points?
    if (task.path.path.size() < 3) {
      ROS_ERROR_STREAM("Not a valid task: path to short, current length : " << task.path.path.size());
      return false;
    }
    if (use_ct_) {
      if (task.dts.dts.size() < 2) { // 2- the fastest and slowest
        ROS_ERROR_STREAM("Not a valid task: no dts vectors, current length: " << task.dts.dts.size());
        return false;
      }
      if (task.path.path.size() != task.dts.dts[0].dt.size()) {
        ROS_ERROR_STREAM("Not a valid task: dts[0] length different from path length: " << task.dts.dts[0].dt.size());
        return false;
      }
    }
    if (task.path.path.size() < task.constraints.constraints.size()) {
      ROS_ERROR_STREAM("Not a valid task: amount of constraints larger the path length: " << task.constraints.constraints.size());
      return false;
    }
    return true;
  }

  // Service callbacks
  bool setTaskCB(agv_nav_msgs::SetTask::Request &req,
                 agv_nav_msgs::SetTask::Response &res)
  {
    ROS_INFO("[CoordinatorFake] RID:%d - received setTask", (int)req.task.target.robot_id);

    // Verify the task
    if (!validTaskMsg(req.task)) {
      ROS_ERROR("[CoordinatorFake] invalid task.");
      return false;
    }

    // Simply just call the execute directly using the same task.
    task_ = req.task;


    // All items below needs to be set by the coordinator.
    task_.update = true;
    task_.target.task_id = task_id_inc_++;

    if (use_ct_) {
      task_.cts.ts.push_back(computeCTSDirectlyWithoutDoingAnyCoordinationAtAll(req.task.dts));
    }

    // Real coordination: detect conflict with other robots and delay this task.
    if (use_real_coordination_ && use_ct_ && !task_.cts.ts.empty()) {
      const double delay = computeConflictDelay(task_);
      if (delay > 0.0) {
        ROS_WARN("[CoordinatorFake] RID:%d - conflict detected, delaying CTS by %.2f s",
                 (int)task_.target.robot_id, delay);
        delayCTS(task_.cts.ts[0], delay);
      }
    }

    // Track the latest task per robot.
    if (use_real_coordination_) {
      active_tasks_[task_.target.robot_id] = task_;
    }

    // This doesn't work...
#if 0
    {
      ROS_INFO("[CooridnatorFake]: CALLING");
      ros::ServiceClient client = nh_.serviceClient<agv_nav_msgs::SetTask>("execute_task");
      ROS_INFO("[CooridnatorFake]: CALLING2");
      agv_nav_msgs::SetTask srv;
      srv.request.task = req.task;

      if (client.call(srv)) {
        ROS_INFO("[CoordinatorFakeNode] - execute_task call successful");
      }
      else
      {
        ROS_ERROR("[CoordinatorFakeNode] - Failed to call service: execute_task");
        res.result = 0;
        return false;
      }
      ROS_INFO_STREAM("[CoordinatorFakeNode] - execute_task return value : " << srv.response.result);
    }
#endif
    res.result = 1;
    cond_.notify_one();
    return true;
  }

  bool updateTaskCB(agv_nav_msgs::ExecuteTask::Request &req,
                     agv_nav_msgs::ExecuteTask::Response &res)
  {
    ROS_INFO("[CoordinatorFake] RID:%d - received updateTask", (int)req.task.target.robot_id);
    // Simply just call the execute directly using the same task.
    task_ = req.task;
    task_.update = true;
    res.result = 1;
    cond_.notify_one();
    return true;
  }

  void run() {

    while(!b_shutdown_) {
      usleep(100000);

      boost::unique_lock<boost::mutex> uniqueLock(run_mutex_);

      cond_.wait(uniqueLock);

      ROS_INFO("[CoordinatorFake] waking up");

      {
        ros::ServiceClient client;
        std::string service_name;
        if (multiple_vehicles_) {
          service_name = agv_nav_generic::getRobotTopicName(task_.target.robot_id, this->execute_task_name_);
        }
        else {
          service_name = this->execute_task_name_;
        }
        client = nh_.serviceClient<agv_nav_msgs::SetTask>(service_name);

        agv_nav_msgs::SetTask srv;
        srv.request.task = task_;

        if (client.call(srv)) {
          ROS_INFO_STREAM("[CoordinatorFakeNode] - " << service_name << " call successful");
      }
        else
        {
          ROS_ERROR_STREAM("[CoordinatorFakeNode] - Failed to call service: " << service_name);
        }
        ROS_INFO_STREAM("[CoordinatorFakeNode] - " << service_name << " return value : " << srv.response.result);
      }

    } // while
  }




};


int main(int argc, char** argv) {

    ros::init(argc,argv,"coordinator_fake");
    ros::NodeHandle params ("~");

    CoordinatorFakeNode cf(params);

    ros::spin();


}
