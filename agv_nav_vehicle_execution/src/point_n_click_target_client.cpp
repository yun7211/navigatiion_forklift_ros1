#include <ros/ros.h>
#include <agv_nav_generic/utils.h>
#include <agv_nav_msgs/ComputeTask.h>
#include <agv_nav_msgs/SetTask.h>
#include <geometry_msgs/PoseStamped.h>
#include <agv_nav_vehicle_execution/io.h>

#include <cmath>

#include <boost/program_options.hpp>
#include <XmlRpcException.h>


namespace po = boost::program_options;

//! Simple client to the vehicle execution service that listen to the /robotX/goal topic, converts it into a RobotTarget message.

class PointNClickTargetClientNode
{
private:
  static geometry_msgs::Quaternion normalizeQuaternion(const geometry_msgs::Quaternion &q_in) {
    const double norm = std::sqrt(q_in.x*q_in.x + q_in.y*q_in.y + q_in.z*q_in.z + q_in.w*q_in.w);
    if (norm <= 1e-12) {
      return q_in;
    }
    geometry_msgs::Quaternion q = q_in;
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
    q.w /= norm;
    return q;
  }

  ros::Subscriber *robot_goal_subs_;
  ros::NodeHandle nh_;
  int task_id_inc_;
  bool load_operation_;
  bool load_detect_;
  bool save_targets_;
  std::vector<agv_nav_msgs::RobotTarget> targets_;
  bool multiple_vehicles_;

public:
  PointNClickTargetClientNode(ros::NodeHandle paramHandle) : task_id_inc_(0)
 {
    XmlRpc::XmlRpcValue my_list;
    ROS_INFO("[PointNClickTargetClientNode] - reading robot_ids");
    bool gotList=false;

    while(!gotList)
    {
      paramHandle.getParam("robot_ids", my_list);  
      ROS_ASSERT_MSG(my_list.getType() == XmlRpc::XmlRpcValue::TypeArray, "robot_ids is not an array!");
      
      try
      {
          ROS_WARN("creating %d subscribers",my_list.size());
          gotList=true;
      }
      catch (XmlRpc::XmlRpcException &ex)
      {
          ROS_ERROR("XmlRpc Exception: %s", ex.getMessage().c_str());
          ROS_ERROR("Trying again to load it in half a second");          
          ros::Duration(0.5).sleep(); // sleep for half a second
      }

    }

    robot_goal_subs_ = new ros::Subscriber[my_list.size()];    
    for (int32_t i = 0; i < my_list.size(); ++i) 
    {
      ROS_ASSERT_MSG(my_list[i].getType() == XmlRpc::XmlRpcValue::TypeInt, "robot_id element is not an integer");
      int my_id = static_cast<int>(my_list[i]);
      
      // Goal topic
      {
        boost::function<void (PointNClickTargetClientNode*, const geometry_msgs::PoseStampedConstPtr&, int)> f;
        boost::function<void (const geometry_msgs::PoseStampedConstPtr&)> f0;
        f = &PointNClickTargetClientNode::process_goal;
        f0 = boost::bind(f,this,_1,my_id);
        char topic_name[400];
        snprintf(topic_name, 399,"/robot%d/goal",my_id);
        robot_goal_subs_[i] = nh_.subscribe(topic_name,10,f0);
        ROS_INFO("[PointNClickTargetClientNode] - subscribing to : %s", topic_name);
      }
    }
    paramHandle.param<bool>("load_operation",load_operation_,false);
    paramHandle.param<bool>("load_detect",load_detect_,false);
    paramHandle.param<bool>("save_targets", save_targets_, true);
    paramHandle.param<bool>("multiple_vehicles", multiple_vehicles_, false);
 }

  void process_goal(const geometry_msgs::PoseStampedConstPtr &msg, int my_robot_id ) {
    ROS_INFO("[PointNClickTargetClientNode] - process_goal, my id is %d", my_robot_id);  
    
    // Call the server...
    agv_nav_msgs::RobotTarget target;
    
    target.goal.pose = msg->pose;
    // Normalize to avoid TF warnings from non-unit quaternions.
    target.goal.pose.orientation = normalizeQuaternion(msg->pose.orientation);
    target.goal.steering = 0.;
    target.goal_op.operation = target.goal_op.NO_OPERATION;
    target.start_op.operation = target.start_op.NO_OPERATION;
    if (load_operation_) {
      target.goal_load.status = target.goal_load.EUR_PALLET;
      if ((task_id_inc_ % 2) == 0) {
	target.goal_op.operation = target.goal_op.LOAD;
        if (load_detect_) {
	  target.goal_op.operation = target.goal_op.LOAD_DETECT;
	}
	if (task_id_inc_ > 0) {
          target.start_op.operation = target.start_op.UNLOAD;
        }
      }
      else {
        target.goal_op.operation = target.goal_op.UNLOAD;
      }
    }
    
    ROS_INFO_STREAM("[PointNClickTargetClientNode] target.goal_op.operation : " << target.goal_op.operation); 
    ROS_INFO_STREAM("[PointNClickTargetClientNode] target.start_op.operation : " << target.start_op.operation); 

    target.robot_id = my_robot_id;
    target.task_id = task_id_inc_++;  // This will anyway be handled by the coordinator.
    target.goal_id = target.task_id;  // Obsolete?

    target.start_earliest = ros::Time::now();

    targets_.push_back(target);
    if (save_targets_) {
      std::string file_name("robot_targets.dat");
      saveRobotTargets(targets_, file_name);
    }

    // TODO - fix the other start times...
    agv_nav_msgs::Task task;
    {
      ros::ServiceClient client;
      if (multiple_vehicles_) {
        ROS_INFO_STREAM("[PointNClickTargetClientNode] topic : " << agv_nav_generic::getRobotTopicName(target.robot_id, "/compute_task"));
        client = nh_.serviceClient<agv_nav_msgs::ComputeTask>(agv_nav_generic::getRobotTopicName(target.robot_id, "/compute_task"));
      } else {
        client = nh_.serviceClient<agv_nav_msgs::ComputeTask>("compute_task");
      }
      agv_nav_msgs::ComputeTask srv;
      
      srv.request.target = target;
      srv.request.start_from_current_state = true;
      
      if (client.call(srv)) {
        ROS_INFO("[PointNClickTargetClientNode] - compute_task successful");
      }
      else
      {
        ROS_ERROR("[PointNClickTargetClientNode] - Failed to call service: compute_task");
        return;
      }
      task = srv.response.task;
      ROS_INFO_STREAM("[PointNClickTargetClientNode] - compute_task return value : " << srv.response.result);
    }

    {
      // Send the task to the coordinator
      ros::ServiceClient client = nh_.serviceClient<agv_nav_msgs::SetTask>("set_task");
      agv_nav_msgs::SetTask srv;
      srv.request.task = task;
      if (client.call(srv)) {
        ROS_INFO("[PointNClickTargetClientNode] - set_task successful");
      }
      else
      {
        ROS_ERROR("[PointNClickTargetClientNode] - Failed to call service: set_task");
        return;
      }
      ROS_INFO_STREAM("[PointNClickTargetClientNode] - set_task return value : " << srv.response.result);
    }	    
  }
    
 };

int main(int argc, char **argv)
{
  ros::init(argc, argv, "point_n_click_target_client");
  ros::NodeHandle params ("~");

  PointNClickTargetClientNode p(params);
  
  ros::spin();
}


