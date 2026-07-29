#include "goal_tool.h"

#include <geometry_msgs/PoseStamped.h>
#include <pluginlib/class_list_macros.h>
#include <tf/transform_datatypes.h>

#include <rviz/display_context.h>

namespace yopo_rviz_plugins
{

Goal3DTool::Goal3DTool()
  : topic_property_(nullptr)
{
  shortcut_key_ = 'n';
  topic_property_ = new rviz::StringProperty(
      "Topic",
      "/yopo/goal_3d",
      "The topic on which to publish 3D navigation goals.",
      getPropertyContainer(),
      SLOT(updateTopic()),
      this);
}

void Goal3DTool::onInitialize()
{
  Pose3DTool::onInitialize();
  setName("3D Nav Goal");
  updateTopic();
}

void Goal3DTool::updateTopic()
{
  pub_ = nh_.advertise<geometry_msgs::PoseStamped>(
      topic_property_->getStdString(), 1);
}

void Goal3DTool::onPoseSet(double x, double y, double z, double yaw)
{
  tf::Quaternion quat;
  quat.setRPY(0.0, 0.0, yaw);

  geometry_msgs::PoseStamped goal;
  goal.header.stamp = ros::Time::now();
  goal.header.frame_id = context_->getFixedFrame().toStdString();
  goal.pose.position.x = x;
  goal.pose.position.y = y;
  goal.pose.position.z = z;
  tf::quaternionTFToMsg(quat, goal.pose.orientation);

  ROS_INFO("Setting YOPO 3D goal: frame=%s, pos=(%.3f, %.3f, %.3f), yaw=%.3f",
           goal.header.frame_id.c_str(), x, y, z, yaw);
  pub_.publish(goal);
}

}  // namespace yopo_rviz_plugins

PLUGINLIB_EXPORT_CLASS(yopo_rviz_plugins::Goal3DTool, rviz::Tool)
