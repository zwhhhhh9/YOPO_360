#ifndef YOPO_RVIZ_PLUGINS_GOAL_TOOL_H
#define YOPO_RVIZ_PLUGINS_GOAL_TOOL_H

#ifndef Q_MOC_RUN
#include <ros/ros.h>
#include <rviz/properties/string_property.h>

#include "pose_tool.h"
#endif

namespace yopo_rviz_plugins
{

class Goal3DTool : public Pose3DTool
{
  Q_OBJECT

public:
  Goal3DTool();
  ~Goal3DTool() override = default;

  void onInitialize() override;

protected:
  void onPoseSet(double x, double y, double z, double yaw) override;

private Q_SLOTS:
  void updateTopic();

private:
  ros::NodeHandle nh_;
  ros::Publisher pub_;
  rviz::StringProperty* topic_property_;
};

}  // namespace yopo_rviz_plugins

#endif
