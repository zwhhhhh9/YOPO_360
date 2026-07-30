#ifndef YOPO_RVIZ_PLUGINS_POSE_TOOL_H
#define YOPO_RVIZ_PLUGINS_POSE_TOOL_H

#include <vector>

#include <OGRE/OgreVector3.h>

#include <ros/ros.h>
#include <rviz/properties/float_property.h>
#include <rviz/tool.h>

namespace Ogre
{
class SceneNode;
}

namespace rviz
{
class Arrow;
class MovableText;
}

namespace yopo_rviz_plugins
{

class Pose3DTool : public rviz::Tool
{
  Q_OBJECT

public:
  Pose3DTool();
  ~Pose3DTool() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  int processMouseEvent(rviz::ViewportMouseEvent& event) override;

protected:
  virtual void onPoseSet(double x, double y, double z, double yaw) = 0;

private:
  enum State
  {
    Position,
    Orientation,
    Height
  };

  void clearHeightMarkers();
  void hideHeightText();
  void updateHeightText();

private Q_SLOTS:
  void updateFontSize();

private:
  rviz::Arrow* arrow_;
  std::vector<rviz::Arrow*> height_markers_;
  State state_;
  Ogre::Vector3 pos_;
  Ogre::SceneNode* height_text_node_;
  rviz::MovableText* height_text_;
  rviz::FloatProperty* font_size_property_;
};

}  // namespace yopo_rviz_plugins

#endif
