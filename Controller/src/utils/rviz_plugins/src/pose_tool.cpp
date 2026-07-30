#include "pose_tool.h"

#include <cmath>
#include <cstdio>

#include <OGRE/OgrePlane.h>
#include <OGRE/OgreSceneManager.h>
#include <OGRE/OgreSceneNode.h>

#include <QEvent>

#include <rviz/geometry.h>
#include <rviz/ogre_helpers/arrow.h>
#include <rviz/ogre_helpers/movable_text.h>
#include <rviz/viewport_mouse_event.h>

namespace yopo_rviz_plugins
{

Pose3DTool::Pose3DTool()
  : arrow_(nullptr)
  , state_(Position)
  , height_text_node_(nullptr)
  , height_text_(nullptr)
  , font_size_property_(nullptr)
{
  font_size_property_ = new rviz::FloatProperty(
      "Font Size", 0.55f,
      "Z-height text font size.",
      getPropertyContainer(), SLOT(updateFontSize()), this);
  font_size_property_->setMin(0.1f);
  font_size_property_->setMax(3.0f);
}

Pose3DTool::~Pose3DTool()
{
  hideHeightText();
  if (height_text_node_ && height_text_)
    height_text_node_->detachObject(height_text_);
  delete height_text_;
  if (height_text_node_ && scene_manager_)
    scene_manager_->destroySceneNode(height_text_node_);
  clearHeightMarkers();
  delete arrow_;
}

void Pose3DTool::onInitialize()
{
  arrow_ = new rviz::Arrow(
      scene_manager_, nullptr, 2.0f, 0.2f, 0.5f, 0.35f);
  arrow_->setColor(0.0f, 0.85f, 1.0f, 1.0f);
  arrow_->getSceneNode()->setVisible(false);

  height_text_ = new rviz::MovableText(
      "Z: 0.00 m", "Liberation Sans", font_size_property_->getFloat(),
      Ogre::ColourValue(0.0f, 0.1f, 0.2f, 1.0f));
  height_text_->setTextAlignment(
      rviz::MovableText::H_CENTER, rviz::MovableText::V_ABOVE);
  height_text_->showOnTop(true);
  height_text_node_ =
      scene_manager_->getRootSceneNode()->createChildSceneNode();
  height_text_node_->attachObject(height_text_);
  height_text_node_->setVisible(false);
}

void Pose3DTool::activate()
{
  setStatus(
      "Left-drag sets XY/yaw. Hold right button while dragging to adjust height.");
  state_ = Position;
}

void Pose3DTool::deactivate()
{
  clearHeightMarkers();
  hideHeightText();
  if (arrow_)
    arrow_->getSceneNode()->setVisible(false);
}

int Pose3DTool::processMouseEvent(rviz::ViewportMouseEvent& event)
{
  int flags = 0;
  static double initial_z = 0.0;
  static double previous_mouse_y = 0.0;
  static double previous_yaw = 0.0;

  const double z_scale = 50.0;
  const double z_interval = 0.5;
  const Ogre::Quaternion arrow_in_xy_plane(
      Ogre::Radian(Ogre::Math::HALF_PI), Ogre::Vector3::UNIT_Z);

  if (event.leftDown())
  {
    Ogre::Vector3 intersection;
    Ogre::Plane ground_plane(Ogre::Vector3::UNIT_Z, 0.0f);
    if (rviz::getPointOnPlaneFromWindowXY(
            event.viewport, ground_plane, event.x, event.y, intersection))
    {
      pos_ = intersection;
      arrow_->setPosition(pos_);
      updateHeightText();
      state_ = Orientation;
      flags |= Render;
    }
  }
  else if (event.type == QEvent::MouseMove && event.left())
  {
    if (state_ == Orientation)
    {
      Ogre::Vector3 current_pos;
      Ogre::Plane ground_plane(Ogre::Vector3::UNIT_Z, 0.0f);
      if (rviz::getPointOnPlaneFromWindowXY(
              event.viewport, ground_plane, event.x, event.y, current_pos))
      {
        previous_yaw =
            std::atan2(current_pos.y - pos_.y, current_pos.x - pos_.x);
        arrow_->getSceneNode()->setVisible(true);
        arrow_->setOrientation(
            Ogre::Quaternion(
                Ogre::Radian(previous_yaw), Ogre::Vector3::UNIT_Z) *
            arrow_in_xy_plane);
        if (event.right())
        {
          state_ = Height;
          initial_z = pos_.z;
          previous_mouse_y = event.y;
          updateHeightText();
        }
        flags |= Render;
      }
    }

    if (state_ == Height)
    {
      const double dz = event.y - previous_mouse_y;
      previous_mouse_y = event.y;
      pos_.z -= dz / z_scale;
      arrow_->setPosition(pos_);
      updateHeightText();

      clearHeightMarkers();
      const int marker_count = static_cast<int>(
          std::ceil(std::fabs(initial_z - pos_.z) / z_interval));
      const double direction =
          (initial_z - pos_.z > 0.0) ? 1.0 : -1.0;
      for (int i = 0; i < marker_count; ++i)
      {
        auto* marker =
            new rviz::Arrow(scene_manager_, nullptr, 0.5f, 0.1f, 0.0f, 0.1f);
        marker->setColor(0.0f, 0.85f, 1.0f, 1.0f);
        marker->getSceneNode()->setVisible(true);

        Ogre::Vector3 marker_pos = pos_;
        marker_pos.z = initial_z - direction * i * z_interval;
        marker->setPosition(marker_pos);
        marker->setOrientation(
            Ogre::Quaternion(
                Ogre::Radian(previous_yaw), Ogre::Vector3::UNIT_Z) *
            arrow_in_xy_plane);
        height_markers_.push_back(marker);
      }
      flags |= Render;
    }
  }
  else if (event.leftUp())
  {
    if (state_ == Orientation || state_ == Height)
    {
      clearHeightMarkers();
      hideHeightText();
      arrow_->getSceneNode()->setVisible(false);
      onPoseSet(pos_.x, pos_.y, pos_.z, previous_yaw);
      flags |= Finished | Render;
    }
  }

  return flags;
}

void Pose3DTool::clearHeightMarkers()
{
  for (rviz::Arrow* marker : height_markers_)
    delete marker;
  height_markers_.clear();
}

void Pose3DTool::hideHeightText()
{
  if (height_text_node_)
    height_text_node_->setVisible(false);
}

void Pose3DTool::updateHeightText()
{
  if (!height_text_ || !height_text_node_)
    return;

  char caption[64];
  std::snprintf(caption, sizeof(caption), "Z: %.2f m", pos_.z);
  height_text_->setCaption(caption);
  height_text_node_->setPosition(
      pos_ + Ogre::Vector3(0.0f, 0.0f, 0.8f));
  height_text_node_->setVisible(true);
}

void Pose3DTool::updateFontSize()
{
  if (height_text_)
    height_text_->setCharacterHeight(font_size_property_->getFloat());
}

}  // namespace yopo_rviz_plugins
