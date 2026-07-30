#ifndef YOPO_RVIZ_PLUGINS_FLIGHT_STATUS_PANEL_H
#define YOPO_RVIZ_PLUGINS_FLIGHT_STATUS_PANEL_H

#include <map>
#include <string>
#include <vector>

#ifndef Q_MOC_RUN
#include <diagnostic_msgs/DiagnosticArray.h>
#include <ros/ros.h>
#include <rviz/panel.h>
#endif

#include <QString>
#include <QStringList>

class QLabel;
class QLineEdit;
class QSpinBox;
class QTimer;
class QVBoxLayout;
class QWidget;

namespace yopo_rviz_plugins
{

class FlightStatusPanel : public rviz::Panel
{
  Q_OBJECT

public:
  explicit FlightStatusPanel(QWidget* parent = nullptr);
  ~FlightStatusPanel() override = default;

  void load(const rviz::Config& config) override;
  void save(rviz::Config config) const override;

Q_SIGNALS:
  void diagnosticReceived(
      QStringList keys, QStringList values, int level, QString message);

private Q_SLOTS:
  void updateTopic();
  void updateFontSize(int pixel_size);
  void updateStatus(
      QStringList keys, QStringList values, int level, QString message);
  void checkFreshness();
  void dockOnRight();

private:
  void diagnosticCallback(const diagnostic_msgs::DiagnosticArray::ConstPtr& msg);
  void addGroup(
      QVBoxLayout* parent_layout,
      const QString& title,
      const std::vector<std::pair<QString, std::string>>& rows);
  void clearValues();
  void setConnectionState(const QString& text, const QString& color);
  QString value(const std::string& key) const;
  QString number(const std::string& key, int precision, const QString& suffix) const;
  QString signedNumber(
      const std::string& key, int precision, const QString& suffix) const;
  QString pair(
      const std::string& first_key,
      int first_precision,
      const std::string& second_key,
      int second_precision,
      const QString& suffix) const;

  ros::NodeHandle nh_;
  ros::Subscriber status_sub_;
  ros::WallTime last_message_time_;
  bool has_message_;

  QLineEdit* topic_edit_;
  QSpinBox* font_size_spin_;
  QLabel* connection_label_;
  QTimer* freshness_timer_;

  std::map<std::string, QLabel*> value_labels_;
  std::vector<QLabel*> status_labels_;
  std::map<std::string, QString> latest_values_;
};

}  // namespace yopo_rviz_plugins

#endif
