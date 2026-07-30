#include "flight_status_panel.h"

#include <diagnostic_msgs/DiagnosticStatus.h>
#include <pluginlib/class_list_macros.h>
#include <rviz/config.h>

#include <QFont>
#include <QDockWidget>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMainWindow>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>

namespace
{

const char* kDefaultTopic = "/yopo_net/flight_status";
const char* kStatusName = "YOPO Flight Status";
const char* kMissingValue = "\342\200\224";  // UTF-8 em dash.

}  // namespace

namespace yopo_rviz_plugins
{

FlightStatusPanel::FlightStatusPanel(QWidget* parent)
  : rviz::Panel(parent)
  , has_message_(false)
  , topic_edit_(new QLineEdit(kDefaultTopic))
  , font_size_spin_(new QSpinBox())
  , connection_label_(new QLabel())
  , freshness_timer_(new QTimer(this))
{
  QVBoxLayout* root_layout = new QVBoxLayout();

  QGridLayout* settings_layout = new QGridLayout();
  settings_layout->addWidget(new QLabel("Topic"), 0, 0);
  settings_layout->addWidget(topic_edit_, 0, 1, 1, 3);
  settings_layout->addWidget(new QLabel("Font size"), 1, 0);
  font_size_spin_->setRange(10, 30);
  font_size_spin_->setSuffix(" px");
  font_size_spin_->setValue(16);
  settings_layout->addWidget(font_size_spin_, 1, 1);
  settings_layout->addWidget(connection_label_, 1, 2, 1, 2);
  root_layout->addLayout(settings_layout);

  addGroup(
      root_layout,
      "Flight",
      {
          {"Speed", "speed"},
          {"Cruise target", "cruise_target"},
          {"Acceleration", "acceleration"},
          {"Roll", "roll"},
          {"Pitch", "pitch"},
          {"Yaw", "yaw"},
          {"Tilt", "tilt"},
          {"Altitude", "altitude"},
      });
  addGroup(
      root_layout,
      "Planner",
      {
          {"Leveled depth", "leveled_depth_display"},
          {"Planning horizon", "planning_horizon"},
          {"Planning velocity cap", "planning_velocity_cap"},
          {"Planning accel scale", "planning_acceleration_scale"},
          {"Controller accel hard cap", "controller_acceleration_hard_cap"},
          {"Depth max (clip)", "depth_max"},
          {"Trajectory time", "trajectory_time"},
          {"Selected candidate", "candidate"},
          {"Goal distance", "goal_distance"},
          {"Arrival distance", "arrival_distance"},
      });
  addGroup(
      root_layout,
      "Performance",
      {
          {"Backend", "backend"},
          {"Valid depth", "valid_depth"},
          {"Depth input", "depth_input"},
          {"Replan", "replan"},
          {"Dropped depth", "dropped_depth"},
          {"Depth age", "depth_age"},
          {"Inference", "inference"},
          {"Total", "total"},
      });
  root_layout->addStretch(1);
  setLayout(root_layout);
  setMinimumWidth(280);

  connect(
      topic_edit_, SIGNAL(editingFinished()), this, SLOT(updateTopic()));
  connect(
      font_size_spin_,
      SIGNAL(valueChanged(int)),
      this,
      SLOT(updateFontSize(int)));
  connect(
      this,
      SIGNAL(diagnosticReceived(QStringList, QStringList, int, QString)),
      this,
      SLOT(updateStatus(QStringList, QStringList, int, QString)),
      Qt::QueuedConnection);
  connect(
      freshness_timer_, SIGNAL(timeout()), this, SLOT(checkFreshness()));

  clearValues();
  updateFontSize(font_size_spin_->value());
  setConnectionState("Waiting for data", "#777777");
  updateTopic();
  freshness_timer_->start(250);
  QTimer::singleShot(0, this, SLOT(dockOnRight()));
}

void FlightStatusPanel::addGroup(
    QVBoxLayout* parent_layout,
    const QString& title,
    const std::vector<std::pair<QString, std::string>>& rows)
{
  QGroupBox* group = new QGroupBox(title);
  QGridLayout* layout = new QGridLayout(group);
  layout->setColumnStretch(1, 1);

  for (std::size_t row = 0; row < rows.size(); ++row)
  {
    QLabel* name_label = new QLabel(rows[row].first);
    QLabel* value_label = new QLabel(kMissingValue);
    value_label->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    value_label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(name_label, static_cast<int>(row), 0);
    layout->addWidget(value_label, static_cast<int>(row), 1);
    value_labels_[rows[row].second] = value_label;
    status_labels_.push_back(name_label);
    status_labels_.push_back(value_label);
  }

  parent_layout->addWidget(group);
}

void FlightStatusPanel::load(const rviz::Config& config)
{
  rviz::Panel::load(config);

  QString topic;
  if (config.mapGetString("Topic", &topic))
  {
    topic_edit_->setText(topic);
  }

  int font_size = 16;
  if (config.mapGetInt("Font Size", &font_size))
  {
    font_size_spin_->blockSignals(true);
    font_size_spin_->setValue(font_size);
    font_size_spin_->blockSignals(false);
  }

  updateTopic();
  updateFontSize(font_size_spin_->value());
}

void FlightStatusPanel::save(rviz::Config config) const
{
  rviz::Panel::save(config);
  config.mapSetValue("Topic", topic_edit_->text());
  config.mapSetValue("Font Size", font_size_spin_->value());
}

void FlightStatusPanel::updateTopic()
{
  status_sub_.shutdown();
  has_message_ = false;
  latest_values_.clear();
  clearValues();
  setConnectionState("Waiting for data", "#777777");

  const std::string topic = topic_edit_->text().trimmed().toStdString();
  if (!topic.empty())
  {
    status_sub_ = nh_.subscribe(
        topic, 1, &FlightStatusPanel::diagnosticCallback, this);
  }
  if (sender() != nullptr)
  {
    Q_EMIT configChanged();
  }
}

void FlightStatusPanel::updateFontSize(int pixel_size)
{
  for (QLabel* label : status_labels_)
  {
    QFont font = label->font();
    font.setPixelSize(pixel_size);
    label->setFont(font);
  }

  QFont connection_font = connection_label_->font();
  connection_font.setPixelSize(pixel_size);
  connection_font.setBold(true);
  connection_label_->setFont(connection_font);
  if (sender() != nullptr)
  {
    Q_EMIT configChanged();
  }
}

void FlightStatusPanel::diagnosticCallback(
    const diagnostic_msgs::DiagnosticArray::ConstPtr& msg)
{
  for (const diagnostic_msgs::DiagnosticStatus& status : msg->status)
  {
    if (status.name != kStatusName)
    {
      continue;
    }

    QStringList keys;
    QStringList values;
    for (const diagnostic_msgs::KeyValue& item : status.values)
    {
      keys.push_back(QString::fromStdString(item.key));
      values.push_back(QString::fromStdString(item.value));
    }
    Q_EMIT diagnosticReceived(
        keys,
        values,
        static_cast<int>(status.level),
        QString::fromStdString(status.message));
    return;
  }
}

void FlightStatusPanel::updateStatus(
    QStringList keys, QStringList values, int level, QString message)
{
  latest_values_.clear();
  const int count = qMin(keys.size(), values.size());
  for (int i = 0; i < count; ++i)
  {
    latest_values_[keys[i].toStdString()] = values[i];
  }

  value_labels_["speed"]->setText(number("speed_mps", 2, " m/s"));
  value_labels_["cruise_target"]->setText(
      number("cruise_target_mps", 1, " m/s"));
  value_labels_["acceleration"]->setText(
      number("acceleration_mps2", 2, " m/s\302\262"));
  value_labels_["roll"]->setText(signedNumber("roll_deg", 1, "\302\260"));
  value_labels_["pitch"]->setText(signedNumber("pitch_deg", 1, "\302\260"));
  value_labels_["yaw"]->setText(signedNumber("yaw_deg", 1, "\302\260"));
  const QString actual_tilt = number("tilt_deg", 1, "\302\260");
  const QString tilt_cap =
      number("controller_max_tilt_deg", 1, "\302\260");
  value_labels_["tilt"]->setText(
      actual_tilt == kMissingValue || tilt_cap == kMissingValue
          ? QString(kMissingValue)
          : actual_tilt + " / " + tilt_cap);
  value_labels_["altitude"]->setText(
      pair("altitude_m", 2, "target_altitude_m", 2, " m").replace(" / ", " \342\206\222 "));

  const QString leveled_depth = value("leveled_depth");
  if (leveled_depth == kMissingValue)
  {
    value_labels_["leveled_depth_display"]->setText(kMissingValue);
  }
  else
  {
    value_labels_["leveled_depth_display"]->setText(
        leveled_depth == "0" ? "Off" : "On");
  }
  value_labels_["planning_horizon"]->setText(
      number("planning_horizon_m", 1, " m"));
  QString planning_velocity_cap =
      number("planning_velocity_cap_mps", 1, " m/s");
  if (planning_velocity_cap == kMissingValue)
  {
    // Backward compatibility with publishers predating the explicit name.
    planning_velocity_cap = number("speed_limit_mps", 1, " m/s");
  }
  value_labels_["planning_velocity_cap"]->setText(planning_velocity_cap);
  value_labels_["planning_acceleration_scale"]->setText(
      number("planning_acceleration_scale_mps2", 1, " m/s\302\262"));
  value_labels_["controller_acceleration_hard_cap"]->setText(
      number("controller_acceleration_hard_cap_mps2", 1, " m/s\302\262"));
  value_labels_["depth_max"]->setText(
      number("depth_max_m", 1, " m"));
  value_labels_["trajectory_time"]->setText(
      number("trajectory_time_s", 3, " s"));
  const QString candidate_id = value("candidate_id_network");
  const QString candidate_count = value("candidate_count");
  if (candidate_id == kMissingValue || candidate_count == kMissingValue)
  {
    value_labels_["candidate"]->setText(kMissingValue);
  }
  else if (candidate_id == "-1")
  {
    value_labels_["candidate"]->setText(
        QString("waiting / %1").arg(candidate_count));
  }
  else
  {
    value_labels_["candidate"]->setText(
        QString("net[%1] / %2").arg(candidate_id, candidate_count));
  }
  value_labels_["goal_distance"]->setText(
      number("goal_distance_m", 2, " m"));
  value_labels_["arrival_distance"]->setText(
      number("arrival_distance_m", 2, " m"));
  value_labels_["backend"]->setText(value("inference_backend"));
  const QString valid_depth = number("valid_depth_pct", 1, "%");
  const QString mask_threshold = value("depth_mask_threshold");
  const QString mask_value_min = value("depth_mask_value_min");
  const QString mask_value_max = value("depth_mask_value_max");
  if (valid_depth == kMissingValue || mask_threshold == kMissingValue ||
      mask_value_min == kMissingValue || mask_value_max == kMissingValue)
  {
    value_labels_["valid_depth"]->setText(valid_depth);
  }
  else
  {
    value_labels_["valid_depth"]->setText(
        QString("%1  (mask > %2; uint8 %3..%4)")
            .arg(valid_depth, mask_threshold, mask_value_min, mask_value_max));
  }
  value_labels_["depth_input"]->setText(number("depth_input_hz", 1, " Hz"));
  value_labels_["replan"]->setText(number("replan_hz", 1, " Hz"));
  value_labels_["dropped_depth"]->setText(
      number("dropped_depth_pct", 1, "%"));
  value_labels_["depth_age"]->setText(number("depth_age_ms", 1, " ms"));
  value_labels_["inference"]->setText(number("inference_ms", 2, " ms"));
  value_labels_["total"]->setText(number("total_ms", 2, " ms"));

  last_message_time_ = ros::WallTime::now();
  has_message_ = true;
  if (level >= diagnostic_msgs::DiagnosticStatus::ERROR)
  {
    setConnectionState(message.isEmpty() ? "Error" : message, "#c62828");
  }
  else if (level == diagnostic_msgs::DiagnosticStatus::WARN)
  {
    setConnectionState(message.isEmpty() ? "Warning" : message, "#ef6c00");
  }
  else
  {
    setConnectionState("Live", "#2e7d32");
  }
}

void FlightStatusPanel::checkFreshness()
{
  if (has_message_ &&
      (ros::WallTime::now() - last_message_time_).toSec() > 1.0)
  {
    setConnectionState("Stale", "#ef6c00");
  }
}

void FlightStatusPanel::dockOnRight()
{
  QDockWidget* dock = nullptr;
  QMainWindow* main_window = nullptr;
  QWidget* ancestor = parentWidget();
  while (ancestor != nullptr)
  {
    if (dock == nullptr)
    {
      dock = qobject_cast<QDockWidget*>(ancestor);
    }
    main_window = qobject_cast<QMainWindow*>(ancestor);
    if (main_window != nullptr)
    {
      break;
    }
    ancestor = ancestor->parentWidget();
  }

  if (dock != nullptr && main_window != nullptr)
  {
    dock->setFloating(false);
    main_window->addDockWidget(Qt::RightDockWidgetArea, dock);
    dock->show();
  }
}

void FlightStatusPanel::clearValues()
{
  for (const auto& item : value_labels_)
  {
    item.second->setText(kMissingValue);
  }
}

void FlightStatusPanel::setConnectionState(
    const QString& text, const QString& color)
{
  connection_label_->setText(text);
  connection_label_->setStyleSheet("QLabel { color: " + color + "; }");
}

QString FlightStatusPanel::value(const std::string& key) const
{
  const auto found = latest_values_.find(key);
  return found == latest_values_.end() ? QString(kMissingValue) : found->second;
}

QString FlightStatusPanel::number(
    const std::string& key, int precision, const QString& suffix) const
{
  bool valid = false;
  const double parsed = value(key).toDouble(&valid);
  return valid ? QString::number(parsed, 'f', precision) + suffix
               : QString(kMissingValue);
}

QString FlightStatusPanel::signedNumber(
    const std::string& key, int precision, const QString& suffix) const
{
  bool valid = false;
  const double parsed = value(key).toDouble(&valid);
  if (!valid)
  {
    return kMissingValue;
  }
  const QString sign = parsed >= 0.0 ? "+" : "";
  return sign + QString::number(parsed, 'f', precision) + suffix;
}

QString FlightStatusPanel::pair(
    const std::string& first_key,
    int first_precision,
    const std::string& second_key,
    int second_precision,
    const QString& suffix) const
{
  bool first_valid = false;
  bool second_valid = false;
  const double first = value(first_key).toDouble(&first_valid);
  const double second = value(second_key).toDouble(&second_valid);
  if (!first_valid || !second_valid)
  {
    return kMissingValue;
  }
  return QString::number(first, 'f', first_precision) + " / " +
         QString::number(second, 'f', second_precision) + suffix;
}

}  // namespace yopo_rviz_plugins

PLUGINLIB_EXPORT_CLASS(yopo_rviz_plugins::FlightStatusPanel, rviz::Panel)
