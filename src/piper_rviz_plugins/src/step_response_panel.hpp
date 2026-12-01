// RViz2 panel: run Piper step-response tests in simulation or on the real arm.
//
// Thin UI over piper_step_server (package `piper`), which owns the backend
// (MuJoCo or the real driver) and the step runner incl. its safety watchdog.
// The panel only sends JSON commands on /piper_step/command and displays
// /piper_step/status, /piper_step/log and a live plot.
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include <QJsonObject>

#include <array>
#include <deque>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QSlider;
class QSpinBox;
class QTabWidget;
class QFrame;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QRadioButton;
class QTimer;

namespace piper_rviz_plugins
{

class ResponsePlot;

class StepResponsePanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit StepResponsePanel(QWidget * parent = nullptr);
  ~StepResponsePanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onModeClicked();
  void onConnectClicked();
  void onStartClicked();
  void onStopClicked();
  void onDryRunClicked();
  void onBrowseClicked();
  void onAnswer(bool yes);
  void onDisableMotorsClicked();
  void onExecuteClicked();
  void onCopyCurrentClicked();
  void onZeroGoalClicked();
  void onTabChanged(int index);
  void refresh();   // QTimer, GUI thread

private:
  using Series = std::deque<std::pair<double, double>>;

  void buildUi();
  QWidget * buildStepTab();
  QWidget * buildGoalTab();
  void setGoalDeg(int joint, double deg);
  void publishGoalPreview();
  void setGhostVisible(bool visible);
  bool goalTabActive() const;
  void sendCommand(const QJsonObject & cmd);
  void applyStatus(const QJsonObject & st);
  void updatePlot();
  double nowSec() const;

  // ---- ROS (callbacks may run outside the GUI thread: only store data) ----
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr goal_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr log_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr fb_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_sub_;

  std::mutex mutex_;
  std::string latest_status_;
  bool status_dirty_{false};
  std::vector<std::string> pending_log_;
  std::array<Series, 6> measured_, commanded_;
  double last_status_rx_{-1.0};

  // ---- state from status ----
  QString mode_{"sim"};
  QString backend_{"disconnected"};
  QString run_{"idle"};
  QString current_joint_;
  int prompt_id_{-1};

  // ---- widgets ----
  QLabel * mode_banner_{};
  QRadioButton * sim_radio_{};
  QRadioButton * real_radio_{};
  QLineEdit * can_edit_{};
  QPushButton * connect_btn_{};
  QLabel * backend_label_{};
  QLabel * backend_msg_label_{};
  QLineEdit * config_edit_{};
  QPushButton * browse_btn_{};
  QPushButton * dry_run_btn_{};
  QLineEdit * firmware_edit_{};
  QLineEdit * notes_edit_{};
  QCheckBox * record_check_{};
  QCheckBox * auto_check_{};
  QPushButton * start_btn_{};
  QPushButton * stop_btn_{};
  QFrame * prompt_frame_{};
  QLabel * prompt_label_{};
  QPushButton * yes_btn_{};
  QPushButton * no_btn_{};
  QProgressBar * progress_bar_{};
  QLabel * progress_label_{};
  QComboBox * plot_joint_combo_{};
  ResponsePlot * plot_{};
  QPlainTextEdit * log_view_{};
  QPushButton * disable_btn_{};
  QTimer * timer_{};
  int tick_{0};

  // ---- goal pose tab ----
  QTabWidget * tabs_{};
  std::array<QSlider *, 6> goal_sliders_{};
  std::array<QDoubleSpinBox *, 6> goal_spins_{};
  QSlider * speed_slider_{};
  QSpinBox * speed_spin_{};
  QPushButton * execute_btn_{};
  QPushButton * copy_btn_{};
  QPushButton * zero_btn_{};
  QLabel * goal_hint_label_{};
};

}  // namespace piper_rviz_plugins
