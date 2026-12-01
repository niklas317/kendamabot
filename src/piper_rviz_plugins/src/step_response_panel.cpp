#include "step_response_panel.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/display_group.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QRadioButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QTabWidget>
#include <QTimer>
#include <QVBoxLayout>

#include <chrono>
#include <cmath>

#include "response_plot.hpp"

namespace piper_rviz_plugins
{

namespace
{
const char * kJoints[6] = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
constexpr double kKeepSeconds = 12.0;
// URDF joint limits [rad], same as piper/joint_utils.py JOINT_LIMITS (firmware >= S-V1.6-3)
constexpr double kLimitsRad[6][2] = {
  {-2.618, 2.618}, {0.0, 3.14}, {-2.967, 0.0}, {-1.745, 1.745}, {-1.22, 1.22}, {-2.0944, 2.0944}};
const char * kGhostDisplay = "Goal (ghost)";

void trim(std::deque<std::pair<double, double>> & s, double now)
{
  while (!s.empty() && s.front().first < now - kKeepSeconds) {
    s.pop_front();
  }
}
}  // namespace

StepResponsePanel::StepResponsePanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  buildUi();
}

StepResponsePanel::~StepResponsePanel()
{
  if (timer_) {
    timer_->stop();
  }
}

double StepResponsePanel::nowSec() const
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
}

// --------------------------------------------------------------------------- UI
void StepResponsePanel::buildUi()
{
  // Everything lives in a scroll area so the panel stays usable in small docks.
  auto * outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto * scroll = new QScrollArea;
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  auto * content = new QWidget;
  scroll->setWidget(content);
  outer->addWidget(scroll);
  auto * root = new QVBoxLayout(content);
  root->setContentsMargins(4, 4, 4, 4);
  root->setSpacing(4);

  // ---- mode banner + switch ----
  mode_banner_ = new QLabel;
  mode_banner_->setAlignment(Qt::AlignCenter);
  mode_banner_->setMinimumHeight(28);
  root->addWidget(mode_banner_);

  auto * conn_box = new QGroupBox(tr("Mode / connection"));
  auto * conn = new QVBoxLayout(conn_box);
  auto * mode_row = new QHBoxLayout;
  sim_radio_ = new QRadioButton(tr("Simulation"));
  sim_radio_->setToolTip(tr("MuJoCo stand-in for the driver (same topics)"));
  real_radio_ = new QRadioButton(tr("Real robot"));
  auto * group = new QButtonGroup(this);
  group->addButton(sim_radio_);
  group->addButton(real_radio_);
  sim_radio_->setChecked(true);
  mode_row->addWidget(sim_radio_);
  mode_row->addWidget(real_radio_);
  mode_row->addStretch();
  mode_row->addWidget(new QLabel(tr("CAN:")));
  can_edit_ = new QLineEdit("can0");
  can_edit_->setMaximumWidth(70);
  can_edit_->setToolTip(tr("CAN interface of the real arm (must be up: legacy/can_activate.sh)"));
  mode_row->addWidget(can_edit_);
  connect_btn_ = new QPushButton(tr("Connect"));
  connect_btn_->setToolTip(tr("Start (or attach to) the backend of the selected mode:\n"
    "SIM: MuJoCo stand-in\nREAL: piper driver (start_single_piper_step_test.launch.py)"));
  mode_row->addWidget(connect_btn_);
  conn->addLayout(mode_row);
  backend_label_ = new QLabel;
  conn->addWidget(backend_label_);
  backend_msg_label_ = new QLabel;
  backend_msg_label_->setWordWrap(true);
  backend_msg_label_->setStyleSheet("color: gray;");
  conn->addWidget(backend_msg_label_);
  root->addWidget(conn_box);
  connect(sim_radio_, &QRadioButton::clicked, this, &StepResponsePanel::onModeClicked);
  connect(real_radio_, &QRadioButton::clicked, this, &StepResponsePanel::onModeClicked);
  connect(connect_btn_, &QPushButton::clicked, this, &StepResponsePanel::onConnectClicked);

  // ---- tabs: step test / goal pose ----
  tabs_ = new QTabWidget;
  tabs_->addTab(buildStepTab(), tr("Step test"));
  tabs_->addTab(buildGoalTab(), tr("Goal pose"));
  root->addWidget(tabs_);
  connect(tabs_, &QTabWidget::currentChanged, this, &StepResponsePanel::onTabChanged);

  // ---- STOP (shared by both tabs) ----
  stop_btn_ = new QPushButton(tr("STOP  (hold position)"));
  stop_btn_->setMinimumHeight(36);
  stop_btn_->setStyleSheet(
    "QPushButton { background: #c62828; color: white; font-weight: bold; }"
    "QPushButton:disabled { background: #7a4a4a; color: #ddd; }");
  stop_btn_->setToolTip(tr("Abort the run / move: the arm holds its current position.\n"
    "In an emergency use the hardware e-stop!"));
  root->addWidget(stop_btn_);
  connect(stop_btn_, &QPushButton::clicked, this, &StepResponsePanel::onStopClicked);

  // ---- operator prompt ----
  prompt_frame_ = new QFrame;
  prompt_frame_->setFrameShape(QFrame::StyledPanel);
  prompt_frame_->setStyleSheet("QFrame { background: #fff3c4; } QLabel { color: black; }");
  auto * prompt_lay = new QVBoxLayout(prompt_frame_);
  prompt_label_ = new QLabel;
  prompt_label_->setWordWrap(true);
  prompt_label_->setStyleSheet("font-weight: bold;");
  prompt_lay->addWidget(prompt_label_);
  auto * ans_row = new QHBoxLayout;
  yes_btn_ = new QPushButton(tr("Yes"));
  no_btn_ = new QPushButton(tr("No"));
  ans_row->addWidget(yes_btn_);
  ans_row->addWidget(no_btn_);
  prompt_lay->addLayout(ans_row);
  prompt_frame_->hide();
  root->addWidget(prompt_frame_);
  connect(yes_btn_, &QPushButton::clicked, this, [this]() {onAnswer(true);});
  connect(no_btn_, &QPushButton::clicked, this, [this]() {onAnswer(false);});

  // ---- progress ----
  progress_bar_ = new QProgressBar;
  progress_bar_->setFormat("%v / %m steps");
  progress_bar_->setRange(0, 1);
  progress_bar_->setValue(0);
  root->addWidget(progress_bar_);
  progress_label_ = new QLabel;
  progress_label_->setWordWrap(true);
  root->addWidget(progress_label_);

  // ---- plot + log (resizable) ----
  auto * split = new QSplitter(Qt::Vertical);
  auto * plot_w = new QWidget;
  auto * plot_lay = new QVBoxLayout(plot_w);
  plot_lay->setContentsMargins(0, 0, 0, 0);
  auto * plot_row = new QHBoxLayout;
  plot_row->addWidget(new QLabel(tr("Plot:")));
  plot_joint_combo_ = new QComboBox;
  plot_joint_combo_->addItem(tr("auto (tested joint)"));
  for (const char * j : kJoints) {
    plot_joint_combo_->addItem(j);
  }
  plot_row->addWidget(plot_joint_combo_);
  plot_row->addStretch();
  plot_lay->addLayout(plot_row);
  plot_ = new ResponsePlot;
  plot_w->setMinimumHeight(180);
  plot_lay->addWidget(plot_, 1);
  split->addWidget(plot_w);
  log_view_ = new QPlainTextEdit;
  log_view_->setReadOnly(true);
  log_view_->setMaximumBlockCount(2000);
  log_view_->setLineWrapMode(QPlainTextEdit::NoWrap);
  QFont mono("Monospace");
  mono.setStyleHint(QFont::TypeWriter);
  log_view_->setFont(mono);
  log_view_->setMinimumHeight(120);
  split->addWidget(log_view_);
  split->setStretchFactor(0, 1);
  split->setStretchFactor(1, 1);
  root->addWidget(split, 1);

  // ---- real-robot utility ----
  disable_btn_ = new QPushButton(tr("Disable motors..."));
  disable_btn_->setToolTip(tr("REAL only: disable all joint motors. The arm goes limp!"));
  root->addWidget(disable_btn_);
  connect(disable_btn_, &QPushButton::clicked, this,
    &StepResponsePanel::onDisableMotorsClicked);

  applyStatus(QJsonObject());   // initial (server unknown) state
}

QWidget * StepResponsePanel::buildStepTab()
{
  auto * page = new QWidget;
  auto * lay = new QVBoxLayout(page);
  lay->setContentsMargins(2, 2, 2, 2);
  auto * test_box = new QWidget;
  auto * form = new QFormLayout(test_box);
  form->setContentsMargins(0, 0, 0, 0);
  auto * cfg_row = new QHBoxLayout;
  config_edit_ = new QLineEdit;
  config_edit_->setPlaceholderText(tr("default: piper/config/step_tests.yaml"));
  browse_btn_ = new QPushButton(tr("..."));
  browse_btn_->setMaximumWidth(30);
  dry_run_btn_ = new QPushButton(tr("Dry run"));
  dry_run_btn_->setToolTip(tr("Validate the matrix and print the schedule (moves nothing)"));
  cfg_row->addWidget(config_edit_, 1);
  cfg_row->addWidget(browse_btn_);
  cfg_row->addWidget(dry_run_btn_);
  form->addRow(tr("Config:"), cfg_row);
  auto * meta_row = new QHBoxLayout;
  firmware_edit_ = new QLineEdit;
  firmware_edit_->setPlaceholderText(tr("REAL: e.g. S-V1.6-3"));
  notes_edit_ = new QLineEdit;
  notes_edit_->setPlaceholderText(tr("notes (metadata)"));
  meta_row->addWidget(firmware_edit_, 1);
  meta_row->addWidget(notes_edit_, 2);
  form->addRow(tr("Firmware:"), meta_row);
  auto * opt_row = new QHBoxLayout;
  record_check_ = new QCheckBox(tr("Record bag"));
  record_check_->setChecked(true);
  auto_check_ = new QCheckBox(tr("Auto-confirm (sim only)"));
  opt_row->addWidget(record_check_);
  opt_row->addWidget(auto_check_);
  opt_row->addStretch();
  form->addRow(opt_row);
  lay->addWidget(test_box);
  start_btn_ = new QPushButton(tr("Start"));
  start_btn_->setMinimumHeight(36);
  lay->addWidget(start_btn_);
  lay->addStretch();
  connect(browse_btn_, &QPushButton::clicked, this, &StepResponsePanel::onBrowseClicked);
  connect(dry_run_btn_, &QPushButton::clicked, this, &StepResponsePanel::onDryRunClicked);
  connect(start_btn_, &QPushButton::clicked, this, &StepResponsePanel::onStartClicked);
  return page;
}

QWidget * StepResponsePanel::buildGoalTab()
{
  auto * page = new QWidget;
  auto * lay = new QVBoxLayout(page);
  lay->setContentsMargins(2, 2, 2, 2);
  auto * grid = new QGridLayout;
  for (int j = 0; j < 6; ++j) {
    const double lo = kLimitsRad[j][0] * 180.0 / M_PI, hi = kLimitsRad[j][1] * 180.0 / M_PI;
    auto * slider = new QSlider(Qt::Horizontal);
    slider->setRange(static_cast<int>(std::ceil(lo * 10)), static_cast<int>(std::floor(hi * 10)));
    auto * spin = new QDoubleSpinBox;
    spin->setRange(lo, hi);
    spin->setDecimals(1);
    spin->setSingleStep(0.5);
    spin->setSuffix(QString::fromUtf8(" °"));
    spin->setKeyboardTracking(false);
    goal_sliders_[j] = slider;
    goal_spins_[j] = spin;
    grid->addWidget(new QLabel(kJoints[j]), j, 0);
    grid->addWidget(slider, j, 1);
    grid->addWidget(spin, j, 2);
    connect(slider, &QSlider::valueChanged, this, [this, j](int v) {
        QSignalBlocker b(goal_spins_[j]);
        goal_spins_[j]->setValue(v / 10.0);
      });
    connect(spin, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this, j](double v) {
        QSignalBlocker b(goal_sliders_[j]);
        goal_sliders_[j]->setValue(static_cast<int>(std::lround(v * 10.0)));
      });
  }
  grid->setColumnStretch(1, 1);
  lay->addLayout(grid);

  auto * preset_row = new QHBoxLayout;
  copy_btn_ = new QPushButton(tr("Copy current pose"));
  copy_btn_->setToolTip(tr("Set the goal to the measured pose of the arm"));
  zero_btn_ = new QPushButton(tr("Zero pose"));
  zero_btn_->setToolTip(tr("All joints 0 (the folded rest pose)"));
  preset_row->addWidget(copy_btn_);
  preset_row->addWidget(zero_btn_);
  preset_row->addStretch();
  lay->addLayout(preset_row);

  auto * speed_row = new QHBoxLayout;
  speed_row->addWidget(new QLabel(tr("Speed:")));
  speed_slider_ = new QSlider(Qt::Horizontal);
  speed_slider_->setRange(1, 100);
  speed_spin_ = new QSpinBox;
  speed_spin_->setRange(1, 100);
  speed_spin_->setSuffix(" %");
  speed_spin_->setToolTip(tr("MotionCtrl_2 speed rate of the arm"));
  speed_row->addWidget(speed_slider_, 1);
  speed_row->addWidget(speed_spin_);
  lay->addLayout(speed_row);
  connect(speed_slider_, &QSlider::valueChanged, speed_spin_, &QSpinBox::setValue);
  connect(speed_spin_, qOverload<int>(&QSpinBox::valueChanged), speed_slider_,
    &QSlider::setValue);
  speed_spin_->setValue(10);

  goal_hint_label_ = new QLabel(tr("The transparent robot in the 3D view shows the goal."));
  goal_hint_label_->setWordWrap(true);
  goal_hint_label_->setStyleSheet("color: gray;");
  lay->addWidget(goal_hint_label_);

  execute_btn_ = new QPushButton(tr("Move to goal"));
  execute_btn_->setMinimumHeight(36);
  lay->addWidget(execute_btn_);
  lay->addStretch();

  connect(copy_btn_, &QPushButton::clicked, this, &StepResponsePanel::onCopyCurrentClicked);
  connect(zero_btn_, &QPushButton::clicked, this, &StepResponsePanel::onZeroGoalClicked);
  connect(execute_btn_, &QPushButton::clicked, this, &StepResponsePanel::onExecuteClicked);
  return page;
}

// --------------------------------------------------------------------------- ROS
void StepResponsePanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();

  cmd_pub_ = node_->create_publisher<std_msgs::msg::String>("/piper_step/command", 10);
  // goal preview for the ghost robot (robot_state_publisher with frame_prefix goal/)
  goal_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
    "/piper_step/goal_joint_states", 10);
  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/piper_step/status", rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lk(mutex_);
      latest_status_ = msg->data;
      status_dirty_ = true;
      last_status_rx_ = nowSec();
    });
  log_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/piper_step/log", rclcpp::QoS(100),
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lk(mutex_);
      pending_log_.push_back(msg->data);
    });
  auto store = [this](const sensor_msgs::msg::JointState & msg, std::array<Series, 6> & dst) {
      const double now = nowSec();
      std::lock_guard<std::mutex> lk(mutex_);
      for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
        for (int j = 0; j < 6; ++j) {
          if (msg.name[i] == kJoints[j]) {
            dst[j].emplace_back(now, msg.position[i] * 180.0 / M_PI);
            trim(dst[j], now);
          }
        }
      }
    };
  fb_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states_single", rclcpp::SensorDataQoS(),
    [this, store](sensor_msgs::msg::JointState::ConstSharedPtr msg) {store(*msg, measured_);});
  cmd_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_ctrl_single", rclcpp::QoS(10),
    [this, store](sensor_msgs::msg::JointState::ConstSharedPtr msg) {store(*msg, commanded_);});

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &StepResponsePanel::refresh);
  // stop touching ROS / the display tree as soon as RViz starts shutting down
  connect(qApp, &QCoreApplication::aboutToQuit, timer_, &QTimer::stop);
  timer_->start(50);
}

void StepResponsePanel::sendCommand(const QJsonObject & cmd)
{
  if (!cmd_pub_) {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = QJsonDocument(cmd).toJson(QJsonDocument::Compact).toStdString();
  cmd_pub_->publish(msg);
}

void StepResponsePanel::refresh()
{
  std::string status;
  std::vector<std::string> logs;
  bool dirty = false;
  double last_rx;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    dirty = status_dirty_;
    status_dirty_ = false;
    status = latest_status_;
    logs.swap(pending_log_);
    last_rx = last_status_rx_;
  }
  for (const auto & line : logs) {
    const QString l = QString::fromStdString(line);
    if (l.startsWith("ERROR")) {
      log_view_->appendHtml("<span style='color:#e53935'>" + l.toHtmlEscaped() + "</span>");
    } else {
      log_view_->appendPlainText(l);
    }
  }
  if (!logs.empty()) {
    log_view_->verticalScrollBar()->setValue(log_view_->verticalScrollBar()->maximum());
  }
  const bool server_alive = last_rx > 0 && nowSec() - last_rx < 2.0;
  if (dirty && server_alive) {
    applyStatus(QJsonDocument::fromJson(QByteArray::fromStdString(status)).object());
  } else if (!server_alive) {
    applyStatus(QJsonObject());
  }
  updatePlot();

  ++tick_;
  if (tick_ % 2 == 0 && goalTabActive()) {
    publishGoalPreview();   // 10 Hz
  }
  // Displays are loaded after the panel: apply the ghost visibility a few times during the
  // first seconds only (touching the display tree periodically is unsafe during shutdown).
  if (tick_ <= 100 && tick_ % 20 == 0) {
    setGhostVisible(goalTabActive());
  }
}

// ----------------------------------------------------------------------- status
void StepResponsePanel::applyStatus(const QJsonObject & st)
{
  const bool server = !st.isEmpty();
  mode_ = st.value("mode").toString(mode_);
  backend_ = server ? st.value("backend").toString() : QString("no server");
  run_ = server ? st.value("run").toString() : QString("idle");
  const QJsonObject prog = st.value("progress").toObject();
  current_joint_ = prog.value("joint").toString(current_joint_);

  const bool real = mode_ == "real";
  const bool running = run_ == "running";
  const bool connected = backend_ == "connected";

  // mode banner + radios (reflect server state, never echo back)
  {
    QSignalBlocker b1(sim_radio_), b2(real_radio_);
    sim_radio_->setChecked(!real);
    real_radio_->setChecked(real);
  }
  if (!server) {
    mode_banner_->setText(tr("piper_step_server not running"));
    mode_banner_->setStyleSheet("background:#555; color:white; font-weight:bold;");
  } else if (real) {
    mode_banner_->setText(tr("MODE: REAL ROBOT"));
    mode_banner_->setStyleSheet(
      "background:#c62828; color:white; font-weight:bold; font-size:14px;");
  } else {
    mode_banner_->setText(tr("MODE: SIMULATION"));
    mode_banner_->setStyleSheet(
      "background:#1565c0; color:white; font-weight:bold; font-size:14px;");
  }
  sim_radio_->setEnabled(server && !running);
  real_radio_->setEnabled(server && !running);

  // connection
  static const QMap<QString, QString> colors{
    {"connected", "#2e7d32"}, {"connecting", "#ef6c00"}, {"lost", "#ef6c00"},
    {"error", "#c62828"}, {"disconnected", "gray"}, {"no server", "gray"}};
  QString text = backend_;
  if (connected) {
    const double age = st.value("feedback_age").toDouble(-1);
    if (age >= 0) {
      text += QString("  (feedback %1 ms)").arg(age * 1000.0, 0, 'f', 0);
    }
    if (real && st.contains("arm_ok") && !st.value("arm_ok").isNull()) {
      text += st.value("arm_ok").toBool() ? "  arm OK" :
        "  arm: " + st.value("arm_msg").toString();
    }
  }
  backend_label_->setText(QString("<b style='color:%1'>&#9679;</b> %2")
    .arg(colors.value(backend_, "gray"), text.toHtmlEscaped()));
  backend_msg_label_->setText(st.value("backend_msg").toString());
  const bool can_connect = backend_ == "disconnected" || backend_ == "error";
  connect_btn_->setText(can_connect ? tr("Connect") : tr("Disconnect"));
  connect_btn_->setEnabled(server && !running && backend_ != "connecting");
  can_edit_->setEnabled(real && can_connect);
  if (config_edit_->placeholderText().startsWith("default") && st.contains("config")) {
    config_edit_->setPlaceholderText(st.value("config").toString());
  }

  // test inputs
  for (QWidget * w : std::initializer_list<QWidget *>{config_edit_, browse_btn_, notes_edit_,
      record_check_})
  {
    w->setEnabled(!running);
  }
  firmware_edit_->setEnabled(real && !running);
  auto_check_->setEnabled(!real && !running);
  dry_run_btn_->setEnabled(server);

  // run controls
  const bool firmware_ok = !real || !firmware_edit_->text().trimmed().isEmpty();
  start_btn_->setEnabled(server && connected && !running && firmware_ok);
  start_btn_->setText(real ? tr("Start REAL run") : tr("Start SIM run"));
  start_btn_->setToolTip(!connected ? tr("Connect first") :
    (!firmware_ok ? tr("Enter the firmware version") : QString()));
  start_btn_->setStyleSheet(real ?
    "QPushButton:enabled { background:#ef6c00; color:white; font-weight:bold; }" :
    "QPushButton:enabled { background:#2e7d32; color:white; font-weight:bold; }");
  stop_btn_->setEnabled(server && running);
  execute_btn_->setEnabled(server && connected && !running);
  execute_btn_->setText(real ? tr("Move REAL arm to goal") : tr("Move to goal (sim)"));
  execute_btn_->setToolTip(!connected ? tr("Connect first") : QString());
  execute_btn_->setStyleSheet(start_btn_->styleSheet());
  for (int j = 0; j < 6; ++j) {
    goal_sliders_[j]->setEnabled(!running);
    goal_spins_[j]->setEnabled(!running);
  }
  copy_btn_->setEnabled(!running);
  zero_btn_->setEnabled(!running);
  speed_slider_->setEnabled(!running);
  speed_spin_->setEnabled(!running);
  tabs_->tabBar()->setEnabled(!running);   // no tab switching during a run
  disable_btn_->setVisible(real);
  disable_btn_->setEnabled(server && real && connected && !running);

  // prompt
  const QJsonObject prompt = st.value("prompt").toObject();
  if (!prompt.isEmpty()) {
    prompt_id_ = prompt.value("id").toInt(-1);
    prompt_label_->setText(prompt.value("text").toString());
    const bool proceed = prompt.value("kind").toString() == "proceed";
    yes_btn_->setText(proceed ? tr("Go") : tr("Yes"));
    no_btn_->setText(proceed ? tr("Stop here") : tr("No"));
    prompt_frame_->show();
  } else {
    prompt_id_ = -1;
    prompt_frame_->hide();
  }

  // progress
  const int total = prog.value("total").toInt(0);
  const bool goto_kind = prog.value("kind").toString() == "goto";
  progress_bar_->setFormat(goto_kind ? QString("goto %v / %m") : QString("%v / %m steps"));
  progress_bar_->setRange(0, std::max(total, 1));
  progress_bar_->setValue(prog.value("completed").toInt(0));
  QString ptxt = QString("<b>%1</b>").arg(run_);
  if (prog.contains("phase")) {
    ptxt += " · " + prog.value("phase").toString();
  }
  if (goto_kind && prog.contains("joint")) {
    ptxt += QString(" · goto (max travel on %1) @ %2%").arg(prog.value("joint").toString())
      .arg(prog.value("speed_pct").toInt());
  } else if (prog.contains("group")) {
    ptxt += QString(" · group %1/%2 · %3 @ %4% · step %5/%6")
      .arg(prog.value("group").toInt() + 1).arg(prog.value("n_groups").toInt())
      .arg(prog.value("joint").toString()).arg(prog.value("speed_pct").toInt())
      .arg(prog.value("step").toInt()).arg(prog.value("n_steps").toInt());
  }
  if (!prog.value("reason").toString().isEmpty()) {
    ptxt += "<br><span style='color:#e53935'>" +
      prog.value("reason").toString().toHtmlEscaped() + "</span>";
  }
  if (!prog.value("out_dir").toString().isEmpty() && !running) {
    ptxt += "<br>data: " + prog.value("out_dir").toString().toHtmlEscaped();
  }
  progress_label_->setText(server ? ptxt : QString());
}

void StepResponsePanel::updatePlot()
{
  int j = plot_joint_combo_->currentIndex() - 1;
  if (j < 0) {
    j = 5;   // default joint6 until a test reports its joint
    for (int k = 0; k < 6; ++k) {
      if (current_joint_ == kJoints[k]) {
        j = k;
      }
    }
  }
  Series meas, cmd;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    meas = measured_[j];
    cmd = commanded_[j];
  }
  plot_->setData(meas, cmd, nowSec(), QString("%1 [deg]").arg(kJoints[j]));
}

// ---------------------------------------------------------------------- actions
void StepResponsePanel::onModeClicked()
{
  const QString wanted = real_radio_->isChecked() ? "real" : "sim";
  if (wanted == mode_) {
    return;
  }
  if (wanted == "real") {
    const auto r = QMessageBox::warning(this, tr("Switch to REAL robot"),
        tr("Switch to the REAL robot?\n\n"
        "The simulation backend will be stopped. Before connecting make sure the arm is "
        "clamped, the workspace is clear and the e-stop is within reach.\n\n"
        "See docs/step_response_procedure.md."),
        QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
    if (r != QMessageBox::Yes) {
      QSignalBlocker b1(sim_radio_), b2(real_radio_);
      sim_radio_->setChecked(true);
      return;
    }
  }
  QJsonObject c{{"cmd", "set_mode"}, {"mode", wanted}};
  sendCommand(c);
}

void StepResponsePanel::onConnectClicked()
{
  if (connect_btn_->text() == tr("Connect")) {
    sendCommand(QJsonObject{{"cmd", "connect"}, {"can_port", can_edit_->text().trimmed()}});
  } else {
    sendCommand(QJsonObject{{"cmd", "disconnect"}});
  }
}

void StepResponsePanel::onStartClicked()
{
  const bool real = mode_ == "real";
  if (real) {
    const auto r = QMessageBox::warning(this, tr("Start on the REAL robot"),
        tr("Run the step test on the REAL arm?\n\nConfig: %1\nFirmware: %2\n\n"
        "The arm will be enabled and moved. Keep the e-stop within reach. "
        "STOP in this panel holds the position; it does not cut power.")
        .arg(config_edit_->text().isEmpty() ? config_edit_->placeholderText() :
        config_edit_->text(), firmware_edit_->text()),
        QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
    if (r != QMessageBox::Yes) {
      return;
    }
  }
  QJsonObject c{
    {"cmd", "start"},
    {"config", config_edit_->text().trimmed()},
    {"firmware", firmware_edit_->text().trimmed()},
    {"notes", notes_edit_->text()},
    {"record", record_check_->isChecked()},
    {"auto_confirm", !real && auto_check_->isChecked()},
  };
  sendCommand(c);
}

void StepResponsePanel::onStopClicked()
{
  sendCommand(QJsonObject{{"cmd", "stop"}});
}

void StepResponsePanel::onDryRunClicked()
{
  sendCommand(QJsonObject{{"cmd", "dry_run"}, {"config", config_edit_->text().trimmed()}});
}

void StepResponsePanel::onBrowseClicked()
{
  const QString start = config_edit_->text().isEmpty() ? config_edit_->placeholderText() :
    config_edit_->text();
  const QString f = QFileDialog::getOpenFileName(this, tr("Step test config"), start,
      tr("YAML (*.yaml *.yml)"));
  if (!f.isEmpty()) {
    config_edit_->setText(f);
    Q_EMIT configChanged();
  }
}

void StepResponsePanel::onAnswer(bool yes)
{
  if (prompt_id_ < 0) {
    return;
  }
  sendCommand(QJsonObject{{"cmd", "answer"}, {"id", prompt_id_}, {"yes", yes}});
  prompt_frame_->hide();   // reappears if the server still waits
}

void StepResponsePanel::onDisableMotorsClicked()
{
  const auto r = QMessageBox::critical(this, tr("Disable motors"),
      tr("Disable all joint motors?\n\nThe arm will go LIMP and fall under gravity unless it "
      "rests on its support or is held by hand."),
      QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
  if (r == QMessageBox::Yes) {
    sendCommand(QJsonObject{{"cmd", "disable_motors"}});
  }
}

// ------------------------------------------------------------------ goal pose
bool StepResponsePanel::goalTabActive() const
{
  return tabs_ && tabs_->currentIndex() == 1;
}

void StepResponsePanel::setGoalDeg(int joint, double deg)
{
  goal_spins_[joint]->setValue(deg);   // clamps to the limits, syncs the slider
}

void StepResponsePanel::publishGoalPreview()
{
  if (!goal_pub_) {
    return;
  }
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = node_->get_clock()->now();
  for (int j = 0; j < 6; ++j) {
    msg.name.push_back(kJoints[j]);
    msg.position.push_back(goal_spins_[j]->value() * M_PI / 180.0);
  }
  msg.name.push_back("joint7");
  msg.position.push_back(0.0);
  msg.name.push_back("joint8");
  msg.position.push_back(0.0);
  goal_pub_->publish(msg);
}

void StepResponsePanel::setGhostVisible(bool visible)
{
  if (!getDisplayContext()) {
    return;
  }
  auto * group = getDisplayContext()->getRootDisplayGroup();
  for (int i = 0; group && i < group->numDisplays(); ++i) {
    auto * d = group->getDisplayAt(i);
    if (d && d->getName() == kGhostDisplay && d->isEnabled() != visible) {
      d->setEnabled(visible);
    }
  }
}

void StepResponsePanel::onTabChanged(int)
{
  setGhostVisible(goalTabActive());
  if (goalTabActive()) {
    publishGoalPreview();
  }
}

void StepResponsePanel::onCopyCurrentClicked()
{
  std::lock_guard<std::mutex> lk(mutex_);
  bool any = false;
  for (int j = 0; j < 6; ++j) {
    if (!measured_[j].empty()) {
      setGoalDeg(j, measured_[j].back().second);
      any = true;
    }
  }
  if (!any) {
    log_view_->appendPlainText(tr("No feedback yet - connect first."));
  }
}

void StepResponsePanel::onZeroGoalClicked()
{
  for (int j = 0; j < 6; ++j) {
    setGoalDeg(j, 0.0);
  }
}

void StepResponsePanel::onExecuteClicked()
{
  QJsonArray goal;
  for (int j = 0; j < 6; ++j) {
    goal.append(goal_spins_[j]->value() * M_PI / 180.0);
  }
  // The server asks for confirmation (and enables the arm) on the real robot.
  sendCommand(QJsonObject{
      {"cmd", "goto"}, {"goal", goal}, {"speed_pct", speed_spin_->value()},
      {"config", config_edit_->text().trimmed()}});
}

// ---------------------------------------------------------------- persistence
void StepResponsePanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("config_path", config_edit_->text());
  config.mapSetValue("can_port", can_edit_->text());
  config.mapSetValue("firmware", firmware_edit_->text());
  config.mapSetValue("record", record_check_->isChecked());
  config.mapSetValue("auto_confirm", auto_check_->isChecked());
  config.mapSetValue("tab", tabs_->currentIndex());
  config.mapSetValue("goto_speed", speed_spin_->value());
  QStringList goal;
  for (auto * s : goal_spins_) {
    goal << QString::number(s->value(), 'f', 1);
  }
  config.mapSetValue("goal_deg", goal.join(","));
}

void StepResponsePanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString s;
  bool b;
  if (config.mapGetString("config_path", &s)) {config_edit_->setText(s);}
  if (config.mapGetString("can_port", &s) && !s.isEmpty()) {can_edit_->setText(s);}
  if (config.mapGetString("firmware", &s)) {firmware_edit_->setText(s);}
  if (config.mapGetBool("record", &b)) {record_check_->setChecked(b);}
  if (config.mapGetBool("auto_confirm", &b)) {auto_check_->setChecked(b);}
  int i;
  if (config.mapGetInt("tab", &i)) {tabs_->setCurrentIndex(i);}
  if (config.mapGetInt("goto_speed", &i)) {speed_spin_->setValue(i);}
  if (config.mapGetString("goal_deg", &s)) {
    const QStringList parts = s.split(",");
    for (int j = 0; j < 6 && j < parts.size(); ++j) {
      setGoalDeg(j, parts[j].toDouble());
    }
  }
}

}  // namespace piper_rviz_plugins

PLUGINLIB_EXPORT_CLASS(piper_rviz_plugins::StepResponsePanel, rviz_common::Panel)
