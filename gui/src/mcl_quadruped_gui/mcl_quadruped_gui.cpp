#include "mcl_quadruped_gui/mcl_quadruped_gui.hpp"

#include <pluginlib/class_list_macros.hpp>

/* Qt libraries*/
#include <QStringList>

/* C++ STL */
#include <bitset>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

using namespace std;

using std::placeholders::_1;

namespace mcl_quadruped_gui
{
  /**
   * Constructor is called first before initPlugin function, needless to say.
   */
  MclQuadrupedGui::MclQuadrupedGui() : rqt_gui_cpp::Plugin(), widget_(0)
  {
    setObjectName("MclQuadrupedGui");  // give QObjects reasonable names

    node_ = std::make_shared<rclcpp::Node>("mcl_quadruped_gui");

    // TODO: Define QoS, Publishers, and Subscribers here
    
    // rclcpp::QoS(rclcpp::KeepLast(10)) 버퍼를 10개까지만 쌓아준다는 뜻. 넘으면 오래된것 부터 버림
    const auto qos_gui = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();

    pub_gui_cmd_ = node_->create_publisher<mcl_quadruped_msgs::msg::GuiCommand>("gui_command", qos_gui);
    pub_ctrl_on_  = node_->create_publisher<std_msgs::msg::Bool>("ctrl_on", qos_gui);
    pub_traj_on_  = node_->create_publisher<std_msgs::msg::Bool>("traj_on", qos_gui);
    pub_motor_offset_ = node_->create_publisher<std_msgs::msg::Bool>("motor_offset", qos_gui);
    pub_homing_on_ = node_->create_publisher<std_msgs::msg::Bool>("homing_on", qos_gui);
    pub_taskspace_dob_on_ = node_->create_publisher<std_msgs::msg::Bool>("taskspace_dob_on", qos_gui);
    pub_taskspace_admittance_on_ = node_->create_publisher<std_msgs::msg::Bool>("taskspace_admittance_on", qos_gui);
    pub_policy_on_ = node_->create_publisher<std_msgs::msg::Bool>("policy_on", qos_gui);

    // motor_offset

    // ✅ ActuatorState 구독자 추가
    sub_actuator_ = node_->create_subscription<mcl_quadruped_msgs::msg::ActuatorState>(
        "actuator_data", 10,
        [this](const mcl_quadruped_msgs::msg::ActuatorState::SharedPtr msg){

        for(int i = 0; i < 2; i++)
        { 
          joint_angle[i] = msg->joint_angle[i];
          current[i] = msg->current[i];
          torque[i] = current[i] * 9 * 0.241679;
          
        }
    });

    sub_controller_ = node_->create_subscription<mcl_quadruped_msgs::msg::ControllerState>(
        "controller_data", 10,
        [this](const mcl_quadruped_msgs::msg::ControllerState::SharedPtr msg){

        for(int i = 0; i < 2; i++)
        { 
          leg_pos[i] = msg->leg_pos[i];
          des_leg_pos[i] = msg->des_leg_pos[i];
          tau_dist_hat[i] = msg->tau_dist_hat[i];
          force_ext_hat[i] = msg->force_ext_hat[i];
          delta_pos[i] = msg->delta_pos[i];
          body_accel[i] = msg->body_accel[i];
          body_vel[i] = msg->body_vel[i];
          body_pos[i] = msg->body_pos[i];
          body_rot_rate[i] = msg->body_rot_rate[i];
          des_joint_angle[i] = msg->des_joint_angle[i];

        }

        // ✅ 1000ms(1초)마다 1번만 출력
        RCLCPP_INFO_THROTTLE(
          node_->get_logger(),
          *node_->get_clock(),
          1000,
          "[GUI SUB controller_data] des_joint_angle = [%.6f, %.6f]",
          des_joint_angle[0], des_joint_angle[1]
        );



    });

    /* ROS Node Spinning */
    spin_timer_ = new QTimer(this);
    connect(spin_timer_, &QTimer::timeout, [this]() {
      rclcpp::spin_some(node_);
      this->pubGuiCommand();
    });
    spin_timer_->start(SPIN_PERIOD_MS);
  }

  //* ----- PLUGIN INTERFACE -----------------------------------------------------------------------
  void MclQuadrupedGui::initPlugin(qt_gui_cpp::PluginContext & context)
  {
    QStringList argv = context.argv();  // access standalone command line arguments
    widget_ = new QWidget();            // create QWidget
    ui_.setupUi(widget_);

    // TODO: Set widget properties & Define SIGNAL & SLOT connections here
    
    QString styleSheet =
      "QCheckBox::indicator { width:50px; height:50px; }"
      "QCheckBox::indicator:checked { image: url(:/icons/on-button.png); }"
      "QCheckBox::indicator:unchecked { image: url(:/icons/off-button.png); }";

    timeTicker.reset(new QCPAxisTickerTime());  
    timeTicker->setTimeFormat("%m:%s");

    //! Create Plot Start !//
    createPlot(ui_.FLHIP_ang);
    createPlot(ui_.FLKNEE_ang);
    createPlot(ui_.FL_pos_x);
    createPlot(ui_.FL_pos_x_2);
    createPlot(ui_.FL_pos_z);
    createPlot(ui_.FL_pos_z_2);
    createPlot(ui_.FLHIP_torque);
    createPlot(ui_.FLHIP_torque_2);
    createPlot(ui_.FLKNEE_torque);
    createPlot(ui_.FLKNEE_torque_2);
    createPlot(ui_.FL_force_x);
    createPlot(ui_.FL_force_z);  
    createPlot(ui_.FLHIP_disturbance);
    createPlot(ui_.FLKNEE_disturbance);  
    createPlot(ui_.FL_delta_x);
    createPlot(ui_.FL_delta_z);
    createPlot(ui_.body_accel_x);
    createPlot(ui_.body_accel_y);
    createPlot(ui_.body_accel_z);
    createPlot(ui_.body_roll_rate);
    createPlot(ui_.body_pitch_rate);
    createPlot(ui_.body_yaw_rate);
    createPlot(ui_.body_vel_x);
    createPlot(ui_.body_vel_y);
    createPlot(ui_.body_vel_z);
    createPlot(ui_.body_pos_x);
    createPlot(ui_.body_pos_y);
    createPlot(ui_.body_pos_z);


    //! Create Plot End !//
    
    context.addWidget(widget_);  // add widget to user interface

    ui_ready_ = true;
    
    ctrlword_state_.assign(NUMOFSLAVES_gui, 0);

    //! Enable Motor !//
    connect(ui_.enable_FLHIP, &QPushButton::toggled, this, [this](bool on){
    if (on) {send_ctrl_word_sequence(0);} 
    else {
      ctrlword_state_[0] = 0;
      publish_control_word();
    }
    });

    connect(ui_.enable_FLKNEE, &QPushButton::toggled, this, [this](bool on){
    if (on) {send_ctrl_word_sequence(1);} 
    else {
      ctrlword_state_[1] = 0;
      publish_control_word();
    }
    });

    //! On/Off Switch !//
    connect(ui_.ctrl_on, &QPushButton::toggled, this, [this](bool on){
        std_msgs::msg::Bool msg;
        msg.data = on;
        pub_ctrl_on_->publish(msg);

        RCLCPP_INFO(node_->get_logger(), "[GUI] publish ctrl_on = %s", on ? "true" : "false");
    });
          
    // traj_on 버튼 눌렀을 때
    connect(ui_.traj_on, &QPushButton::toggled, this, [this](bool on){
        std_msgs::msg::Bool msg;
        msg.data = on;
        pub_traj_on_->publish(msg);

        RCLCPP_INFO(node_->get_logger(), "[GUI] publish traj_on = %s", on ? "true" : "false");
    });

    connect(ui_.motor_offset, &QPushButton::toggled, this, [this](bool on){
        std_msgs::msg::Bool msg;
        msg.data = on;
        pub_motor_offset_->publish(msg);

        RCLCPP_INFO(node_->get_logger(), "[GUI] publish motor_offset = %s", on ? "true" : "false");
    });

    // homing_on 버튼 눌렀을 때
    connect(ui_.homing_on, &QPushButton::toggled, this, [this](bool on){
        std_msgs::msg::Bool msg;
        msg.data = on;
        pub_homing_on_->publish(msg);

        RCLCPP_INFO(node_->get_logger(), "[GUI] publish homing_on = %s", on ? "true" : "false");
    });

    connect(ui_.policy_on, &QPushButton::toggled, this, [this](bool on){
        std_msgs::msg::Bool msg;
        msg.data = on;
        pub_policy_on_->publish(msg);

        RCLCPP_INFO(node_->get_logger(), "[GUI] publish policy_on = %s", on ? "true" : "false");
    });

    // Taskspace DOB Ctrl ON/OFF 버튼 눌렸을 때
    connect(ui_.taskspace_DOB_on, &QPushButton::toggled, this, [this](bool on){
        std_msgs::msg::Bool msg;
        msg.data = on;
        pub_taskspace_dob_on_->publish(msg);
        
        RCLCPP_INFO(node_->get_logger(), "[GUI] publish taskspace_DOB_on = %s", on ? "true" : "false");
    });

    // Taskspace Admittance Ctrl ON/OFF 버튼 눌렸을 때
    connect(ui_.taskspace_Admittance_on, &QPushButton::toggled, this, [this](bool on){
        std_msgs::msg::Bool msg;
        msg.data = on;
        pub_taskspace_admittance_on_->publish(msg);

        RCLCPP_INFO(node_->get_logger(), "[GUI] publish taskspace_Admittance_on = %s", on ? "true" : "false");
    });

    //! Parameter Set Button !//
    connect(ui_.Set, &QPushButton::clicked, this, [this](bool on){
      mcl_quadruped_msgs::msg::GuiCommand g;

      g.controlword = ctrlword_state_;
      
      const size_t N = NUMOFLEGS_gui;
      g.kp_x.resize(N); g.ki_x.resize(N); g.kd_x.resize(N); g.d_cutoff_x.resize(N);
      g.kp_y.resize(N); g.ki_y.resize(N); g.kd_y.resize(N); g.d_cutoff_y.resize(N);
      g.kp_z.resize(N); g.ki_z.resize(N); g.kd_z.resize(N); g.d_cutoff_z.resize(N);
      
      g.dob_knee_cutoff.resize(N); g.dob_hip_cutoff.resize(N);

      g.omega_x.resize(N); g.zeta_x.resize(N); g.ks_x.resize(N); g.admittance_cutoff_x.resize(N);
      g.omega_y.resize(N); g.zeta_y.resize(N); g.ks_y.resize(N); g.admittance_cutoff_y.resize(N);
      g.omega_z.resize(N); g.zeta_z.resize(N); g.ks_z.resize(N); g.admittance_cutoff_z.resize(N);

      g.vel_derivative_cutoff.resize(N); g.accel_derivative_cutoff.resize(N);

      // 현재 UI 값 한 번만 캡처해서 [0]에 대입 (value() 호출!)
      // Taskspace X Position PID Control Gain Setting
      g.kp_x[0]       = ui_.FL_x_kp->value();
      g.ki_x[0]       = ui_.FL_x_ki->value();
      g.kd_x[0]       = ui_.FL_x_kd->value();
      g.d_cutoff_x[0] = ui_.FL_x_d_cutoff->value();
      // Taskspace Y Position PID Control Gain Setting
      g.kp_y[0]       = ui_.FL_y_kp->value();
      g.ki_y[0]       = ui_.FL_y_ki->value();
      g.kd_y[0]       = ui_.FL_y_kd->value();
      g.d_cutoff_y[0] = ui_.FL_y_d_cutoff->value();
      // Taskspace Z Position PID Control Gain Setting
      g.kp_z[0]       = ui_.FL_z_kp->value();
      g.ki_z[0]       = ui_.FL_z_ki->value();
      g.kd_z[0]       = ui_.FL_z_kd->value();
      g.d_cutoff_z[0] = ui_.FL_z_d_cutoff->value();
      // Taskspace DOB Knee Cutoff Setting
      g.dob_knee_cutoff[0] = ui_.FL_dob_knee_cutoff->value();
      // Taskspace DOB Hip Cutoff Setting
      g.dob_hip_cutoff[0]  = ui_.FL_dob_hip_cutoff->value();
      // Taskspace X Position Admittance Control Gain Setting
      g.omega_x[0]             = ui_.FL_x_omega->value();
      g.zeta_x[0]              = ui_.FL_x_zeta->value();
      g.ks_x[0]                = ui_.FL_x_ks->value();
      g.admittance_cutoff_x[0] = ui_.FL_x_admittance_cutoff->value();
      // Taskspace Y Position Admittance Control Gain Setting
      g.omega_y[0]             = ui_.FL_y_omega->value();
      g.zeta_y[0]              = ui_.FL_y_zeta->value();
      g.ks_y[0]                = ui_.FL_y_ks->value();
      g.admittance_cutoff_y[0] = ui_.FL_y_admittance_cutoff->value();
      // Taskspace Z Position Admittance Control Gain Setting
      g.omega_z[0]             = ui_.FL_z_omega->value();
      g.zeta_z[0]              = ui_.FL_z_zeta->value();
      g.ks_z[0]                = ui_.FL_z_ks->value();
      g.admittance_cutoff_z[0] = ui_.FL_z_admittance_cutoff->value();
      // Taskspace FOB Knee Cutoff Setting
      g.vel_derivative_cutoff[0] = ui_.FL_vel_derivative_cutoff->value();
      // Taskspace FOB Hip Cutoff Setting
      g.accel_derivative_cutoff[0]  = ui_.FL_accel_derivative_cutoff->value();
      
      RCLCPP_INFO(node_->get_logger(),
      "[GUI] Set -> X(Kp, Ki, Kd, pid_cutoff)=%.3f, %.3f, %.3f, %.3f | Z(Kp, Ki, Kd, pid_cutoff)=%.3f, %.3f, %.3f, %.3f | X(omega, zeta, ks, admittance_cutoff)=%.3f, %.3f, %.3f, %.3f | Z(omega, zeta, ks, admittance_cutoff)=%.3f, %.3f, %.3f, %.3f | DOB(knee_cutoff, hip_cutoff)=%.3f, %.3f | FOB(knee_cutoff, hip_cutoff)=%.3f, %.3f",
      g.kp_x[0], g.ki_x[0], g.kd_x[0], g.d_cutoff_x[0],
      g.kp_z[0], g.ki_z[0], g.kd_z[0], g.d_cutoff_z[0],
      g.omega_x[0], g.zeta_x[0], g.ks_x[0], g.admittance_cutoff_x[0],
      g.omega_z[0], g.zeta_z[0], g.ks_z[0], g.admittance_cutoff_z[0],
      g.dob_knee_cutoff[0], g.dob_hip_cutoff[0],
      g.vel_derivative_cutoff[0], g.accel_derivative_cutoff[0]);

      //   RCLCPP_INFO(node_->get_logger(),
      //   "[GUI] Set -> X(Kp, Ki, Kd, pid_cutoff)=%.3f, %.3f, %.3f, %.3f | Z(Kp, Ki, Kd, pid_cutoff)=%.3f, %.3f, %.3f, %.3f",
      //   g.kp_x[0], g.ki_x[0], g.kd_x[0], g.d_cutoff_x[0],
      //   g.kp_z[0], g.ki_z[0], g.kd_z[0], g.d_cutoff_z[0]);

      pub_gui_cmd_->publish(g);
    });
          
    // 50ms마다 캐시 -> 라벨 반영
    gui_update_timer_ = new QTimer(this);
      connect(gui_update_timer_, &QTimer::timeout, [this](){
      if (!ui_ready_) return;
      update_ui();
    });

    gui_update_timer_->start(10);
    
  }

  void MclQuadrupedGui::publish_control_word() {
    mcl_quadruped_msgs::msg::GuiCommand g;
    g.controlword = ctrlword_state_;

    std::ostringstream oss;
    oss << "[GUI] publish controlword = [";
    for (size_t i = 0; i < ctrlword_state_.size(); ++i) {
      oss << ctrlword_state_[i];
      if (i + 1 < ctrlword_state_.size()) oss << ", ";
    }
    oss << "]";
    RCLCPP_INFO(node_->get_logger(), "%s", oss.str().c_str());

    pub_gui_cmd_->publish(g);
  }

  void MclQuadrupedGui::update_ui()
  {
    static QTime timeStart = QTime::currentTime();          // calculate two new data points:
    key = timeStart.msecsTo(QTime::currentTime()) / 1000.0; // time elapsed since start of demo, in seconds

    ui_.pos_hip->setText(QString::number(joint_angle[0], 'f', 3));
    ui_.pos_knee->setText(QString::number(joint_angle[1], 'f', 3));

    if (ui_.user_setting_tab->currentIndex() == 0) {
      drawPlot(ui_.FL_pos_x_2,          leg_pos[0],       "FL_Xpos (rad)",      des_leg_pos[0],       "FL_Xpos_ref (rad)");
      drawPlot(ui_.FL_pos_z_2,          leg_pos[1],       "FL_Zpos (rad)",      des_leg_pos[1],       "FL_Zpos_ref (rad)");
      drawPlot(ui_.FLHIP_torque_2,     torque[0],       "FL_HIP_Torque (Nm)");
      drawPlot(ui_.FLKNEE_torque_2,    torque[1],       "FL_KNEE_Torque (Nm)");
    }
    else if (ui_.user_setting_tab->currentIndex() == 1) {
      drawPlot(ui_.FLHIP_ang,           joint_angle[0],   "FL_q_HIP (rad)", des_joint_angle[0], "FL_HIPpos_ref (rad)");
      drawPlot(ui_.FLKNEE_ang,          joint_angle[1],   "FL q_KNEE (rad)", des_joint_angle[1], "FL_HIPpos_ref (rad)");
      drawPlot(ui_.FL_pos_x,            leg_pos[0],       "FL_Xpos (rad)",      des_leg_pos[0],       "FL_Xpos_ref (rad)");
      drawPlot(ui_.FL_pos_z,            leg_pos[1],       "FL_Zpos (rad)",      des_leg_pos[1],       "FL_Zpos_ref (rad)");
      drawPlot(ui_.FLHIP_torque,       torque[0],       "FL_HIP_Torque (Nm)");
      drawPlot(ui_.FLKNEE_torque,      torque[1],       "FL_KNEE_Torque (Nm)");
      drawPlot(ui_.FL_force_x,          force_ext_hat[0], "FL_Force_X (N)");
      drawPlot(ui_.FL_force_z,          force_ext_hat[1], "FL_Force_Z (N)");
      drawPlot(ui_.FLHIP_disturbance,   tau_dist_hat[0],  "FL_HIP_Dist (Nm)");
      drawPlot(ui_.FLKNEE_disturbance,  tau_dist_hat[1],  "FL_KNEE_Dist (Nm)");
      drawPlot(ui_.FL_delta_x,          delta_pos[0],     "FL_Delta_X (m)");
      drawPlot(ui_.FL_delta_z,          delta_pos[1],     "FL_Delta_Z (m)");
    }
    else if (ui_.user_setting_tab->currentIndex() == 2) {
      drawPlot(ui_.body_accel_x,          body_accel[0],    "Body_accel_X (m/s^2)");
      drawPlot(ui_.body_accel_y,          body_accel[1],    "Body_accel_Y (m/s^2)");
      drawPlot(ui_.body_accel_z,          body_accel[2],    "Body_accel_Z (m/s^2)");
      drawPlot(ui_.body_roll_rate,        body_rot_rate[0], "Body_roll_rate (rad/s)");
      drawPlot(ui_.body_pitch_rate,       body_rot_rate[1], "Body_pitch_rate (rad/s)");
      drawPlot(ui_.body_yaw_rate,         body_rot_rate[2], "Body_yaw_rate (rad/s)");
      drawPlot(ui_.body_vel_x,            body_vel[0],      "Body_vel_X (m/s)");
      drawPlot(ui_.body_vel_y,            body_vel[1],      "Body_vel_Y (m/s)");
      drawPlot(ui_.body_vel_z,            body_vel[2],      "Body_vel_Z (m/s)");
      drawPlot(ui_.body_pos_x,            body_pos[0],      "Body_pos_X (m)");
      drawPlot(ui_.body_pos_y,            body_pos[1],      "Body_pos_Y (m)");
      drawPlot(ui_.body_pos_z,            body_pos[2],      "Body_pos_Z (m)");


    }
  }

  void MclQuadrupedGui::send_ctrl_word_sequence(int motor_index)
  {
    if (motor_index < 0 || motor_index >= motor_count_) {
      RCLCPP_WARN(node_->get_logger(), "Invalid motor index: %d", motor_index);
      return;
    }

    auto set_and_pub = [this, motor_index](uint16_t v){
      ctrlword_state_[static_cast<size_t>(motor_index)] = v;
      RCLCPP_INFO(node_->get_logger(),
                  "[GUI] motor %d set %u -> publish", motor_index, (unsigned)v);
      publish_control_word();
    };

    // 0ms: 128 → 50ms: 6 → 100ms: 15
    set_and_pub(128);
    QTimer::singleShot(50,  this, [set_and_pub](){ set_and_pub(6);  });
    QTimer::singleShot(100, this, [set_and_pub](){ set_and_pub(15); });
  }

  /**
   * @note Add objects that are required to be reset
   */
  void MclQuadrupedGui::shutdownPlugin()
  {
    if (gui_update_timer_)
    {
      gui_update_timer_->stop();
      delete gui_update_timer_;
      gui_update_timer_ = nullptr;
    }

    if (spin_timer_)
    {
      spin_timer_->stop();
      delete spin_timer_;
      spin_timer_ = nullptr;
    }
  }

  void MclQuadrupedGui::saveSettings(qt_gui_cpp::Settings & plugin_settings,
                                    qt_gui_cpp::Settings & instance_settings) const
  {
    // TODO save intrinsic configuration, usually using:
    // instance_settings.setValue(k, v);
  }

  void MclQuadrupedGui::restoreSettings(const qt_gui_cpp::Settings & plugin_settings,
                                        const qt_gui_cpp::Settings & instance_settings)
  {
    // TODO restore intrinsic configuration, usually using:
    // v = instance_settings.value(k);
  }

  void MclQuadrupedGui::pubGuiCommand()
  {
    // auto msg = std_msgs::msg::Bool();
    // pub_gui_cmd_->publish(msg);
  }

  static void ensureSecondGraph(QCustomPlot* plot)
  {
      if (plot->graphCount() < 2) {
          plot->addGraph();                               // graph(1)
          plot->graph(1)->setPen(QPen(QColor(255, 246, 18)));
      }
  }

  void MclQuadrupedGui::createPlot(QCustomPlot *plot) {
    // ── 그래프 0 (기본)
    plot->addGraph();                                   // graph(0)
    plot->graph(0)->setPen(QPen(QColor(237, 237, 237)));

    //plot->addGraph();
    //plot->graph(1)->setPen(QPen(QColor(255, 246, 18)));

    plot->xAxis->setTicker(timeTicker);

    plot->axisRect()->setupFullAxesBox();
    connect(plot->xAxis, SIGNAL(rangeChanged(QCPRange)), plot->xAxis2, SLOT(setRange(QCPRange)));
    connect(plot->yAxis, SIGNAL(rangeChanged(QCPRange)), plot->yAxis2, SLOT(setRange(QCPRange)));

    plot->axisRect()->insetLayout()->setInsetAlignment(0, Qt::AlignRight | Qt::AlignTop);

    plot->xAxis->setBasePen(QPen(Qt::white, 1));
    plot->yAxis->setBasePen(QPen(Qt::white, 1));
    plot->xAxis->setTickPen(QPen(Qt::white, 1));
    plot->yAxis->setTickPen(QPen(Qt::white, 1));
    plot->xAxis->setSubTickPen(QPen(Qt::white, 1));
    plot->yAxis->setSubTickPen(QPen(Qt::white, 1));
    plot->xAxis->setTickLabelColor(Qt::white);
    plot->yAxis->setTickLabelColor(Qt::white);
    plot->xAxis->grid()->setPen(QPen(QColor(140, 140, 140), 1, Qt::DotLine));
    plot->yAxis->grid()->setPen(QPen(QColor(140, 140, 140), 1, Qt::DotLine));
    plot->xAxis->grid()->setSubGridPen(QPen(QColor(80, 80, 80), 1, Qt::DotLine));
    plot->yAxis->grid()->setSubGridPen(QPen(QColor(80, 80, 80), 1, Qt::DotLine));
    plot->xAxis->grid()->setSubGridVisible(true);
    plot->yAxis->grid()->setSubGridVisible(true);
    plot->xAxis->grid()->setZeroLinePen(Qt::NoPen);
    plot->yAxis->grid()->setZeroLinePen(Qt::NoPen);
    plot->setBackground(QColor(25, 35, 45));
    plot->axisRect()->setBackground(QColor(25, 35, 45));

    // ── legend 표시 및 스타일
    plot->legend->setVisible(true);
    plot->legend->setFont(QFont("Sans", 7));
    plot->legend->setBrush(QBrush(Qt::NoBrush));
    plot->legend->setBorderPen(QPen(Qt::white));
    plot->legend->setTextColor(Qt::white);
  }

  void MclQuadrupedGui::drawPlot(QCustomPlot *plot, double data1, const QString& data1Name, std::optional<double> data2, std::optional<QString> data2Name) {
    // ── graph(0): data1
    if (plot->graph(0)->name() != data1Name)
        plot->graph(0)->setName(data1Name);
    plot->graph(0)->setVisible(true);
    plot->graph(0)->addData(key, data1);

    // ── graph(1): data2(있을 때만)
    if (data2.has_value()) {
        ensureSecondGraph(plot);
        plot->graph(1)->setVisible(true);

        // data2 이름 지정 (없으면 기본값)
        const QString g1name = data2Name.has_value() ? *data2Name : QStringLiteral("data2");
        if (plot->graph(1)->name() != g1name)
            plot->graph(1)->setName(g1name);

        plot->graph(1)->addData(key, *data2);

        if (auto item = plot->legend->itemWithPlottable(plot->graph(1))) {
            item->setVisible(true);
            item->setFont(QFont("Sans", 7)); 
            item->setSelectedFont(QFont("Sans", 7));
        }
    } else {
        if (plot->graphCount() > 1) {
            plot->graph(1)->setVisible(false);
            if (auto item = plot->legend->itemWithPlottable(plot->graph(1)))
                item->setVisible(false);
        }
    }

    // ── legend에서 data1 항목은 항상 보이도록
    if (auto item0 = plot->legend->itemWithPlottable(plot->graph(0))) {
        item0->setVisible(true);
        item0->setFont(QFont("Sans", 7)); 
        item0->setSelectedFont(QFont("Sans", 7));
    }

    plot->xAxis->setRange(key,Plot_time_window_POS,Qt::AlignRight);
    plot->yAxis->rescale();
    
    plot->graph(0)->data()->removeBefore(key-Plot_time_window_POS);
    if (plot->graphCount() > 1) plot->graph(1)->data()->removeBefore(key-Plot_time_window_POS);

    plot->replot();
  }
}  // namespace mcl_quadruped_gui

PLUGINLIB_EXPORT_CLASS(mcl_quadruped_gui::MclQuadrupedGui, rqt_gui_cpp::Plugin)