#include "ros_interface.hpp"
#include "ecat_func.hpp"

#include <iostream>

using namespace std;

namespace {
template <typename T>
constexpr bool has_body_vel_v = requires(T t) { t.body_vel; };

template <typename T>
constexpr bool has_body_pos_v = requires(T t) { t.body_pos; };
} // namespace

ElmoRosInterface::ElmoRosInterface() : Node("elmo_ros_interface") {
  RCLCPP_INFO(this->get_logger(), "Starting ELMO ROS Interface initialization...");

  //* initialize shared memory manager (accessor mode) *//
  shm_manager_ = nullptr;
  try { // try to connect to shared memory
    RCLCPP_INFO(this->get_logger(), "Connecting to shared memory '%s'...", SHM_NAME);

    shm_manager_ = &InterProcessStateManager::getInstance(false); // open shared memory
    RCLCPP_INFO(this->get_logger(), "Connected to shared memory successfully");

    /* check system ready status */
    { // ! scope is important for automatic lock/unlock
      auto shm = shm_manager_->getSafeAccess();
      b_system_ready_ = shm->b_system_ready;
      RCLCPP_INFO(this->get_logger(), "Is system ready?: %s", b_system_ready_ ? "TRUE" : "FALSE");
    }
  } catch (const std::exception &e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to connect to shared memory: %s", e.what());
    RCLCPP_ERROR(this->get_logger(), "Exception type: %s", typeid(e).name());
    RCLCPP_ERROR(this->get_logger(), "Possible causes:");
    RCLCPP_ERROR(this->get_logger(), "1. Real-time controller not running");
    RCLCPP_ERROR(this->get_logger(), "2. Permission issue: check if user can access shared memory");
    RCLCPP_ERROR(this->get_logger(), "3. Shared memory not created properly");

    system("echo 'Shared memory files:' && ls -la /dev/shm/ | grep elmo"); // Check system status

    shm_manager_ = nullptr;
  }

    

  //! INIT massage variable !//
    // msg_actuator_.pos_load.resize(NUMOFSLAVES);
    // msg_actuator_.vel_load.resize(NUMOFSLAVES);

    msg_actuator_.joint_angle.resize(NUMOFSLAVES);
    msg_actuator_.joint_vel.resize(NUMOFSLAVES);
    msg_actuator_.current.resize(NUMOFSLAVES);

    msg_controller_.des_joint_angle.resize(NUMOFSLAVES);
    msg_controller_.des_leg_pos.resize(NUMOFSLAVES);
    msg_controller_.des_leg_vel.resize(NUMOFSLAVES);
    msg_controller_.leg_pos.resize(NUMOFSLAVES);
    msg_controller_.leg_vel.resize(NUMOFSLAVES);
    msg_controller_.tau_dist_hat.resize(NUMOFSLAVES);
    msg_controller_.force_ext_hat.resize(NUMOFSLAVES);
    msg_controller_.delta_pos.resize(NUMOFSLAVES);
    msg_controller_.body_accel.resize(NUMOFSLAVES);
    if constexpr (has_body_vel_v<decltype(msg_controller_)>) {
      msg_controller_.body_vel.resize(NUMOFSLAVES);
    }
    if constexpr (has_body_pos_v<decltype(msg_controller_)>) {
      msg_controller_.body_pos.resize(NUMOFSLAVES);
    }
    msg_controller_.body_rot_rate.resize(NUMOFSLAVES);

    const size_t N = NUMOFLEGS;  // 다리 수
    msg_gui_cmd_.kp_x.assign(N, 0.0);
    msg_gui_cmd_.ki_x.assign(N, 0.0);
    msg_gui_cmd_.kd_x.assign(N, 0.0);
    msg_gui_cmd_.d_cutoff_x.assign(N, 0.0);

    msg_gui_cmd_.kp_y.assign(N, 0.0);
    msg_gui_cmd_.ki_y.assign(N, 0.0);
    msg_gui_cmd_.kd_y.assign(N, 0.0);
    msg_gui_cmd_.d_cutoff_y.assign(N, 0.0);

    msg_gui_cmd_.kp_z.assign(N, 0.0);
    msg_gui_cmd_.ki_z.assign(N, 0.0);
    msg_gui_cmd_.kd_z.assign(N, 0.0);
    msg_gui_cmd_.d_cutoff_z.assign(N, 0.0);

    msg_gui_cmd_.dob_knee_cutoff.assign(N, 0.0);
    msg_gui_cmd_.dob_hip_cutoff.assign(N, 0.0);

    msg_gui_cmd_.omega_x.assign(N, 0.0);
    msg_gui_cmd_.zeta_x.assign(N, 0.0);
    msg_gui_cmd_.ks_x.assign(N, 0.0);
    msg_gui_cmd_.admittance_cutoff_x.assign(N, 0.0);

    msg_gui_cmd_.omega_y.assign(N, 0.0);
    msg_gui_cmd_.zeta_y.assign(N, 0.0);
    msg_gui_cmd_.ks_y.assign(N, 0.0);
    msg_gui_cmd_.admittance_cutoff_y.assign(N, 0.0);

    msg_gui_cmd_.omega_z.assign(N, 0.0);
    msg_gui_cmd_.zeta_z.assign(N, 0.0);
    msg_gui_cmd_.ks_z.assign(N, 0.0);
    msg_gui_cmd_.admittance_cutoff_z.assign(N, 0.0);

    msg_gui_cmd_.vel_derivative_cutoff.assign(N, 0.0);
    msg_gui_cmd_.accel_derivative_cutoff.assign(N, 0.0);

  //! Init Local variable
  
    kp_x.assign(N, 0.0); kp_y.assign(N, 0.0); kp_z.assign(N, 0.0);
    ki_x.assign(N, 0.0); ki_y.assign(N, 0.0); ki_z.assign(N, 0.0);
    kd_x.assign(N, 0.0); kd_y.assign(N, 0.0); kd_z.assign(N, 0.0);
    d_cutoff_x.assign(N, 0.0); d_cutoff_y.assign(N, 0.0); d_cutoff_z.assign(N, 0.0);

    dob_knee_cutoff.assign(N, 0.0); dob_hip_cutoff.assign(N, 0.0);

    omega_x.assign(N, 0.0); omega_y.assign(N, 0.0); omega_z.assign(N, 0.0);
    zeta_x.assign(N, 0.0); zeta_y.assign(N, 0.0); zeta_z.assign(N, 0.0);
    ks_x.assign(N, 0.0); ks_y.assign(N, 0.0); ks_z.assign(N, 0.0);
    admittance_cutoff_x.assign(N, 0.0); admittance_cutoff_y.assign(N, 0.0); admittance_cutoff_z.assign(N, 0.0);

    vel_derivative_cutoff.assign(N, 0.0); accel_derivative_cutoff.assign(N, 0.0);

  //* initialize publishers *//
    auto qos_ctrl_state = rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_sensor_data);
    auto qos_controller = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();

    pub_ctrl_state_ = this->create_publisher<mcl_quadruped_msgs::msg::ControllerState>(
        "controller_data", qos_controller);
    this->initControllerState();


    auto qos_actuator = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();

    pub_actuator_ = this->create_publisher<mcl_quadruped_msgs::msg::ActuatorState>(
        "actuator_data", qos_actuator);





  //* initialize subscribers *//

    RCLCPP_INFO(this->get_logger(), "ELMO ROS Interface Node started successfully");
    RCLCPP_INFO(this->get_logger(), "Run update loop at 100Hz");

    const auto qos_gui_cmd = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
      
  
    sub_gui_cmd = this->create_subscription<mcl_quadruped_msgs::msg::GuiCommand>(
      "gui_command", qos_gui_cmd,
      [this](const mcl_quadruped_msgs::msg::GuiCommand::SharedPtr msg) {
        this->subGuiCommand(msg);
    });

    sub_ctrl_on_ = this->create_subscription<std_msgs::msg::Bool>(
        "ctrl_on", qos_gui_cmd,
        [this](const std_msgs::msg::Bool::SharedPtr msg){
            this->ctrl_on = msg->data;
            RCLCPP_INFO(this->get_logger(), "[SUB] ctrl_on = %s", msg->data ? "true" : "false");
        });

    sub_traj_on_ = this->create_subscription<std_msgs::msg::Bool>(
        "traj_on", qos_gui_cmd,
        [this](const std_msgs::msg::Bool::SharedPtr msg){
            this->traj_on = msg->data;
            RCLCPP_INFO(this->get_logger(), "[SUB] traj_on = %s", msg->data ? "true" : "false");
        });

    sub_motor_offset_ = this->create_subscription<std_msgs::msg::Bool>(
        "motor_offset", qos_gui_cmd,
        [this](const std_msgs::msg::Bool::SharedPtr msg){
            this->motor_offset_on = msg->data;
            RCLCPP_INFO(this->get_logger(), "[SUB] motor_offset = %s", msg->data ? "true" : "false");
        });

    sub_homing_on_ = this->create_subscription<std_msgs::msg::Bool>(
        "homing_on", qos_gui_cmd,
        [this](const std_msgs::msg::Bool::SharedPtr msg){
            this->homing_on = msg->data;
            RCLCPP_INFO(this->get_logger(), "[SUB] homing_on = %s", msg->data ? "true" : "false");
        });
    sub_policy_on_ = this->create_subscription<std_msgs::msg::Bool>(
        "policy_on", qos_gui_cmd,
        [this](const std_msgs::msg::Bool::SharedPtr msg){
            this->policy_on = msg->data;
            RCLCPP_INFO(this->get_logger(), "[SUB] policy_on = %s", msg->data ? "true" : "false");
        });
    
    sub_taskspace_dob_on_ = this->create_subscription<std_msgs::msg::Bool>(
        "taskspace_dob_on", qos_gui_cmd,
        [this](const std_msgs::msg::Bool::SharedPtr msg){
            this->taskspace_dob_on = msg->data;
            RCLCPP_INFO(this->get_logger(), "[SUB] taskspace_dob_on = %s", msg->data ? "true" : "false");
        });
    
    sub_taskspace_admittance_on_ = this->create_subscription<std_msgs::msg::Bool>(
        "taskspace_admittance_on", qos_gui_cmd,
        [this](const std_msgs::msg::Bool::SharedPtr msg){
            this->taskspace_admittance_on = msg->data;
            RCLCPP_INFO(this->get_logger(), "[SUB] taskspace_admittance_on = %s", msg->data ? "true" : "false");
        });
  }


void ElmoRosInterface::update() {
  rclcpp::Rate loop_rate(100); // 100Hz

  RCLCPP_INFO(this->get_logger(), "Starting update loop at 100Hz...");

  while (rclcpp::ok()) {
    rclcpp::spin_some(this->shared_from_this()); // handle callback e.g. subscribers
    this->copyStateToSharedMemory();

    // TODO: Add non-RT task here if needed
    this->copyStateFromSharedMemory();

    this->pubControllerState();
    loop_rate.sleep();
  }
}


// Shared Memory의 data를 copy
void ElmoRosInterface::copyStateFromSharedMemory() {
  /* check if shared memory is connected */
  if (!shm_manager_) {
    static int error_count = 0;
    if (error_count % 100 == 0) RCLCPP_ERROR(this->get_logger(), "Shared memory not connected!");
    error_count++;
    return;
  }

  /* check system ready status */
  if (!b_system_ready_) {
    static int warn_count = 0;
    if (warn_count % 100 == 0)
      RCLCPP_WARN(this->get_logger(), "Real-time controller not ready yet...");
    warn_count++;
  }

  auto shm = shm_manager_->getSafeAccess();


  b_system_ready_ = shm->b_system_ready;

  
  const auto& a = shm->actuator;
  const auto& c = shm->control; 

    /* Add actuator data to msg*/
      msg_actuator_.stamp = this->get_clock()->now(); 


    for (int i = 0; i < NUMOFSLAVES; i++) {
      // msg_actuator_.pos_load[i] = a.pos_load[i];
      
      msg_actuator_.joint_angle[i] = a.joint_angle[i];
      msg_actuator_.current[i] = a.current[i];
      // cout << "current[" << i << "] = " << a.current[i] << endl;
      
    }

    //! Debuging
    for (int i = 0; i < NUMOFSLAVES; i++) {
      msg_controller_.des_joint_angle[i] = c.des_joint_angle[i];
      msg_controller_.des_leg_pos[i] = c.des_leg_pos[i];
      msg_controller_.leg_pos[i] = c.leg_pos[i];
      msg_controller_.tau_dist_hat[i] = c.tau_dist_hat[i];
      msg_controller_.force_ext_hat[i] = c.force_ext_hat[i];
      msg_controller_.delta_pos[i] = c.delta_pos[i];
      msg_controller_.body_accel[i] = c.body_accel[i];
      if constexpr (has_body_vel_v<decltype(msg_controller_)>) {
        msg_controller_.body_vel[i] = c.body_vel[i];
      }
      if constexpr (has_body_pos_v<decltype(msg_controller_)>) {
        msg_controller_.body_pos[i] = c.body_pos[i];
      }
      msg_controller_.body_rot_rate[i] = c.body_rot_rate[i];
      // cout << "leg_pos[" << i << "] = " << c.leg_pos[i] << endl;
    }

    msg_actuator_.system_ready = shm->b_system_ready;

}

void ElmoRosInterface::copyStateToSharedMemory() {


  auto& shm = InterProcessStateManager::getInstance(); // 이미 생성된 싱글턴
  auto acc = shm.getSafeAccess();                      // lock 자동

  // auto shm = shm_manager_->getSafeAccess();


  auto& g = acc->gui_cmd; 

  //! GUI Command 
    g.ctrl_on = ctrl_on;
    g.traj_on = traj_on;
    g.motor_offset_on = motor_offset_on;
    g.homing_on = homing_on;
    g.policy_on = policy_on;
    g.taskspace_dob_on = taskspace_dob_on;
    g.taskspace_admittance_on = taskspace_admittance_on;
    
 
      for(int i = 0; i < NUMOFLEGS; i++)
      {
        g.kp_x[i] = kp_x[i];              g.kp_y[i] = kp_y[i];             g.kp_z[i] = kp_z[i];
        g.ki_x[i] = ki_x[i];              g.ki_y[i] = ki_y[i];             g.ki_z[i] = ki_z[i];
        g.kd_x[i] = kd_x[i];              g.kd_y[i] = kd_y[i];             g.kd_z[i] = kd_z[i];
        g.d_cutoff_x[i] = d_cutoff_x[i];  g.d_cutoff_y[i] = d_cutoff_y[i]; g.d_cutoff_z[i] = d_cutoff_z[i];

        g.dob_hip_cutoff[i] = dob_hip_cutoff[i];            g.dob_knee_cutoff[i] = dob_knee_cutoff[i];

        g.omega_x[i] = omega_x[i];                          g.omega_y[i] = omega_y[i];                         g.omega_z[i] = omega_z[i];
        g.zeta_x[i] = zeta_x[i];                            g.zeta_y[i] = zeta_y[i];                           g.zeta_z[i] = zeta_z[i];
        g.ks_x[i] = ks_x[i];                                g.ks_y[i] = ks_y[i];                               g.ks_z[i] = ks_z[i];
        g.admittance_cutoff_x[i] = admittance_cutoff_x[i];  g.admittance_cutoff_y[i] = admittance_cutoff_y[i]; g.admittance_cutoff_z[i] = admittance_cutoff_z[i];
        
        g.vel_derivative_cutoff[i] = vel_derivative_cutoff[i];            g.accel_derivative_cutoff[i] = accel_derivative_cutoff[i];
      }
    


    // Add Process Shared Data //
    for(int i = 0; i < NUMOFSLAVES; i++)
    {
      acc->gui_cmd.controlword[i] = controlword_[i];
      
    }
}

void ElmoRosInterface::initControllerState() {

}

void ElmoRosInterface::pubControllerState() {

  msg_controller_.b_system_ready = b_system_ready_;

  pub_ctrl_state_->publish(msg_controller_);

  pub_actuator_->publish(msg_actuator_);


}


void ElmoRosInterface::subGuiCommand(const mcl_quadruped_msgs::msg::GuiCommand::SharedPtr msg) {
  
  RCLCPP_INFO(this->get_logger(), "subGuiCommand called, kp_x.size=%zu, msg->kp_x.size=%zu", kp_x.size(), msg->kp_x.size());

  std::ostringstream oss;
  oss << "[GUI] controlword = [";
  for (size_t i = 0; i < msg->controlword.size(); ++i) {
    oss << static_cast<unsigned>(msg->controlword[i]);
    if (i + 1 < msg->controlword.size()) oss << ", ";
  }
  oss << "]";
  RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());

  
  for (size_t i = 0; i < std::min(msg->controlword.size(), controlword_.size()); ++i){
    controlword_[i] = msg->controlword[i];
  }

  

  auto safe_copy = [](auto& dst_vec, const auto& src_vec, size_t limit){
    const size_t n = std::min({dst_vec.size(), src_vec.size(), limit});
    for (size_t i = 0; i < n; ++i) dst_vec[i] = src_vec[i];
  };

  const size_t L = static_cast<size_t>(NUMOFLEGS);

  if (!msg->kp_x.empty()) {
    safe_copy(kp_x, msg->kp_x, L);
    safe_copy(ki_x, msg->ki_x, L);
    safe_copy(kd_x, msg->kd_x, L);
    safe_copy(d_cutoff_x, msg->d_cutoff_x, L);

    safe_copy(kp_y, msg->kp_y, L);
    safe_copy(ki_y, msg->ki_y, L);
    safe_copy(kd_y, msg->kd_y, L);
    safe_copy(d_cutoff_y, msg->d_cutoff_y, L);

    safe_copy(kp_z, msg->kp_z, L);
    safe_copy(ki_z, msg->ki_z, L);
    safe_copy(kd_z, msg->kd_z, L);
    safe_copy(d_cutoff_z, msg->d_cutoff_z, L);
    
    safe_copy(dob_hip_cutoff, msg->dob_hip_cutoff, L);
    safe_copy(dob_knee_cutoff, msg->dob_knee_cutoff, L);

    safe_copy(omega_x, msg->omega_x, L);     
    safe_copy(omega_z, msg->omega_z, L);

    safe_copy(zeta_x, msg->zeta_x, L);     
    safe_copy(zeta_z, msg->zeta_z, L);

    safe_copy(ks_x, msg->ks_x, L);     
    safe_copy(ks_z, msg->ks_z, L);

    safe_copy(admittance_cutoff_x, msg->admittance_cutoff_x, L);     
    safe_copy(admittance_cutoff_z, msg->admittance_cutoff_z, L);

    safe_copy(vel_derivative_cutoff, msg->vel_derivative_cutoff, L);     
    safe_copy(accel_derivative_cutoff, msg->accel_derivative_cutoff, L);
    
  }
  // if (!msg->kp_x.empty()) {
  //   for(int i = 0; i < NUMOFLEGS; i++)
  //   {
  //     kp_x[i] = msg->kp_x[i];             kp_y[i] = msg->kp_y[i];             kp_z[i] = msg->kp_z[i];
  //     ki_x[i] = msg->ki_x[i];             ki_y[i] = msg->ki_y[i];             ki_z[i] = msg->ki_z[i];
  //     kd_x[i] = msg->kd_x[i];             kd_y[i] = msg->kd_y[i];             kd_z[i] = msg->kd_z[i];
  //     d_cutoff_x[i] = msg->d_cutoff_x[i]; d_cutoff_y[i] = msg->d_cutoff_y[i]; d_cutoff_z[i] = msg->d_cutoff_z[i];

  //       cout << "BBBBBBBBBBB" << endl;
      // dob_hip_cutoff[i] = msg->dob_hip_cutoff[i];           dob_knee_cutoff[i] = msg->dob_knee_cutoff[i];

      // omega_x[i] = msg->omega_x[i];                         omega_y[i] = msg->omega_y[i];                         omega_z[i] = msg->omega_z[i];
      // zeta_x[i] = msg->zeta_x[i];                           zeta_y[i] = msg->zeta_y[i];                           zeta_z[i] = msg->zeta_z[i];
      // ks_x[i] = msg->ks_x[i];                               ks_y[i] = msg->ks_y[i];                               ks_z[i] = msg->ks_z[i];
      // admittance_cutoff_x[i] = msg->admittance_cutoff_x[i]; admittance_cutoff_y[i] = msg->admittance_cutoff_y[i]; admittance_cutoff_z[i] = msg->admittance_cutoff_z[i];

      // vel_derivative_cutoff[i] = msg->vel_derivative_cutoff[i];           accel_derivative_cutoff[i] = msg->accel_derivative_cutoff[i];
  //   }
  // }
}
