std_msgs/Header header

# * Hardware command
float64[] joint_pos_target   # * only for servo test
float64[] joint_vel_target   # * only for servo test
float64[] joint_tau_target   # * only for servo test

uint16[] controlword

bool ctrl_on
bool traj_on
bool motor_offset
bool homing_on
bool taskspace_dob_on
bool taskspace_admittance_on
bool policy_on

float64[] kp_x
float64[] ki_x
float64[] kd_x
float64[] d_cutoff_x

float64[] kp_y
float64[] ki_y
float64[] kd_y
float64[] d_cutoff_y

float64[] kp_z
float64[] ki_z
float64[] kd_z
float64[] d_cutoff_z

float64[] dob_hip_cutoff
float64[] dob_knee_cutoff

float64[] omega_x
float64[] zeta_x
float64[] ks_x
float64[] admittance_cutoff_x

float64[] omega_y
float64[] zeta_y
float64[] ks_y
float64[] admittance_cutoff_y

float64[] omega_z
float64[] zeta_z
float64[] ks_z
float64[] admittance_cutoff_z

float64[] vel_derivative_cutoff
float64[] accel_derivative_cutoff

# * GUI widget command
int32 test_mode  # 0 (IDLE), 1 (AXIS), 2 (CONTROL)

bool b_all_joints_enabled
bool[] b_joint_enabled
bool[] b_joints_target_cmd_on
bool b_control_input_started
bool b_reference_started
bool b_estop_button_pressed



