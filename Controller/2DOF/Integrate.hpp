#pragma once

#include <iostream>
#include <cmath>
#include <memory>
#include <Eigen/Core>
#include "process_shared_data.hpp"
#include "Policy/PolicyInput.hpp"

using namespace Eigen;
using namespace std;

class Actuator;
class Trajectory;
class Controller;
class Kinematics;
class filter;
class Inference;
class NetworkController;
class IMU_Sensor;

class Integrate
{
public:
    Integrate(std::shared_ptr<Actuator> Act_,
              std::shared_ptr<Trajectory> Traj_,
              std::shared_ptr<Controller> Ctrl_,
              std::shared_ptr<Kinematics> Kin_,
              std::shared_ptr<Inference> Inf_,
              std::shared_ptr<NetworkController> N_,
              std::shared_ptr<IMU_Sensor> IMU_);
    
    struct Logging_data
    {
        bool traj_flag = false;
        bool policy_flag = false;
        bool contact_flag = true;
        double t = 0;
        double motor_offset[NUMOFSLAVES] = {0, };
        Vector2d posXZ = Vector2d::Zero();
        Vector2d posXZ_ref = Vector2d::Zero();
        Vector2d q_bi = Vector2d::Zero();
        Vector2d tau_bi_input = Vector2d::Zero();
        Vector2d tau_bi_actual = Vector2d::Zero();
        Vector2d dhat = Vector2d::Zero();
        Vector2d tau_delan = Vector2d::Zero();
        Vector2d F_ext = Vector2d::Zero();
        Vector2d F_MB_ext = Vector2d::Zero();
        Vector3d body_accel = Vector3d::Zero();
        Vector3d body_rot_rate = Vector3d::Zero();
        Vector2d posJOINT_ref = Vector2d::Zero();
        Vector3d body_vel = Vector3d::Zero();
        
        double z_vel = 0;
        double Fz = 0;
    };

    ~Integrate();

    void Ctrl();
    const Control_DATA& data() const;

    void get_GUI_flags();
    void mode_update();
    
    bool init_sensors();
    void Cal_state(double vel_cutoff_freq, double accel_cutoff_freq);
    void Cal_model_params();

    Vector2d get_tau_bi_input();

    void set_holding_traj();
    void set_homing_traj();
    void get_traj();
    Logging_data get_logging_data();
    
    //! DeLaN
    void get_DeLaN_tau(const std::array<double, 2>& tau);

    //! State Estimation
    double get_base_z_w() const;
    double get_base_dz_w() const;
    double get_base_ddz_w() const;
    void get_traj_policy(const Policy_Output& policy_out);

private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;
};
