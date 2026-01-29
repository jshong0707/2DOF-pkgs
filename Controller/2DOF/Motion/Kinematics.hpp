#pragma once

#include <memory>
#include <Eigen/Core>
#include <Eigen/Dense>

using namespace Eigen;

class Actuator;
class Trajectory;
class filter;
class Kinematics
{
public:
    Kinematics(std::shared_ptr<Actuator> Act_,
               std::shared_ptr<Trajectory> Traj_,
               std::shared_ptr<filter> Filt_);
    ~Kinematics();                       // out-of-line dtor for pimpl
    
    // Kinematics Calculations
    void Cal_forward_kinematics(double vel_cutoff_freq, double accel_cutoff_freq);

    // Dynamics Calculations
    void Cal_model_params();
    
    // Getter functions
    double get_L();
    Vector2d get_q_bi();
    Vector2d get_qdot_bi_tustin();
    Vector2d get_qddot_bi_tustin();
    Vector2d get_posXZ();
    Vector2d get_velXZ();  
    Matrix2d get_jacbXZ();
    Matrix2d get_jacbXZ_inv();
    Matrix2d get_jacbXZ_transpose();
    Matrix2d get_jacbXZ_transpose_inv();
    Matrix2d get_M_bi();
    Vector2d get_C_bi();
    Vector2d get_G_bi();
    Matrix2d get_M_bi_taskspace();
    Matrix2d get_M_bi_taskspace_nominal();
    Matrix2d get_M_bi_nominal();

    
private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;
};
