#include "Kinematics.hpp"
#include "Actuator.hpp"
#include "Trajectory.hpp"
#include "filter.hpp"

#include <cmath>        
#include <utility>      
#include <Eigen/Core>
#include "inter_process_state_manager.hpp"


using namespace Eigen;


struct Kinematics::Impl
{
    std::shared_ptr<Actuator>   Act_;
    std::shared_ptr<Trajectory> Traj_;
    std::shared_ptr<filter>     Filt_;
    
    // Kinematics params
    double L                     = 0.25;
    Vector2d q_bi                = Vector2d::Zero();
    Vector2d q_bi_old            = Vector2d::Zero();
    Vector2d qdot_bi_tustin      = Vector2d::Zero();
    Vector2d qdot_bi_tustin_old  = Vector2d::Zero();
    Vector2d qddot_bi_tustin     = Vector2d::Zero();
    Vector2d qddot_bi_tustin_old = Vector2d::Zero();
    
    Vector2d posXZ               = Vector2d::Zero();
    Vector2d velXZ               = Vector2d::Zero();
    
    Matrix2d jacbXZ             = Matrix2d::Zero();
    Matrix2d jacbXZ_trans       = Matrix2d::Zero();
    Matrix2d jacbXZ_inv         = Matrix2d::Zero();
    Matrix2d jacbXZ_trans_inv   = Matrix2d::Zero();

    // Dynamics params
    const double g   = 9.81;          // m/s^2
    double m_hip     = 2.85843;       // kg
    double m_thigh   = 0.56054;       // kg
    double m_shank   = 0.24005;       // kg
    double d_thigh   = 0.08783;       // m
    double d_shank   = 0.05663;       // m
    double Izz_thigh = 0.00464032545; // kg m^2
    double Izz_shank = 0.00194719851; // kg m^2
    double Jzz_thigh = 0.0;           // kg m^2
    double Jzz_shank = 0.0;           // kg m^2

    double m1 = 0.29044; // kg
    double d1 = 0.07389; // m
    double I1 = 0.00230857318; // kg m^2
    double L1 = 0.25; // m

    double m2 = 0.30269; // kg
    double d2 = 0.07132; // m
    double I2 = 0.00294664688; // kg m^2
    double L2 = 0.25; // m

    double m3 = 0.25410; // kg
    double d3 = 0.01617; // m
    double I3 = 0.00024028414; // kg m^2
    double L3 = 0.06; // m

    double m4 = 0.15236; // kg
    double d4 = 0.12523; // m
    double I4 = 0.00109537019; // kg m^2
    double L4 = 0.25; // m

    Matrix2d M_bi                   = Matrix2d::Zero();
    Vector2d C_bi                   = Vector2d::Zero();
    Vector2d G_bi                   = Vector2d::Zero();
    Matrix2d M_bi_taskspace         = Matrix2d::Zero();
    Matrix2d M_bi_taskspace_nominal = Matrix2d::Zero();
    Matrix2d M_bi_nominal = Matrix2d::Zero();
    

    Impl(std::shared_ptr<Actuator> A_,
        std::shared_ptr<Trajectory> T_,
        std::shared_ptr<filter> F_)
    :Act_(std::move(A_)), 
     Traj_(std::move(T_)),
     Filt_(std::move(F_))
    { }
    
    void Cal_forward_kinematics(double vel_cutoff_freq, double accel_cutoff_freq) {
        vel_cutoff_freq = max(vel_cutoff_freq, 1e-3);
        accel_cutoff_freq = max(accel_cutoff_freq, 1e-3);

        q_bi_old = q_bi;
        q_bi[0] = Act_->get_joint_angle(0);
        q_bi[1] = Act_->get_joint_angle(1);

        qdot_bi_tustin_old = qdot_bi_tustin;
        qdot_bi_tustin[0] = Filt_->tustin_derivative(q_bi[0], q_bi_old[0], qdot_bi_tustin_old[0], vel_cutoff_freq);
        qdot_bi_tustin[1] = Filt_->tustin_derivative(q_bi[1], q_bi_old[1], qdot_bi_tustin_old[1], vel_cutoff_freq);

        qddot_bi_tustin_old = qddot_bi_tustin;
        qddot_bi_tustin[0] = Filt_->tustin_derivative(qdot_bi_tustin[0], qdot_bi_tustin_old[0], qddot_bi_tustin_old[0], accel_cutoff_freq);
        qddot_bi_tustin[1] = Filt_->tustin_derivative(qdot_bi_tustin[1], qdot_bi_tustin_old[1], qddot_bi_tustin_old[1], accel_cutoff_freq);

        jacbXZ << L*sin(q_bi[0]), L*sin(q_bi[1]),
                   -L*cos(q_bi[0]), -L*cos(q_bi[1]);

        jacbXZ_trans = jacbXZ.transpose();
        jacbXZ_inv = jacbXZ.inverse();
        jacbXZ_trans_inv = jacbXZ_trans.inverse();

        posXZ[0] = - L*cos(q_bi[0]) - L*cos(q_bi[1]); // posX
        posXZ[1] = - L*sin(q_bi[0]) - L*sin(q_bi[1]); // posZ

        velXZ = jacbXZ * qdot_bi_tustin;
    }

    void Cal_model_params() {
        double n = 9;
        double jm = 0.018;

        // Jzz_thigh = Izz_thigh + m_thigh * pow(d_thigh, 2);
        // Jzz_shank = Izz_shank + m_shank * pow(d_shank, 2);

        // double M_bi_11 = Jzz_thigh + m_shank * pow(L, 2); // 0.024
        
        // double M_bi_12 = m_shank * d_shank * L * cos(q_bi[1] - q_bi[0]);
        // double M_bi_22 = Jzz_shank;

        // M_bi << M_bi_11, M_bi_12,
        //         M_bi_12, M_bi_22;
        // C_bi << -m_shank * d_shank * L * sin(q_bi[1] - q_bi[0]) * pow(qdot_bi_tustin[1], 2),
        //         m_shank * d_shank * L * sin(q_bi[1] - q_bi[0]) * pow(qdot_bi_tustin[0], 2);
        // G_bi << - g * (m_thigh * d_thigh + m_shank * L) * cos(q_bi[0]),
        //         - g * m_shank * d_shank * cos(q_bi[1]);

        //! Conventional 2-DOF model
        // M_bi << (I1 + m1 * pow(d1, 2)) + m2 * pow(L1, 2),    
        //          m2 * L1 * d2 * cos(q_bi[1] - q_bi[0]),
        //          m2 * L1 * d2 * cos(q_bi[1] - q_bi[0]),     
        //         (I2 + m2 * pow(d2, 2));
        // C_bi << -m2 * L1 * d2 * sin(q_bi[1] - q_bi[0]) * pow(qdot_bi_tustin[1], 2),
        //          m2 * L1 * d2 * sin(q_bi[1] - q_bi[0]) * pow(qdot_bi_tustin[0], 2);
        // G_bi << -g * (m1 * d1 + m2 * L1) * cos(q_bi[0]),
        //         -g * m2 * d2 * cos(q_bi[1]);

        //! Proposed 2-DOF model
        M_bi << (I1 + m1 * pow(d1, 2)) + (I4 + m4 * pow(d4, 2)) + m2 * pow(L1, 2),    
                (m2 * L1 * d2 + m4 * L3 * d4) * cos(q_bi[1] - q_bi[0]),
                (m2 * L1 * d2 + m4 * L3 * d4) * cos(q_bi[1] - q_bi[0]),                 
                (I2 + m2 * pow(d2, 2)) + (I3 + m3 * pow(d3, 2)) + m4 * pow(L3, 2);
        C_bi << -(m2 * L1 * d2 + m4 * L3 * d4) * sin(q_bi[1] - q_bi[0]) * pow(qdot_bi_tustin[1], 2),
                 (m2 * L1 * d2 + m4 * L3 * d4) * sin(q_bi[1] - q_bi[0]) * pow(qdot_bi_tustin[0], 2);
        G_bi << -g * (m1 * d1 + m2 * L1 + m4 * d4) * cos(q_bi[0]),
                -g * (m2 * d2 + m4 * L3 + m3 * d3) * cos(q_bi[1]);


        M_bi_taskspace = (jacbXZ * M_bi.inverse() * jacbXZ_trans).inverse(); // (JM^-1J^T)^-1
        M_bi_taskspace_nominal(0, 0) = M_bi_taskspace(0, 0);
        M_bi_taskspace_nominal(0, 1) = 0.0;
        M_bi_taskspace_nominal(1, 0) = 0.0;
        M_bi_taskspace_nominal(1, 1) = M_bi_taskspace(1, 1);

        M_bi_nominal = jacbXZ.transpose() * M_bi_taskspace_nominal * jacbXZ;  // Q is already applied

        // jacbXZ * M_bi_taskspace

    }
};


Kinematics::Kinematics(std::shared_ptr<Actuator> A_, std::shared_ptr<Trajectory> T_, std::shared_ptr<filter> F_)
:pimpl_(std::make_unique<Impl>(std::move(A_), std::move(T_), std::move(F_))) { }

Kinematics::~Kinematics() = default;

void Kinematics::Cal_forward_kinematics(double vel_cutoff_freq, double accel_cutoff_freq) {
    pimpl_->Cal_forward_kinematics(vel_cutoff_freq, accel_cutoff_freq);
}

void Kinematics::Cal_model_params() {
    pimpl_->Cal_model_params();
};

double Kinematics::get_L() {
    return pimpl_->L;
}

Vector2d Kinematics::get_q_bi() {
    return pimpl_->q_bi;
}

Vector2d Kinematics::get_qdot_bi_tustin() {
    return pimpl_->qdot_bi_tustin;
}

Vector2d Kinematics::get_qddot_bi_tustin() {
    return pimpl_->qddot_bi_tustin;
}   

Vector2d Kinematics::get_posXZ() {
    return pimpl_->posXZ;
}

Vector2d Kinematics::get_velXZ(){
    return pimpl_->velXZ;
}

Matrix2d Kinematics::get_jacbXZ() {
    return pimpl_->jacbXZ;
}

Matrix2d Kinematics::get_jacbXZ_inv() {
    return pimpl_->jacbXZ_inv;
}

Matrix2d Kinematics::get_jacbXZ_transpose() {
    return pimpl_->jacbXZ_trans;
}

Matrix2d Kinematics::get_jacbXZ_transpose_inv() {
    return pimpl_->jacbXZ_trans_inv;
}

Matrix2d Kinematics::get_M_bi() {
    return pimpl_->M_bi;
}

Vector2d Kinematics::get_C_bi() {
    return pimpl_->C_bi;
}

Vector2d Kinematics::get_G_bi() {
    return pimpl_->G_bi;
}

Matrix2d Kinematics::get_M_bi_taskspace() {
    return pimpl_->M_bi_taskspace;
}

Matrix2d Kinematics::get_M_bi_taskspace_nominal() {
    return pimpl_->M_bi_taskspace_nominal;
}

Matrix2d Kinematics::get_M_bi_nominal()
{
    return pimpl_->M_bi_nominal;
}
