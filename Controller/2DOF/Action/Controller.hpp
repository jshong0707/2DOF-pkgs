#pragma once

#include <memory>
#include <Eigen/Core>


using namespace Eigen;

class filter;

class Controller
{
public:
    Controller(std::shared_ptr<filter> Filt_);
    ~Controller();                       // out-of-line dtor for pimpl

    // Biarticular Joint Space level controller
    Vector2d q_bi_PID(int Leg_num, const Vector2d& q_bi_ref, const Vector2d& q_bi);

    // XZ Task Space level controller
    Vector2d posXZ_PID(int Leg_num, const Vector2d& posXZ_ref, const Vector2d& posXZ);
    //Vector2d XZ_Taskspace_DOB(int Leg_num, const Matrix2d& M_bi_nominal, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin);
    Vector2d XZ_Taskspace_DOB(int Leg_num, const Matrix2d& M_bi, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin, Vector2d C_term, Vector2d G_term);
    Vector2d XZ_Taskspace_FOB(int Leg_num, const Matrix2d& jacbXZ_trans_inv, const Matrix2d& M_bi, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin, Vector2d C_term, Vector2d G_term);
    Vector2d posXZ_Admittance_Ctrl(int Leg_num, Vector2d F_ext);
    Vector2d get_dyn_tau();
    
    // Control gains getter function from GUI
    void get_gain();

    Vector2d get_deltaPos();

    Vector2d get_tauDist_hat();
    Vector2d get_F_ext_hat();
    void get_t(double time);

private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;
};
