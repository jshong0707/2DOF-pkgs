#include "Controller.hpp"
#include "filter.hpp"
#include <cmath>        // std::acos
#include <utility>      // std::move
#include <Eigen/Core>
#include "inter_process_state_manager.hpp"

using Eigen::Vector2d;
using namespace std;


struct Controller::Impl
{
    std::shared_ptr<filter>     filter_;

    // Sampling time
    double Ts = 0.001;
    double t = 0;

    // Parameters for joint space position PD controller
    Eigen::Vector2d q_bi_error[4]      = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 
    Eigen::Vector2d q_bi_error_old[4]  = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 
    Eigen::Vector2d q_bi_P_term[4]     = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};    
    Eigen::Vector2d q_bi_P_term_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 
    Eigen::Vector2d q_bi_I_term[4]     = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};    
    Eigen::Vector2d q_bi_I_term_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 
    Eigen::Vector2d q_bi_D_term[4]     = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 
    Eigen::Vector2d q_bi_D_term_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 
    Eigen::Vector2d q_bi_PID_output[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 

    Eigen::Vector2d q_bi_KP[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 
    Eigen::Vector2d q_bi_KI[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()}; 
    Eigen::Vector2d q_bi_KD[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d q_bi_PID_cutoff[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};

    // Parameters for XZ task space position PID controller
    Eigen::Vector2d posXZ_error[4]      = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_error_old[4]  = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_P_term[4]     = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_P_term_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_I_term[4]     = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_I_term_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_D_term[4]     = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_D_term_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_PID_output[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};

    Eigen::Vector2d posXZ_KP[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_KI[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_KD[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_PID_cutoff[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};

    // Parameters for XZ task space DOB controller    
    Eigen::Vector2d rhs_dob[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d rhs_dob_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d lhs_dob[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d lhs_dob_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d rhs_dob_LPF[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d rhs_dob_LPF_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d lhs_dob_LPF[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d lhs_dob_LPF_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d tauDist_hat[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};

    Eigen::Vector2d XZ_Taskspace_DOB_cutoff[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};

    // Parameters for XZ task space FOB
    Eigen::Vector2d rhs_fob[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d rhs_fob_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d lhs_fob[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d lhs_fob_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d rhs_fob_LPF[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d rhs_fob_LPF_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d lhs_fob_LPF[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d lhs_fob_LPF_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d tauExt_hat[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d F_ext_hat[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d F_ext_hat_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d F_ext_hat_old2[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};

    // Parameters for XZ task space admittance
    Eigen::Vector2d posXZ_omega[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_zeta[4]  = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_ks[4]     = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d posXZ_admittance_cutoff[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};

    Eigen::Vector2d ad_M[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d ad_B[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d ad_K[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d deltaPos[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d deltaPos_old[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};
    Eigen::Vector2d deltaPos_old2[4] = {Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero(), Vector2d::Zero()};

    Eigen::Vector2d FL_ctrl_input, FR_ctrl_input;
    Eigen::Vector2d RL_ctrl_input, RR_ctrl_input;

    Eigen::Vector2d FL_Joint_input, FR_Joint_input;
    Eigen::Vector2d RL_Joint_input, RR_Joint_input;

    Eigen::Vector2d dyn_tau = Vector2d::Zero();
    
    Impl(std::shared_ptr<filter> F_):filter_(std::move(F_)) { }
    Vector2d q_bi_PID(int Leg_num, const Vector2d& q_bi_ref, const Vector2d& q_bi)
    {
        // Vector2d fc   = q_bi_PID_cutoff[Leg_num].cwiseMax(1e-3);
        Vector2d fc   = Vector2d::Constant(100);
        Vector2d tau  = (2.0 * M_PI * fc).cwiseInverse();     // tau = 1/(2πfc)
        Vector2d Ts_v = Vector2d::Constant(Ts);
        Vector2d den  = 2.0 * tau + Ts_v;                     // 요소별 분모


        q_bi_KP[Leg_num] = Vector2d::Constant(30);
        q_bi_KI[Leg_num] = Vector2d::Constant(0);
        q_bi_KD[Leg_num] = Vector2d::Constant(0.5);

        q_bi_error[Leg_num] = q_bi_ref - q_bi;


        q_bi_P_term[Leg_num] = q_bi_KP[Leg_num].cwiseProduct(q_bi_error[Leg_num]);
        q_bi_I_term[Leg_num]  = q_bi_KI[Leg_num].cwiseProduct((Ts/2.0)*(q_bi_error[Leg_num] + q_bi_error_old[Leg_num])) + q_bi_I_term_old[Leg_num];
        q_bi_D_term[Leg_num] = 2.0 * q_bi_KD[Leg_num].cwiseProduct((q_bi_error[Leg_num] - q_bi_error_old[Leg_num]).cwiseQuotient(den))
                                + q_bi_D_term_old[Leg_num].cwiseProduct((2.0 * tau - Ts_v).cwiseQuotient(den));
        
        q_bi_PID_output[Leg_num] = q_bi_P_term[Leg_num] + q_bi_I_term[Leg_num] + q_bi_D_term[Leg_num];

        q_bi_error_old[Leg_num] = q_bi_error[Leg_num];
        q_bi_P_term_old[Leg_num] = q_bi_P_term[Leg_num];
        q_bi_I_term_old[Leg_num] = q_bi_I_term[Leg_num];
        q_bi_D_term_old[Leg_num] = q_bi_D_term[Leg_num];
        
        return q_bi_PID_output[Leg_num];
    }
    
    Vector2d posXZ_PID(int Leg_num, const Vector2d& posXZ_ref, const Vector2d& posXZ)
    {
        Vector2d fc   = posXZ_PID_cutoff[Leg_num].cwiseMax(1e-3);
        Vector2d tau  = (2.0 * M_PI * fc).cwiseInverse();     // tau = 1/(2πfc)
        Vector2d Ts_v = Vector2d::Constant(Ts);
        Vector2d den  = 2.0 * tau + Ts_v;                     // 요소별 분모

        posXZ_error[Leg_num] = posXZ_ref - posXZ;

        posXZ_P_term[Leg_num]  = posXZ_KP[Leg_num].cwiseProduct(posXZ_error[Leg_num]);
     
        posXZ_I_term[Leg_num]  = posXZ_KI[Leg_num].cwiseProduct((Ts/2.0)*(posXZ_error[Leg_num] + posXZ_error_old[Leg_num])) + posXZ_I_term_old[Leg_num];
     
        posXZ_D_term[Leg_num]  = 2.0 * posXZ_KD[Leg_num].cwiseProduct((posXZ_error[Leg_num] - posXZ_error_old[Leg_num]).cwiseQuotient(den))
                                + posXZ_D_term_old[Leg_num].cwiseProduct((2.0 * tau - Ts_v).cwiseQuotient(den));
     
        posXZ_PID_output[Leg_num] = posXZ_P_term[Leg_num] + posXZ_I_term[Leg_num] + posXZ_D_term[Leg_num];
        
        posXZ_error_old[Leg_num] = posXZ_error[Leg_num];
        posXZ_P_term_old[Leg_num] = posXZ_P_term[Leg_num];
        posXZ_I_term_old[Leg_num] = posXZ_I_term[Leg_num];
        posXZ_D_term_old[Leg_num] = posXZ_D_term[Leg_num];

        return posXZ_PID_output[Leg_num];
    }


    // Vector2d XZ_Taskspace_DOB(int Leg_num, const Matrix2d& M_bi_nominal, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin)
    // {
    //     XZ_Taskspace_DOB_cutoff[Leg_num] = XZ_Taskspace_DOB_cutoff[Leg_num].cwiseMax(1e-3);

    //     lhs_dob_old[Leg_num] = lhs_dob[Leg_num];
    //     rhs_dob_old[Leg_num] = rhs_dob[Leg_num];

    //     lhs_dob[Leg_num] = tau_bi_input;
    //     rhs_dob[Leg_num] = M_bi_nominal * qddot_bi_tustin;

        
    //     lhs_dob_LPF_old[Leg_num] = lhs_dob_LPF[Leg_num];
    //     rhs_dob_LPF_old[Leg_num] = rhs_dob_LPF[Leg_num];

        
    //     lhs_dob_LPF[Leg_num][0] = filter_->lowpassfilter(lhs_dob[Leg_num][0], lhs_dob_old[Leg_num][0], lhs_dob_LPF_old[Leg_num][0], XZ_Taskspace_DOB_cutoff[Leg_num][0]); //x
    //     lhs_dob_LPF[Leg_num][1] = filter_->lowpassfilter(lhs_dob[Leg_num][1], lhs_dob_old[Leg_num][1], lhs_dob_LPF_old[Leg_num][1], XZ_Taskspace_DOB_cutoff[Leg_num][1]); //z
    //     rhs_dob_LPF[Leg_num][0] = filter_->lowpassfilter(rhs_dob[Leg_num][0], rhs_dob_old[Leg_num][0], rhs_dob_LPF_old[Leg_num][0], XZ_Taskspace_DOB_cutoff[Leg_num][0]); //x
    //     rhs_dob_LPF[Leg_num][1] = filter_->lowpassfilter(rhs_dob[Leg_num][1], rhs_dob_old[Leg_num][1], rhs_dob_LPF_old[Leg_num][1], XZ_Taskspace_DOB_cutoff[Leg_num][1]); //z

    //     tauDist_hat[Leg_num] = rhs_dob_LPF[Leg_num] - lhs_dob_LPF[Leg_num];

    //     return tauDist_hat[Leg_num];
    // }

    Vector2d XZ_Taskspace_DOB(int Leg_num, const Matrix2d& M_bi, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin, Vector2d C_term, Vector2d G_term)
    {
        XZ_Taskspace_DOB_cutoff[Leg_num] = XZ_Taskspace_DOB_cutoff[Leg_num].cwiseMax(1e-3);

        lhs_dob_old[Leg_num] = lhs_dob[Leg_num];
        rhs_dob_old[Leg_num] = rhs_dob[Leg_num];

        lhs_dob[Leg_num] = tau_bi_input;
        rhs_dob[Leg_num] = M_bi * qddot_bi_tustin + C_term + G_term;

        
        lhs_dob_LPF_old[Leg_num] = lhs_dob_LPF[Leg_num];
        rhs_dob_LPF_old[Leg_num] = rhs_dob_LPF[Leg_num];

        
        lhs_dob_LPF[Leg_num][0] = filter_->lowpassfilter(lhs_dob[Leg_num][0], lhs_dob_old[Leg_num][0], lhs_dob_LPF_old[Leg_num][0], XZ_Taskspace_DOB_cutoff[Leg_num][0]); //x
        lhs_dob_LPF[Leg_num][1] = filter_->lowpassfilter(lhs_dob[Leg_num][1], lhs_dob_old[Leg_num][1], lhs_dob_LPF_old[Leg_num][1], XZ_Taskspace_DOB_cutoff[Leg_num][1]); //z
        rhs_dob_LPF[Leg_num][0] = filter_->lowpassfilter(rhs_dob[Leg_num][0], rhs_dob_old[Leg_num][0], rhs_dob_LPF_old[Leg_num][0], XZ_Taskspace_DOB_cutoff[Leg_num][0]); //x
        rhs_dob_LPF[Leg_num][1] = filter_->lowpassfilter(rhs_dob[Leg_num][1], rhs_dob_old[Leg_num][1], rhs_dob_LPF_old[Leg_num][1], XZ_Taskspace_DOB_cutoff[Leg_num][1]); //z

        tauDist_hat[Leg_num] = rhs_dob_LPF[Leg_num] - lhs_dob_LPF[Leg_num];

        return tauDist_hat[Leg_num];
    }

    Vector2d XZ_Taskspace_FOB(int Leg_num, const Matrix2d& jacbXZ_trans_inv, const Matrix2d& M_bi, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin, Vector2d C_term, Vector2d G_term)
    {
        posXZ_admittance_cutoff[Leg_num] = posXZ_admittance_cutoff[Leg_num].cwiseMax(1e-3);

        lhs_fob_old[Leg_num] = lhs_fob[Leg_num];
        rhs_fob_old[Leg_num] = rhs_fob[Leg_num];

        lhs_fob[Leg_num] = jacbXZ_trans_inv * tau_bi_input;
        rhs_fob[Leg_num] = jacbXZ_trans_inv * (M_bi * qddot_bi_tustin + C_term + G_term);

        dyn_tau = rhs_fob[Leg_num];

        lhs_fob_LPF_old[Leg_num] = lhs_fob_LPF[Leg_num];
        rhs_fob_LPF_old[Leg_num] = rhs_fob_LPF[Leg_num];

        lhs_fob_LPF[Leg_num][0] = filter_->lowpassfilter(lhs_fob[Leg_num][0], lhs_fob_old[Leg_num][0], lhs_fob_LPF_old[Leg_num][0], posXZ_admittance_cutoff[Leg_num][0]); //x
        lhs_fob_LPF[Leg_num][1] = filter_->lowpassfilter(lhs_fob[Leg_num][1], lhs_fob_old[Leg_num][1], lhs_fob_LPF_old[Leg_num][1], posXZ_admittance_cutoff[Leg_num][1]); //z
        rhs_fob_LPF[Leg_num][0] = filter_->lowpassfilter(rhs_fob[Leg_num][0], rhs_fob_old[Leg_num][0], rhs_fob_LPF_old[Leg_num][0], posXZ_admittance_cutoff[Leg_num][0]); //x
        rhs_fob_LPF[Leg_num][1] = filter_->lowpassfilter(rhs_fob[Leg_num][1], rhs_fob_old[Leg_num][1], rhs_fob_LPF_old[Leg_num][1], posXZ_admittance_cutoff[Leg_num][1]); //z

        F_ext_hat[Leg_num] = - 1.0 *(lhs_fob[Leg_num] - rhs_fob[Leg_num]);

        return F_ext_hat[Leg_num];
    }

    Vector2d posXZ_Admittance_Ctrl(int Leg_num, Vector2d F_ext)
    {   
        F_ext_hat[Leg_num] = F_ext;
        
        deltaPos_old2[Leg_num] = deltaPos_old[Leg_num];
        deltaPos_old[Leg_num] = deltaPos[Leg_num];

        Vector2d c1 = Vector2d::Zero();
        Vector2d c2 = Vector2d::Zero();
        Vector2d c3 = Vector2d::Zero();

        c1[0] = 4 * ad_M[Leg_num][0] + 2 * ad_B[Leg_num][0] * Ts + ad_K[Leg_num][0] * pow(Ts, 2);
        c1[1] = 4 * ad_M[Leg_num][1] + 2 * ad_B[Leg_num][1] * Ts + ad_K[Leg_num][1] * pow(Ts, 2);
        c2[0] = -8 * ad_M[Leg_num][0] + 2 * ad_K[Leg_num][0] * pow(Ts, 2);
        c2[1] = -8 * ad_M[Leg_num][1] + 2 * ad_K[Leg_num][1] * pow(Ts, 2);
        c3[0] = 4 * ad_M[Leg_num][0] - 2 * ad_B[Leg_num][0] * Ts + ad_K[Leg_num][0] * pow(Ts, 2);
        c3[1] = 4 * ad_M[Leg_num][1] - 2 * ad_B[Leg_num][1] * Ts + ad_K[Leg_num][1] * pow(Ts, 2);

        deltaPos[Leg_num][0] = (pow(Ts, 2) * F_ext_hat[Leg_num][0] + 2 * pow(Ts, 2) * F_ext_hat_old[Leg_num][0] +
                                pow(Ts, 2) * F_ext_hat_old2[Leg_num][0] - c2[0] * deltaPos_old[Leg_num][0] - c3[0] * deltaPos_old2[Leg_num][0]) / c1[0]; //x
        deltaPos[Leg_num][1] = (pow(Ts, 2) * F_ext_hat[Leg_num][1] + 2 * pow(Ts, 2) * F_ext_hat_old[Leg_num][1] +
                                pow(Ts, 2) * F_ext_hat_old2[Leg_num][1] - c2[1] * deltaPos_old[Leg_num][1] - c3[1] * deltaPos_old2[Leg_num][1]) / c1[1]; //z

        deltaPos[Leg_num][0] = 0; //! x off 

        F_ext_hat_old2[Leg_num] = F_ext_hat_old[Leg_num];
        F_ext_hat_old[Leg_num] = F_ext_hat[Leg_num];

        return deltaPos[Leg_num];
    };

    void get_gain()
    {
        auto& shm = InterProcessStateManager::getInstance(); // 이미 생성된 싱글턴
        auto acc = shm.getSafeAccess();                      // lock 자동
        
        posXZ_KP[0][0] = 10 * acc->gui_cmd.kp_x[0]; //x 
        posXZ_KP[0][1] = 10 * acc->gui_cmd.kp_z[0]; //z 
        posXZ_KI[0][0] = 10 * acc->gui_cmd.ki_x[0]; //x 
        posXZ_KI[0][1] = 10 * acc->gui_cmd.ki_z[0]; //z 
        posXZ_KD[0][0] = 10 * acc->gui_cmd.kd_x[0]; //x 
        posXZ_KD[0][1] = 10 * acc->gui_cmd.kd_z[0]; //z
        posXZ_PID_cutoff[0][0] = acc->gui_cmd.d_cutoff_x[0]; //x 
        posXZ_PID_cutoff[0][1] = acc->gui_cmd.d_cutoff_z[0]; //z

        XZ_Taskspace_DOB_cutoff[0][0] = acc->gui_cmd.dob_hip_cutoff[0]; //hip
        XZ_Taskspace_DOB_cutoff[0][1] = acc->gui_cmd.dob_knee_cutoff[0]; //knee

        posXZ_omega[0][0] = acc->gui_cmd.omega_x[0]; //x 
        posXZ_omega[0][1] = acc->gui_cmd.omega_z[0]; //z
        posXZ_zeta[0][0] = acc->gui_cmd.zeta_x[0]; //x
        posXZ_zeta[0][1] = acc->gui_cmd.zeta_z[0]; //z
        posXZ_ks[0][0] = acc->gui_cmd.ks_x[0]; //x
        posXZ_ks[0][1] = acc->gui_cmd.ks_z[0]; //z
        posXZ_admittance_cutoff[0][0] = acc->gui_cmd.admittance_cutoff_x[0]; //x
        posXZ_admittance_cutoff[0][1] = acc->gui_cmd.admittance_cutoff_z[0]; //z

        ad_M[0][0] = posXZ_ks[0][0] / pow(posXZ_omega[0][0], 2); //x
        ad_M[0][1] = posXZ_ks[0][1] / pow(posXZ_omega[0][1], 2); //z
        ad_B[0][0] = 2 * posXZ_zeta[0][0] * posXZ_ks[0][0] / posXZ_omega[0][0]; //x
        ad_B[0][1] = 2 * posXZ_zeta[0][1] * posXZ_ks[0][1] / posXZ_omega[0][1]; //z
        ad_K[0][0] = posXZ_ks[0][0]; //x
        ad_K[0][1] = posXZ_ks[0][1]; //z
    }
};

Controller::Controller(std::shared_ptr<filter> F_)
    : pimpl_(std::make_unique<Impl>(std::move(F_))) { }

Controller::~Controller() = default;

Vector2d Controller::q_bi_PID(int Leg_num, const Vector2d& q_bi_ref, const Vector2d& q_bi)
{
    pimpl_->get_gain();
    return pimpl_->q_bi_PID(Leg_num, q_bi_ref, q_bi);
}


Vector2d Controller::posXZ_PID(int Leg_num, const Vector2d& posXZ_ref, const Vector2d& posXZ)
{
    pimpl_->get_gain();
    return pimpl_->posXZ_PID(Leg_num, posXZ_ref, posXZ);
}

// Vector2d Controller::XZ_Taskspace_DOB(int Leg_num, const Matrix2d& M_bi_nominal, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin)
// {
//     return pimpl_->XZ_Taskspace_DOB(Leg_num, M_bi_nominal, tau_bi_input, qddot_bi_tustin);
// }

Vector2d Controller::XZ_Taskspace_DOB(int Leg_num, const Matrix2d& M_bi, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin, Vector2d C_term, Vector2d G_term)
{
    return pimpl_->XZ_Taskspace_DOB(Leg_num, M_bi, tau_bi_input, qddot_bi_tustin, C_term, G_term);
}

Vector2d Controller::XZ_Taskspace_FOB(int Leg_num, const Matrix2d& jacbXZ_trans_inv, const Matrix2d& M_bi, const Vector2d& tau_bi_input, const Vector2d& qddot_bi_tustin, Vector2d C_term, Vector2d G_term)
{
    return pimpl_->XZ_Taskspace_FOB(Leg_num, jacbXZ_trans_inv, M_bi, tau_bi_input, qddot_bi_tustin, C_term, G_term);
}

Vector2d Controller::posXZ_Admittance_Ctrl(int Leg_num, Vector2d F_ext)
{
    return pimpl_->posXZ_Admittance_Ctrl(Leg_num, F_ext);
}

void Controller::get_gain()
{
    pimpl_->get_gain();
}

Vector2d Controller::get_deltaPos()
{
    return pimpl_->deltaPos[0];
}

Vector2d Controller::get_tauDist_hat()
{
    return pimpl_->tauDist_hat[0];
}

Vector2d Controller::get_F_ext_hat()
{
    return pimpl_->F_ext_hat[0];
}

void Controller::get_t(double time)
{
    pimpl_->t = time;
}

Vector2d Controller::get_dyn_tau()
{
    return pimpl_->dyn_tau;
}