#include "Trajectory.hpp"


struct Trajectory::Impl{
    // Variables for temporal trajectory
    Vector2d Taskpos_ref = Vector2d::Zero();

    // Variables for homing
    double homing_t_init = 0; // T0 (second)
    double homing_duration = 5; // ΔT (second)

    Vector2d homing_q_bi_init{0, 0}; // q_m, q_b (radian)
    Vector2d homing_qdot_bi_init = Vector2d::Zero(); // qdot_m, qdot_b (radian/s)
    Vector2d homing_qddot_bi_init = Vector2d::Zero(); // qddot_m, qddot_b (radian/s^2)

    Vector2d homing_q_bi_fin{M_PI/4, 3*M_PI/4}; // q_m, q_b (radian)
    Vector2d homing_qdot_bi_fin = Vector2d::Zero(); // qdot_m, qdot_b (radian/s)
    Vector2d homing_qddot_bi_fin = Vector2d::Zero(); // qddot_m, qddot_b (radian/s^2)

    double qm_homing_traj_coeff[6] = {0, 0, 0, 0, 0, 0};
    double qb_homing_traj_coeff[6] = {0, 0, 0, 0, 0, 0};

    int N_Task = 1;  // 0: Hold, 1: Squat, 2: Circle, 3: Jumping
    
    Impl()
    {
        
    }

    void set_holding_traj(Vector2d target_Taskpos)
    {
        Taskpos_ref = target_Taskpos;
    }

    void set_homing_traj(double current_t, Vector2d current_Jointpos)
    {
        homing_t_init = current_t;                // 시작 시각을 고정
        homing_q_bi_init = current_Jointpos;      // 시작 자세 고정

        double qm_helper_term_0 = homing_q_bi_fin[0] - (homing_q_bi_init[0] + homing_qdot_bi_init[0]*homing_duration + (1.0/2.0)*homing_qddot_bi_init[0]*pow(homing_duration, 2));
        double qm_helper_term_1 = homing_qdot_bi_fin[0] - (homing_qdot_bi_init[0] + homing_qddot_bi_init[0]*homing_duration);
        double qm_helper_term_2 = homing_qddot_bi_fin[0] - homing_qddot_bi_init[0];
        qm_homing_traj_coeff[0] = homing_q_bi_init[0];
        qm_homing_traj_coeff[1] = homing_qdot_bi_init[0];
        qm_homing_traj_coeff[2] = homing_qddot_bi_init[0]/2.0;
        qm_homing_traj_coeff[3] = (10.0/pow(homing_duration, 3)) * qm_helper_term_0 - (4.0/pow(homing_duration, 2)) * qm_helper_term_1 + (1.0/(2*homing_duration)) * qm_helper_term_2;
        qm_homing_traj_coeff[4] = -(15.0/pow(homing_duration, 4)) * qm_helper_term_0 + (7.0/pow(homing_duration, 3)) * qm_helper_term_1 - (1.0/pow(homing_duration, 2)) * qm_helper_term_2;
        qm_homing_traj_coeff[5] = (6.0/pow(homing_duration, 5)) * qm_helper_term_0 - (3.0/pow(homing_duration, 4)) * qm_helper_term_1 + (1.0/(2*pow(homing_duration, 3))) * qm_helper_term_2;

        double qb_helper_term_0 = homing_q_bi_fin[1] - (homing_q_bi_init[1] + homing_qdot_bi_init[1]*homing_duration + (1.0/2.0)*homing_qddot_bi_init[1]*pow(homing_duration, 2));
        double qb_helper_term_1 = homing_qdot_bi_fin[1] - (homing_qdot_bi_init[1] + homing_qddot_bi_init[1]*homing_duration);
        double qb_helper_term_2 = homing_qddot_bi_fin[1] - homing_qddot_bi_init[1];
        qb_homing_traj_coeff[0] = homing_q_bi_init[1];
        qb_homing_traj_coeff[1] = homing_qdot_bi_init[1];
        qb_homing_traj_coeff[2] = homing_qddot_bi_init[1]/2.0;
        qb_homing_traj_coeff[3] = (10.0/pow(homing_duration, 3)) * qb_helper_term_0 - (4.0/pow(homing_duration, 2)) * qb_helper_term_1 + (1.0/(2*homing_duration)) * qb_helper_term_2;
        qb_homing_traj_coeff[4] = -(15.0/pow(homing_duration, 4)) * qb_helper_term_0 + (7.0/pow(homing_duration, 3)) * qb_helper_term_1 - (1.0/pow(homing_duration, 2)) * qb_helper_term_2;
        qb_homing_traj_coeff[5] = (6.0/pow(homing_duration, 5)) * qb_helper_term_0 - (3.0/pow(homing_duration, 4)) * qb_helper_term_1 + (1.0/(2*pow(homing_duration, 3))) * qb_helper_term_2;
    }

    Vector2d get_homing_traj(double t, double L)
    {
        Vector2d homing_q_bi = Vector2d::Zero();
        // if(t < homing_t_init){
        //     homing_q_bi[0] = homing_q_bi_init[0];
        //     homing_q_bi[1] = homing_q_bi_init[1];
        // }
        // else if(t > homing_t_init + homing_duration){
        //     homing_q_bi[0] = homing_q_bi_fin[0];
        //     homing_q_bi[1] = homing_q_bi_fin[1];
        // }
        // else {
        //     homing_q_bi[0] = qm_homing_traj_coeff[0] + qm_homing_traj_coeff[1]*(t-homing_t_init) + qm_homing_traj_coeff[2]*pow((t-homing_t_init), 2) + qm_homing_traj_coeff[3]*pow((t-homing_t_init), 3) + qm_homing_traj_coeff[4]*pow((t-homing_t_init), 4) + qm_homing_traj_coeff[5]*pow((t-homing_t_init), 5);
        //     homing_q_bi[1] = qb_homing_traj_coeff[0] + qb_homing_traj_coeff[1]*(t-homing_t_init) + qb_homing_traj_coeff[2]*pow((t-homing_t_init), 2) + qb_homing_traj_coeff[3]*pow((t-homing_t_init), 3) + qb_homing_traj_coeff[4]*pow((t-homing_t_init), 4) + qb_homing_traj_coeff[5]*pow((t-homing_t_init), 5);
        // }
        if (t > homing_duration){
            homing_q_bi[0] = homing_q_bi_fin[0];
            homing_q_bi[1] = homing_q_bi_fin[1];
        }
        else {
            homing_q_bi[0] = qm_homing_traj_coeff[0] + qm_homing_traj_coeff[1]*t + qm_homing_traj_coeff[2]*pow(t, 2) + qm_homing_traj_coeff[3]*pow(t, 3) + qm_homing_traj_coeff[4]*pow(t, 4) + qm_homing_traj_coeff[5]*pow(t, 5);
            homing_q_bi[1] = qb_homing_traj_coeff[0] + qb_homing_traj_coeff[1]*t + qb_homing_traj_coeff[2]*pow(t, 2) + qb_homing_traj_coeff[3]*pow(t, 3) + qb_homing_traj_coeff[4]*pow(t, 4) + qb_homing_traj_coeff[5]*pow(t, 5);
        }

        Taskpos_ref[0] = - L*cos(homing_q_bi[0]) - L*cos(homing_q_bi[1]); //x
        Taskpos_ref[1] = - L*sin(homing_q_bi[0]) - L*sin(homing_q_bi[1]); //z

        return Taskpos_ref;
    }

    Vector2d swing_traj(double t)
    {
        double  f = 0.8;
        // f = 0.2*sin(0.2*t);

        // if(t < 3)
        // {
        //     f = 0;
        //     Taskpos_ref[0] = 0 + 0.05*sin(2*M_PI*f*t);
        //     Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*t);
        
        // }
        // else if(t > 3 && t < 8)
        // {
        //     f = 0.2;
        //     Taskpos_ref[0] = 0 + 0.05*sin(2*M_PI*f*(t-3));
        //     Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*(t-3));
        
        // }
        // else if(t > 8 && t < 13)
        // {
        //     f = 0.4;
        //     Taskpos_ref[0] = 0 + 0.05*sin(2*M_PI*f*(t-8));
        //     Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*(t-8));

        // }
        // else if(t > 13 && t < 18)
        // {
        //     f = 0.6;
        //     Taskpos_ref[0] = 0 + 0.05*sin(2*M_PI*f*(t-13));
        //     Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*(t-13));

        // }
        // else if (t > 18 && t < 23)
        // {
        //     f = 0.8;
        //     Taskpos_ref[0] = 0 - 0.05*sin(2*M_PI*f*(t-18));
        //     Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*(t-18));

        // }
        // else if (t > 23 && t < 28)
        // {
        //     f = 1;
        //     Taskpos_ref[0] = 0 - 0.05*sin(2*M_PI*f*(t-23));
        //     Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*(t-23));
        // }
        // else if (t > 28 && t < 33)
        // {
        //     f = 1.2;
        //     Taskpos_ref[0] = 0 - 0.05*sin(2*M_PI*f*(t-28));
        //     Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*(t-28));
        // }
        // else if (t > 33 && t < 43)
        // {
        //     f = 0.1;
        //     Taskpos_ref[0] = 0 - 0.05*sin(2*M_PI*f*(t-33));
        //     Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*(t-33));
        // }
        // else
        // {
        //     f = 0;
        // }

        // //! Initial Position
        // if(t < 2)
        // {
        //     f = 0;
        //     Taskpos_ref[0] = -0.05 + 0.05*cos(2*M_PI/4*t);
        //     Taskpos_ref[1] = -0.3536;
        // }
        // else
        // {
        // // cout << t << endl;
        //     Taskpos_ref[0] = -0.1;
        //     Taskpos_ref[1] = -0.3536;
        // }


        // Taskpos_ref[0] = 0.05*cos(2*M_PI*f*t) - 0.05;

        Taskpos_ref[0] = 0;
        // Taskpos_ref[1] = -0.2536 - 0.1*cos(2*M_PI*f*t);
        Taskpos_ref[1] = -0.3536;
        

        return Taskpos_ref;
        // return circle_traj(t);
        
    }

    Vector2d Squat(double t)
    {
        double f = 4;
        Taskpos_ref[0] = 0;
        Taskpos_ref[1] = -0.3536 + 0.12*(1 - cos(2*M_PI*f*t))/2.0;



        return Taskpos_ref;
    }

    Vector2d circle_traj(double t)
    {
        constexpr double T0 = 2.0;
        constexpr double T1 = T0 + 5.0;
        constexpr double T2 = T1 + 5.0;
        constexpr double T3 = T2 + 5.0;
        constexpr double T4 = T3 + 5.0;
        constexpr double T5 = T4 + 5.0;
        constexpr double T6 = T5 + 5.0;
        constexpr double T7 = T6 + 4.0;

        constexpr double X_amp = 0.05;
        constexpr double Z_amp = X_amp;
        
        constexpr double init_x = 0.05;
        constexpr double init_z = -0.3536;

        constexpr double x_hompos = 0;
        constexpr double z_hompos = -0.3536;
        constexpr double circle_center_x = init_x - X_amp;
        constexpr double circle_center_z = init_z;
        
        if(t < T0)
        {
            Taskpos_ref[0] = init_x/2 - init_x/2*cos(2*M_PI/(2*T0)*t);
            Taskpos_ref[1] = (init_z - z_hompos)/2 - (init_z - z_hompos)/2*cos(2*M_PI/(2*T0)*t) + z_hompos; 
            return Taskpos_ref;
        }

        struct FrequencyWindow
        {
            double start;
            double end;
            double frequency;
        };

        static constexpr FrequencyWindow windows[] = {
            {T0, T1, 0.2},
            {T1, T2, 0.4},
            {T2, T3, 0.6},
            {T3, T4, 0.8},
            {T4, T5, 1.0},
            {T5, T6, 1.2},
            {T6, T7, 0.5}
        };

        double accumulated_phase = 0.0;
        for (const auto& window : windows)
        {
            const double duration = window.end - window.start;

            if (t >= window.end)
            {
                accumulated_phase += 2*M_PI*window.frequency*duration;
                continue;
            }

            if (t >= window.start && t < window.end)
            {
                const double theta = accumulated_phase + 2*M_PI*window.frequency*(t - window.start);
                Taskpos_ref[0] = circle_center_x + X_amp*cos(theta);
                Taskpos_ref[1] = circle_center_z + Z_amp*cos(theta + M_PI/2.0); // backward로 할꺼면 theta - M_PI/2.0
                return Taskpos_ref;
            }
        }

        Taskpos_ref[0] = circle_center_x + X_amp*cos(accumulated_phase);
        Taskpos_ref[1] = circle_center_z + Z_amp*cos(accumulated_phase + M_PI/2.0); // backward로 할꺼면 accumulated_phase - M_PI/2.0
        return Taskpos_ref;
    }

    Vector2d Jumping(double t)
    {
        Taskpos_ref[0] = 0;
        Taskpos_ref[1] = -0.3536;
        
        double crouch = 0.15;
        double stretch = 0.2;
        double z0 = -0.3536;
        double T0 = 1;
        double T1 = T0 + 0.5;
        double T2 = T1 + 0.1; // 가속 시간:  0.05, Saturation: 100
        double T3 = T2 + 0.08;
        double T4 = T3 + 0.05; 

        if(t < T0)
        {
            Taskpos_ref[0] = 0;
            Taskpos_ref[1] = z0 + crouch*(1 - cos(M_PI/T0*t))/2;
        }
        else if(t > T0 && t < T1)
        {
            Taskpos_ref[0] = 0;
            Taskpos_ref[1] = z0 + crouch;
        }
        else if(t > T1 && t < T2)
        {
            Taskpos_ref[0] = 0;
            Taskpos_ref[1] = -0.2036 - stretch * (t - T1)/(T2-T1); 
        }
        else if (t > T2 && t < T3)
        {
            Taskpos_ref[0] = 0;
            Taskpos_ref[1] = -0.4036;
            
        }
        else if (t > T3 && t < T4)
        {
            Taskpos_ref[0] = 0;
            const double ratio = (t - T3)/(T4 - T3); // fold back toward -0.3536
            Taskpos_ref[1] = -0.4036 + ( -0.2536 + 0.4036)*ratio;
        }
        else
        {
            Taskpos_ref[0] = 0;
            Taskpos_ref[1] = -0.2536;
        }
        return Taskpos_ref;
    }

    Vector2d Traj(double t)
    {
        return (N_Task == 0 ? Hold()
                            : (N_Task == 1 ? Squat(t)
                                          : (N_Task == 2 ? circle_traj(t)
                                                        : (N_Task == 3 ? Jumping(t)
                                                                      : Hold()))));              
    }

    Vector2d Hold()
    {
        Taskpos_ref[0] = 0;
        Taskpos_ref[0] = -0.3536;
    
        return Taskpos_ref;
    }

};





Trajectory::Trajectory()
:pimpl_(std::make_unique<Impl>())
{
    
}

Trajectory::~Trajectory() = default;

void Trajectory::set_holding_traj(Vector2d target_Taskpos)
{
    pimpl_ ->set_holding_traj(target_Taskpos);
};

void Trajectory::set_homing_traj(double current_t, Vector2d current_Jointpos)
{
    pimpl_ ->set_homing_traj(current_t, current_Jointpos);
};

Vector2d Trajectory::get_homing_traj(double t, double L)
{
    return pimpl_ ->get_homing_traj(t, L);
}

Vector2d Trajectory::update_traj(int mode, double t, double L)
{
    switch (mode)
    {
        case 0: // holding currnet position
            return pimpl_ ->Taskpos_ref;
        case 1: // homing
            return pimpl_ ->get_homing_traj(t, L);
        case 2: // Traj
            return pimpl_ ->Traj(t);
            
    }
    return pimpl_ ->Taskpos_ref;
}
