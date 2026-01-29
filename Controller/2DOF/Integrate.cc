
    #include "Integrate.hpp"
    #include "Trajectory.hpp"
    #include "Actuator.hpp"
    #include "Controller.hpp"
    #include "Kinematics.hpp"
    #include "filter.hpp"
    #include "inter_process_state_manager.hpp"
    #include "Inference.hpp"
    #include "NetworkController.hpp"
    #include "IMU_Sensor.hpp"
    #include <iostream>

    struct Integrate::Impl
    {
        Control_DATA c;
        
        std::shared_ptr<Actuator> Act_;
        std::shared_ptr<Trajectory> Traj_;
        std::shared_ptr<Controller> Ctrl_;
        std::shared_ptr<Kinematics> Kin_;
        std::shared_ptr<Inference> Inf_;
        std::shared_ptr<NetworkController> Net_Ctrl_;
        std::shared_ptr<IMU_Sensor> IMU_;

        double dt = 0.001;
        double t = 0;
        double traj_t = 0;
        double policy_t = 0;

        bool ctrl_flag = false;
        bool ctrl_flag_old = false;
        bool traj_flag = false;
        bool traj_flag_old = false;
        bool motor_offset_on = false;
        bool homing_flag = false;
        bool homing_flag_old = false;
        bool taskspace_dob_flag = false;
        bool taskspace_admittance_flag = false;
        bool policy_flag = false;
        bool policy_flag_old = false;


        int mode = 0; // 0: holding, 1: homing, 2: swing // default: holding

        Vector2d posJOINT_ref = Vector2d::Zero();
        Vector2d posJOINT_ref_old = Vector2d::Zero();

        Vector2d posXZ_ref = Vector2d::Zero();
        Vector2d Ctrl_input = Vector2d::Zero();
        Vector2d Ctrl_input_old = Vector2d::Zero();
        
        Vector2d Fext = Vector2d::Zero();
        // Vector2d tau_delan = Vector2d::Zero();
        Vector2d dhat = Vector2d::Zero();
        Vector2d dhat_LPF = Vector2d::Zero();
        Vector2d F_ext = Vector2d::Zero();
        Vector2d F_MB_ext = Vector2d::Zero();

        // ---- State Estimation (IMU integration) ----
        Vector3d body_accel = Vector3d::Zero(); // [m/s^2] (IMU frame)
        Vector3d body_vel = Vector3d::Zero();   // [m/s]   (IMU frame)
        Vector3d body_pos = Vector3d::Zero();   // [m]     (IMU frame)

        Vector3d accel_prev = Vector3d::Zero();
        Vector3d vel_prev   = Vector3d::Zero();
        bool imu_int_init = false;

        // 옵션: 간단한 drift 완화(velocity leak)
        double vel_leak = 0.0;  // [1/s] 0이면 leak 없음. (예: 0.1~1.0 사이 테스트)
        Vector3d accel_bias = {0.032, 0, 0};

        // ---- Policy observation (world frame, xz) ----
        double base_z_w_  = 0.0;
        double base_dz_w_ = 0.0;
        double base_ddz_w_ = 0.0;
        static constexpr double BASE_Z_INIT = 0.7;  // [m]
        double g = 9.80665;




        Impl(std::shared_ptr<Actuator> A_,
            std::shared_ptr<Trajectory> T_,
            std::shared_ptr<Controller> C_,
            std::shared_ptr<Kinematics> K_,
            std::shared_ptr<Inference> Inference_,
            std::shared_ptr<NetworkController> N_,
            std::shared_ptr<IMU_Sensor> IMU_)
        :Act_(std::move(A_)),
        Traj_(std::move(T_)),
        Ctrl_(std::move(C_)),
        Kin_(std::move(K_)),
        Inf_(std::move(Inference_)),
        Net_Ctrl_(std::move(N_)),
        IMU_(std::move(IMU_))   
        { 
            
        }


        void Send_to_Gui()
        {            
            for(int i = 0; i < 2; i++)
            {
                c.leg_pos[i] = Kin_->get_posXZ()[i];
                c.des_leg_pos[i] = posXZ_ref[i];
                c.tau_dist_hat[i] = dhat[i];
                c.force_ext_hat[i] = F_MB_ext[i];
                c.delta_pos[i] = Ctrl_->get_deltaPos()[i];
                c.body_accel[i] = IMU_->get_accel()[i];
                c.body_vel[i] = body_vel[i];
                c.body_pos[i] = body_pos[i];
                c.des_joint_angle[i] = posJOINT_ref[i];
                c.body_rot_rate[i] = IMU_->get_gyro()[i];   
                // cout << posJOINT_ref[i] << endl;
            }
        }

        void get_GUI_flags()
        {
            ctrl_flag_old = ctrl_flag;
            traj_flag_old = traj_flag;
            homing_flag_old = homing_flag;
            policy_flag_old = policy_flag;
            auto& shm = InterProcessStateManager::getInstance(); // 이미 생성된 싱글턴
            auto acc = shm.getSafeAccess();                      // lock 자동

            ctrl_flag = acc->gui_cmd.ctrl_on;
            traj_flag = acc->gui_cmd.traj_on;
            homing_flag = acc->gui_cmd.homing_on;
            policy_flag = acc->gui_cmd.policy_on;
            taskspace_dob_flag = acc->gui_cmd.taskspace_dob_on;
            taskspace_admittance_flag = acc->gui_cmd.taskspace_admittance_on;
        }

        void mode_update()
        {
            // Trajectory Mode Calcuation
            const bool ctrl_up     =  ctrl_flag && !ctrl_flag_old;
            const bool homing_up   =  homing_flag && !homing_flag_old;
            const bool homing_down = !homing_flag &&  homing_flag_old;
            const bool traj_up     =  traj_flag   && !traj_flag_old;
            const bool traj_down   = !traj_flag   &&  traj_flag_old;
            const bool policy_up   =  policy_flag && !policy_flag_old;
            const bool policy_down = !policy_flag &&  policy_flag_old;

            if (ctrl_up) {
                set_holding_traj();
            }

            switch (mode) {
                case 0: // holding
                    if (traj_up) { 
                        mode = 2; // mode change to swing
                    }
                    else if (homing_up) {
                        mode = 1; // mode change to homing
                        traj_t = 0;
                        set_homing_traj();
                    }
                    else if (policy_up) {
                        mode = 3; // mode change to swing
                        traj_t = 0;
                        set_holding_traj();
                    }

                    break;
                case 1: // homing
                    if (homing_down) {
                        mode = 0; // mode change to holding
                        traj_t = 0;
                        set_holding_traj();
                    }
                    // homing=true 동안 traj 변화 무시 → 1 유지
                    break;  
                case 2: // swing
                    if (traj_down) {
                        mode = 0; // mode change to holding
                        set_holding_traj();
                    }
                    // traj=true 동안 homing 변화 무시 → 2 유지
                    break;
                case 3: // policy
                    if (policy_down) {
                        policy_t = 0;
                        mode = 0; // mode change to holding
                        set_holding_traj();
                    }
                    break;
                default:
                    mode = 0;
            }
        }

        void time_update()
        {
            if(ctrl_flag) t = t + dt;
            if(traj_flag || homing_flag) traj_t = traj_t + dt;
            if(policy_flag) policy_t = policy_t + dt;
            Ctrl_->get_t(t);
        }

        bool init_sensors()
        {
            if (!IMU_->init("/dev/serial/by-id/usb-Lord_Microstrain_Lord_Inertial_Sensor_0000_6286.153328-if00", 115200, 1000)) {  // 포트/baud는 환경에 맞게
                std::cerr << "IMU init failed, exiting\n";
                return true;
            }
            return false;
        }

        void Cal_forward_kinematics(double vel_cutoff_freq, double accel_cutoff_freq) {Kin_->Cal_forward_kinematics(vel_cutoff_freq, accel_cutoff_freq);}
        void Cal_model_params(){Kin_->Cal_model_params();}




        void State_Estimation()
        {
            IMU_->update();
            // cout << "body z acc: " << IMU_->get_accel()[0] << endl;
            // 2) 최신 가속도 읽기
            Vector3d a =  g * IMU_->get_accel();   // 단위/중력 포함 여부는 IMU 설정에 따라 다름
            a[0] = a[0] - g + accel_bias[0];
            body_accel = a;
            // a -= accel_bias;
            // cout << "actual acc: " << IMU_->get_accel()[0] << endl;
            // cout << "modifi acc: " << a << endl;

            // 3) 초기 1회: 이전값 세팅 후 리턴
            if (!imu_int_init) {
                accel_prev = a;
                vel_prev   = body_vel;
                imu_int_init = true;
                return;
            }

            // (선택) 컨트롤 OFF일 때 적분 리셋/홀드하고 싶으면 아래 사용
            if (!policy_flag) {
                body_vel.setZero();
                body_pos.setZero();
                body_pos.x() = BASE_Z_INIT;  // keep base z initialized while ctrl is off
                accel_prev = a;
                vel_prev   = body_vel;
                return;
            }

            // 4) 속도 적분: v_k = v_{k-1} + 0.5*(a_k + a_{k-1})*dt
            body_vel += 0.5 * (a + accel_prev) * dt;

            // 5) 드리프트 완화용 간단 leak (원치 않으면 vel_leak=0)
            // if (vel_leak > 0.0) {
            //     const double alpha = std::max(0.0, 1.0 - vel_leak * dt);
            //     body_vel *= alpha;
            // }

            // 6) 위치 적분: x_k = x_{k-1} + 0.5*(v_k + v_{k-1})*dt
            body_pos += 0.5 * (body_vel + vel_prev) * dt;
            // cout << "body_vel: " << body_vel << endl;
            // cout << "body_pos: " << body_pos << endl;

            // 7) prev 업데이트
            accel_prev = a;
            vel_prev   = body_vel;

            base_z_w_  = body_pos.x();
            base_dz_w_ = body_vel.x();
            base_ddz_w_ = a[0];


        }


        void set_holding_traj(){Traj_->set_holding_traj(Kin_->get_posXZ());}
        void set_homing_traj(){Traj_->set_homing_traj(traj_t, Kin_->get_q_bi());}
        void get_traj(){posXZ_ref = Traj_->update_traj(mode, traj_t, Kin_->get_L());}
        // void DeLaN(){Inf_->DeLaN_Inference();}
        void Ctrl()
        {
            //! State Initialization
            Ctrl_input_old = Ctrl_input;
            Ctrl_input = Vector2d::Zero();

            if (ctrl_flag)
            {
                // ! Task Space External Force Estimation
                F_MB_ext = Ctrl_->XZ_Taskspace_FOB(0, Kin_->get_jacbXZ_transpose_inv(), Kin_->get_M_bi(), Ctrl_input_old, Kin_->get_qddot_bi_tustin(), Kin_->get_C_bi(), Kin_->get_G_bi());

                if (taskspace_admittance_flag) // ! if Taskspace Admittance is on
                {
                    posXZ_ref = posXZ_ref + Ctrl_->posXZ_Admittance_Ctrl(0, F_MB_ext);
                    //posXZ_ref = posXZ_ref + Ctrl_->posXZ_Admittance_Ctrl(0, F_ext);
                    
                }

                if (mode == 3)
                {
                    Ctrl_input = Ctrl_->q_bi_PID(0, posJOINT_ref, Kin_->get_q_bi());
                    // cout << "Joint Space Control!" << endl;

                }
                else {
                    // ! Task Space PID is always on
                    Ctrl_input = Kin_->get_jacbXZ_transpose() * Ctrl_->posXZ_PID(0, posXZ_ref, Kin_->get_posXZ());
                    // cout << "Task Space Control!" << endl;  
                }

                //? DeLaN DOB
                //dhat_LPF = Net_Ctrl_->DeLaN_DOB(Ctrl_input_old);

                //F_ext = Kin_->get_jacbXZ_transpose_inv() * Net_Ctrl_->get_dhat(); // dhat_LPF; //

                if (taskspace_dob_flag) // ! if Taskspace DOB is on
                {
                    dhat = Ctrl_->XZ_Taskspace_DOB(0, Kin_->get_M_bi(), Ctrl_input_old, Kin_->get_qddot_bi_tustin(), Kin_->get_C_bi(), Kin_->get_G_bi());
                    Ctrl_input = Ctrl_input; // - dhat;


                    //Ctrl_input = Ctrl_input - dhat_LPF;
                    // cout << Net_Ctrl_->DeLaN_DOB(Ctrl_input_old)[0] << "  " << Net_Ctrl_->DeLaN_DOB(Ctrl_input_old)[1] << endl;
                }
                    
                // ! (Optional) Coriolis and Gravity Compensation
                Ctrl_input = Ctrl_input; // + Kin_->get_G_bi();
                // cout << Ctrl_input[0] << endl;
                
                //Ctrl_input = Ctrl_input + Kin_->get_C_bi() + Kin_->get_G_bi();
            }
            
            //! controller debuging
            // cout << "Ctrl_input:  " << Ctrl_input[0] << "  " << Ctrl_input[1] << endl;
        }

        Logging_data make_logging_data()
        {
            Integrate::Logging_data log;
            log.policy_flag = policy_flag;
            log.traj_flag = traj_flag;
            log.t         = traj_t;
            log.posXZ     = Kin_->get_posXZ();
            log.posXZ_ref = posXZ_ref;
            log.F_ext = F_MB_ext; // dhat_LPF; // Net_Ctrl_->get_dhat(); //! dhat
            log.F_MB_ext = F_MB_ext; //Ctrl_->get_dyn_tau();
            log.body_accel = IMU_->get_accel();
            log.body_rot_rate = IMU_->get_gyro();
            log.body_vel = body_vel;
            

            for(int i = 0; i < Act_->get_numofjoints(); i++)
            {
                log.q_bi[i] = Act_->get_joint_angle(i);
                log.tau_bi_input[i] = Ctrl_input[i];
                log.tau_bi_actual[i] = Act_->get_actuator_torque(i);
                log.motor_offset[i] = Act_->get_motor_offset(i);
                log.dhat[i] = dhat[i];
                log.tau_delan[i] = Inf_->get_tau_delan()[i]; 
                log.posJOINT_ref[i] = posJOINT_ref[i];
            }
            return log;
        }
    };

    Integrate::Integrate(std::shared_ptr<Actuator> A_,
                        std::shared_ptr<Trajectory> T_,
                        std::shared_ptr<Controller> C_,
                        std::shared_ptr<Kinematics> K_,
                        std::shared_ptr<Inference> Inference_,
                        std::shared_ptr<NetworkController> N_,
                        std::shared_ptr<IMU_Sensor> IMU_)
    :pimpl_(std::make_unique<Impl>(std::move(A_), 
                                std::move(T_),
                                std::move(C_),
                                std::move(K_),
                                std::move(Inference_),
                                std::move(N_),
                                std::move(IMU_)))
    {  }

    Integrate::~Integrate() = default;

    void Integrate::get_GUI_flags()
    {
        pimpl_->get_GUI_flags();
    }
    void Integrate::mode_update()
    {
        pimpl_->mode_update();
    }

    void Integrate::Ctrl()
    {
        pimpl_->Ctrl();
    }

    bool Integrate::init_sensors()
    {
        return pimpl_->init_sensors();
    }

    void Integrate::Cal_state(double vel_cutoff_freq, double accel_cutoff_freq)
    {
        pimpl_->time_update();
        pimpl_->Cal_forward_kinematics(vel_cutoff_freq, accel_cutoff_freq);
        pimpl_->Cal_model_params();
        pimpl_->State_Estimation();
    }
    void Integrate::Cal_model_params()
    {
        pimpl_->Cal_model_params();
    }
    Vector2d Integrate::get_tau_bi_input()
    {
        return pimpl_->Ctrl_input;
    }
    void Integrate::set_holding_traj()
    {
        pimpl_->set_holding_traj();
    }
    void Integrate::set_homing_traj()
    {
        pimpl_->set_homing_traj();
    }
    void Integrate::get_traj()
    {
        pimpl_->get_traj();
    }

    const Control_DATA& Integrate::data() const 
    {
        pimpl_->Send_to_Gui();
        return pimpl_->c;
    }

    Integrate::Logging_data Integrate::get_logging_data() {
        return pimpl_->make_logging_data();
    }

    // void Integrate::get_DeLaN_tau(const std::array<double, 2>& tau)
    // {pimpl_->tau_delan << tau[0], tau[1];}

    double Integrate::get_base_z_w() const
    {
        return pimpl_->base_z_w_;
    }

    double Integrate::get_base_dz_w() const
    {
        return pimpl_->base_dz_w_;
    }
    double Integrate::get_base_ddz_w() const
    {
        return pimpl_->base_ddz_w_;
    }
    void Integrate::get_traj_policy(const Policy_Output& policy_out)
    {
        Vector2d action;
        action << policy_out.action[0], policy_out.action[1];
        pimpl_->posJOINT_ref = action;
    }
