
    #include "Integrate.hpp"
    #include "Trajectory.hpp"
    #include "Actuator.hpp"
    #include "Controller.hpp"
    #include "Kinematics.hpp"
    #include "Sensordata.hpp"
    #include "FSM.hpp"

    struct Integrate::Impl
    {
        int Ctrl_mode = 1; // 0: Joint Space PID, 1: Task Space PID
        int Traj_mode = 0; // 0: Flight, 1: Stand
        bool Adm_on = true;
        
        std::shared_ptr<Actuator> Act_;
        std::shared_ptr<FSM> FSM_;        
        std::shared_ptr<Trajectory> Traj_;
        std::shared_ptr<Controller> Ctrl_;
        std::shared_ptr<Kinematics> Kin_;
        std::shared_ptr<Sensordata> Sen_;

        double t = 0;

        Vector2d Ctrl_input = Vector2d::Zero();
        Matrix2d jacb = Matrix2d::Identity();
        Vector2d pos_ref = Vector2d::Zero();
        double Fv = 0;

        Impl(std::shared_ptr<Actuator> A_,
            std::shared_ptr<FSM> F_,
            std::shared_ptr<Trajectory> T_,
            std::shared_ptr<Controller> C_,
            std::shared_ptr<Kinematics> K_,
            std::shared_ptr<Sensordata> S_

        )
        :Act_(std::move(A_)),
        FSM_(std::move(F_)),
        Traj_(std::move(T_)),
        Ctrl_(std::move(C_)),
        Kin_(std::move(K_)),    
        Sen_(std::move(S_))    

        {
            
        }


        void Cal_Kinematics(double t)
        {
            double dz = 0;
            double virtual_dz = 0;
            
            // dz = Ctrl_->Admittance(20,1,100,Sen_->get_Fz());
            dz = Ctrl_->Admittance(20,1,80,Sen_->get_Fz());
            
            // double pc = Sen_->get_z_pos() + Kin_->get_pos()[1];
            // double dpc = Sen_->get_z_vel() + Kin_->get_vel()[1];
            double pc = Sen_->get_z_pos();
            double dpc = Sen_->get_z_vel();

            if(Traj_->get_contact_flag() == false)
                Fv = Ctrl_->Virtual_Force(pc, dpc);
            else Fv = 0;

            virtual_dz = Ctrl_->Virtual_Admittance(20, 1, 150, Fv);
            
            

            // Kin_->get_adm_dz(dz + virtual_dz);
            // Kin_->get_adm_dz(dz);
            
            // Sen_->


            pos_ref = Traj_->get_trajectory(t, Sen_->get_z_vel(), Traj_mode);
            if(Adm_on == true)
            pos_ref[1] = pos_ref[1] + dz + virtual_dz;
            Kin_->Cal_kinematics(t, pos_ref);
            jacb = Kin_->get_jacobian();

        }


        void Ctrl()
        {
            //! PID CONTROLLER
                if(Ctrl_mode == 0)
                {//* Joint Space PID
                    Ctrl_input = Ctrl_->j_PID(Kin_->get_j_pos_err(), Kin_->get_j_pos_err_old());   
                }
                else
                {//* Task Space PID
                    Ctrl_input = jacb.transpose() * Ctrl_->PID(Kin_->get_pos_err(), Kin_->get_pos_err_old());   
                }
                
                    Ctrl_input[0] = Ctrl_input[0] + Ctrl_input[1]; 
            
                
                    // cout << Ctrl_input[0] << "  " << Ctrl_input[1] << endl;
        }

        void Eventupdate(const mjModel* m, mjData* d)
        {
            FSM_->get_pos(Kin_->get_pos());
            Traj_->contact_state_update(m, d);

            // cout << d->time << "   " << Act_->get_joint_vel(0) << "   " << Act_->get_joint_vel(1) << endl;
        }
        
        Logging_data make_logging_data()
        {
            Integrate::Logging_data log;

            log.t = t;
            log.pos     = Kin_->get_pos();
            log.pos_ref = pos_ref; 
            log.vel     = Kin_->get_vel();              // vel getter가 없으면 임시로 Zero
            log.vel_ref = Vector2d::Zero();              // vel_ref도 동일
            log.z_vel = Sen_->get_z_vel();
            log.Fz = Sen_->get_Fz();
            log.Fv = Fv;
            
            for(int i = 0; i < Act_->get_numofjoints(); i++)
            {
                log.j_pos[i] = Act_->get_joint_angle(i);
                log.j_vel[i] = Act_->get_joint_vel(i);
                log.j_torque[i] = Ctrl_input[i];
            }
            return log;
        }

    };

    Integrate::Integrate(std::shared_ptr<Actuator> A_,
                        std::shared_ptr<FSM> F_,
                        std::shared_ptr<Trajectory> T_,
                        std::shared_ptr<Controller> C_,
                        std::shared_ptr<Kinematics> K_,
                        std::shared_ptr<Sensordata> S_)
    :pimpl_(std::make_unique<Impl>(std::move(A_),
                                std::move(F_), 
                                std::move(T_),
                                std::move(C_),
                                std::move(K_),
                                std::move(S_))
                                )
                                
    {

    }

    Integrate::~Integrate() = default;


    void Integrate::Ctrl()
    {
        pimpl_->Ctrl();
    }


    void Integrate::Cal_Kinematics(double t)
    {
        pimpl_->Cal_Kinematics(t);
    }


//* Getter Function 

    Vector2d Integrate::get_joint_input()
    {
        return pimpl_->Ctrl_input;
    }

    void Integrate::Eventupdate(const mjModel* m, mjData* d)
    {
        pimpl_->Eventupdate(m, d);
    }

    Integrate::Logging_data Integrate::get_logging_data() {
    return pimpl_->make_logging_data();
    }