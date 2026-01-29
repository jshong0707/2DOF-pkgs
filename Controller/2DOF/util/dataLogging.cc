#include "dataLogging.hpp"
#include "Integrate.hpp"

#include <cstdio>
#include <utility>
#include <Eigen/Core>
#include <fstream>
#include <data_mutex.hpp>
using Eigen::Vector2d;
using Eigen::VectorXd;

using namespace std;

struct dataLogging::Impl {
    

    FILE* fid = nullptr;
    FILE* fid_motor_offset = nullptr;
    
    int loop_index = 0;
    const int data_frequency = 100;

    const char* datapath = "../data/data.csv";
    const char* motor_offset_path = "../data/motor_offset/motor_offset.csv";
    
    Integrate::Logging_data data;
    
    double t = 0.0;

    Impl(){
        
        //! Init Data Logging 
            fid = std::fopen(datapath, "w");
            if (!fid) {
                perror("fopen failed");
                return;
            }
            init_save_data_leg(fid);

    }

    void init_save_data_leg(FILE* fid)
    {
        if (fid) {
            fprintf(fid, "t, pos_x, pos_z, pos_x_ref, pos_z_ref, ");
            fprintf(fid, "j_pos_hip, j_pos_knee, hip_torque_input, knee_torque_input, ");
            fprintf(fid, "hip_actuator_torque, knee_actuator_torque, hip_dhat, knee_dhat, ");
            fprintf(fid, "Fx_ext, Fz_ext, DeLaN_hip_torque, DeLaN_knee_torque, Fx_MB_ext, Fz_MB_ext");
            fprintf(fid, "\n");
        }
    }



    void init_save_motor_offset(FILE* fid)
    {
        if (fid) {
            for (int i = 0; i < NUMOFSLAVES; i++) {
                fprintf(fid, "motor_offset_%d", i);
                if (i < NUMOFSLAVES - 1)
                    fprintf(fid, ", ");   // 마지막에는 콤마 없음
            }
            fprintf(fid, "\n"); 
            fflush(fid);
        }
    }
    void cal_value(std::shared_ptr<Integrate> I_)
    {
        data =I_->get_logging_data();
        t = data.t;

        for(int i = 0; i < NUMOFSLAVES; i++)
            data.motor_offset[i];
    }

    void save_motor_offset()
    {
        //! Init Motor Offset Logging
            fid_motor_offset = std::fopen(motor_offset_path, "w");
            if (!fid_motor_offset) {
                perror("fopen failed for motor_offset.csv");
                return;
            }
        init_save_motor_offset(fid_motor_offset);

        for (int i = 0; i < NUMOFSLAVES; i++) {
            fprintf(fid_motor_offset, "%f", data.motor_offset[i]);
            if (i < NUMOFSLAVES - 1)
                fprintf(fid_motor_offset, ",");
        }
        fprintf(fid_motor_offset, "\n");

        fflush(fid_motor_offset); 
    }
     
    void save_data_leg(std::shared_ptr<Integrate> I_, FILE* fid)
    {
        cal_value(I_);
        
        if(data.traj_flag == true)
        {
            fprintf(fid, "%f, %f, %f, %f, %f, ", t, data.posXZ[0], data.posXZ[1], data.posXZ_ref[0], data.posXZ_ref[1]);
            fprintf(fid, "%f, %f, %f, %f, %f, %f, ", data.q_bi[0], data.q_bi[1], data.tau_bi_input[0], data.tau_bi_input[1], data.posJOINT_ref[0], data.posJOINT_ref[1]);
            fprintf(fid, "%f, %f, %f, %f, ", data.tau_bi_actual[0], data.tau_bi_actual[1], data.dhat[0], data. dhat[1]);
            fprintf(fid, "%f, %f, %f, %f, ", data.F_ext[0], data.F_ext[1], data.tau_delan[0], data.tau_delan[1]);
            fprintf(fid, "%f, %f, ", data.F_MB_ext[0], data.F_MB_ext[1]);
            fprintf(fid, "%f, %f, %d", data.body_accel[0], data.body_vel[0], data.contact_flag);
            fprintf(fid, "\n");

        }
    }  


};

dataLogging::dataLogging()
: pimpl_(std::make_unique<Impl>()) {}

dataLogging::~dataLogging() {
    if (pimpl_->fid) {
        std::fclose(pimpl_->fid);
        pimpl_->fid = nullptr;
    }
    if (pimpl_->fid_motor_offset) {                
        std::fclose(pimpl_->fid_motor_offset);
        pimpl_->fid_motor_offset = nullptr;
    }
}

void dataLogging::cal_value(std::shared_ptr<Integrate> I_)
{
    pimpl_->cal_value(I_);
}

void dataLogging::save_motor_offset()
{
    pimpl_->save_motor_offset();   
}

void dataLogging::save_data_leg(std::shared_ptr<Integrate> I_,
                                FILE* fid)
{pimpl_->save_data_leg(I_, fid);}



FILE* dataLogging::getFid() const {
    return pimpl_->fid;
}