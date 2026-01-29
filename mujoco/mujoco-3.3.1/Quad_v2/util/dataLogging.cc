#include "dataLogging.hpp"
#include "globals.hpp"
#include "Integrate.hpp"

#include <cstdio>
#include <utility>
#include <Eigen/Core>

using Eigen::Vector2d;
using Eigen::VectorXd;
using namespace std;

struct dataLogging::Impl {
    // 여러 파일 포인터
    FILE* fid_leg[4] = {nullptr}; // 0:FL, 1:FR, 2:RL, 3:RR
    FILE* fid_body   = nullptr;

    // 경로
    const char* datapaths[4] = {
        "../data/data_FL.csv",
        "../data/data_FR.csv",
        "../data/data_RL.csv",
        "../data/data_RR.csv"
    };
    const char* datapath_body = "../data/data_Body.csv";

    // 로깅용 상태
    int loop_index = 0;
    const int data_frequency = 100;

    Integrate::Logging_data data;
    double t = 0.0;

    Vector2d Leg_pos_ref;
    Vector2d Leg_pos;

    VectorXd x0    = VectorXd::Zero(12);
    VectorXd x_ref = VectorXd::Zero(12);

    // 값 갱신
    void get_logging_data(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I_) {
        (void)m; // 미사용 파라미터 경고 방지 (필요시 활용)
        t    = d->time;
        data = I_->get_logging_data();
    }

    void init_save_data_leg(FILE* fid) {
        if (fid) {
            fprintf(fid,
                "t, pos_x, pos_y, pos_z, pos_x_ref, pos_y_ref, pos_z_ref ");


            fprintf(fid, "\n");
        }
    }

    void save_data_leg(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I_, FILE* fid, int Leg_num) {
        
        if (!fid) return;

        fprintf(fid, "%f, %f, %f, %f, %f, %f, %f ",
            t, data.leg_pos[Leg_num][0], data.leg_pos[Leg_num][1], data.leg_pos[Leg_num][2], data.leg_pos_ref[Leg_num][0], data.leg_pos_ref[Leg_num][1], data.leg_pos_ref[Leg_num][2]);
        fprintf(fid, "\n");
    }

    void init_save_data_Body(FILE* fid) {
        if (fid) {
            fprintf(fid, "body_roll, body_pitch, body_yaw, body_px, body_py, body_pz, ");
            fprintf(fid, "body_wx, body_wy, body_wz, body_vx, body_vy, body_vz ");

            fprintf(fid, "\n");
        }
    }
    void save_data_body(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I_, FILE* fid) {
        
        if (!fid) return;
        
        fprintf(fid,
            "%f, %f, %f, %f, %f, %f, ",
            data.body_ang[0], data.body_ang[1], data.body_ang[2], data.body_pos[0], data.body_pos[1], data.body_pos[2]);
        fprintf(fid,
            "%f, %f, %f, %f, %f, %f ",
            data.body_angvel[0], data.body_angvel[1], data.body_angvel[2], data.body_vel[0], data.body_vel[1], data.body_vel[2]);
        
        fprintf(fid, "\n");
        
    }

    // 파일 열기/닫기
    void open_files() {
        for (int i = 0; i < 4; ++i) {
            fid_leg[i] = std::fopen(datapaths[i], "w");
            init_save_data_leg(fid_leg[i]);
        }
        fid_body = std::fopen(datapath_body, "w");
        
    }

    void close_files() {
        for (int i = 0; i < 4; ++i) {
            if (fid_leg[i]) {
                std::fclose(fid_leg[i]);
                fid_leg[i] = nullptr;
            }
        }
        if (fid_body) {
            std::fclose(fid_body);
            fid_body = nullptr;
        }
    }
};

dataLogging::dataLogging()
: pimpl_(std::make_unique<Impl>()) {}

dataLogging::~dataLogging() {
    pimpl_->close_files();
}

void dataLogging::get_logging_data(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I_) {
    pimpl_->get_logging_data(m, d, I_);
}

void dataLogging::save_data_leg(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I, 
                                FILE* fid, int Leg_num) {
    pimpl_->save_data_leg(m, d, I, fid, Leg_num);
}

void dataLogging::save_data_body(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I,
                                FILE* fid) {
    pimpl_->save_data_body(m, d, I, fid);
}

void dataLogging::initiate() {
    pimpl_->open_files();
    for(int i = 0; i < 4; i++)
    pimpl_->init_save_data_leg(pimpl_->fid_leg[i]);
    pimpl_->init_save_data_Body(pimpl_->fid_body);
    
}

// --- 신규 접근자 ---
FILE* dataLogging::getLegFid(int idx) const {
    if (idx < 0 || idx >= 4) return nullptr;
    return pimpl_->fid_leg[idx];
}

FILE* dataLogging::getBodyFid() const {
    return pimpl_->fid_body;
}
