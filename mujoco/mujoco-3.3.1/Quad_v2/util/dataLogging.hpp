#pragma once

#include <cstdio>
#include <memory>

#include "globals.hpp"

class Integrate;



class dataLogging {
public:
    dataLogging();
    ~dataLogging();

    void initiate();

    void get_logging_data(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I_);
    void save_data_leg(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I, FILE* fid, int Leg_num);
    void save_data_body(const mjModel* m, mjData* d, std::shared_ptr<Integrate> I, FILE* fid);
    
    // 여러 파일에 접근하기 위한 신규 메서드
    FILE* getLegFid(int idx) const; // 0:FL, 1:FR, 2:RL, 3:RR
    FILE* getBodyFid() const;

private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;
};
