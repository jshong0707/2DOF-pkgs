#pragma once

#include <cstdio>
#include <memory>
#include <vector>

class Integrate;

class dataLogging {
public:
    dataLogging();
    ~dataLogging();

    void cal_value(std::shared_ptr<Integrate> I_);
    void init_save_data_leg(FILE* fid);
    void save_data_leg(std::shared_ptr<Integrate> I_, FILE* fid);
    void save_motor_offset();
    // void init_save_data_Body(FILE* fid);
    // void save_data_Body(const mjModel* m, mjData* d, Body &B, FILE* fid);
    void initiate();
    FILE* getFid() const;

    std::vector<double> load_motor_offset();

private:
    struct Impl;
    std::unique_ptr<Impl> pimpl_;

    
};

