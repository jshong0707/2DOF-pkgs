#pragma once

#include <memory>
#include <vector>
#include <iostream>
#include <cstdint>   // uint16_t, int8_t
#include <array>
#include <data_mutex.hpp>
#include "process_shared_data.hpp"


/**
 * @brief Actuator Class
 * @param target_torque: Load torque @param current: Motor current
 * 
 */
class Actuator
{
public:

    explicit Actuator(int numofslaves);
    ~Actuator();


    bool BindPDO();           // ← 추가: OP 전환 후 1회 호출

    void Receive_DATA();
    void Send_DATA();

    double get_joint_angle(int num);    
    double get_actuator_torque(int num);
    double get_motor_offset(int num);
    const Actuator_DATA& data() const;
    
    //! Init Encoder
        void resetMotorOffset();
        void read_motor_offset();
        
    int get_numofjoints();

private:
    
    struct Impl;
    std::unique_ptr<Impl> pimpl_;
    
};

