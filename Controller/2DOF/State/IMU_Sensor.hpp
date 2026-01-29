// IMU_Sensor.hpp
#pragma once
#include <cstdint>
#include <memory>
#include <Eigen/Core>

class IMU_Sensor {
public:
    IMU_Sensor();
    ~IMU_Sensor();

    // 초기화: 포트, 보드레이트, 샘플레이트 설정
    bool init(const char* port = "/dev/ttyACM0", uint32_t baud = 115200, uint16_t sampleHz = 1000);

    // 최신값 읽기
    Eigen::Vector3d get_accel() const;
    Eigen::Vector3d get_gyro() const;
    void update();
private:
    struct Impl;
    std::unique_ptr<Impl> pImpl;
};
