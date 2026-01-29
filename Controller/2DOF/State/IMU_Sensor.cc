// IMU_Sensor.cpp
#include "IMU_Sensor.hpp"

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>

#include <microstrain/connections/serial/serial_connection.hpp>
#include <microstrain/logging.hpp>
#include <mip/mip_interface.hpp>
#include <mip/definitions/commands_3dm.hpp>
#include <mip/definitions/commands_base.hpp>
#include <mip/definitions/data_sensor.hpp>
#include <mip/mip_packet.hpp>

namespace {
void logCallback(void*, microstrain_log_level level, const char* fmt, va_list args) {
    FILE* out = (level == MICROSTRAIN_LOG_LEVEL_ERROR || level == MICROSTRAIN_LOG_LEVEL_FATAL) ? stderr : stdout;
    std::fprintf(out, "[MIP][%s] ", microstrain_logging_level_name(level));
    std::vfprintf(out, fmt, args);
    std::fflush(out);
}

void logStage(const char* msg) {
    std::cerr << "[IMU] " << msg << '\n';
}
} // namespace

struct IMU_Sensor::Impl {
    microstrain::connections::SerialConnection connection;
    std::unique_ptr<mip::Interface> device;

    mip::DispatchHandler accelHandler;
    mip::DispatchHandler gyroHandler;

    Eigen::Vector3d accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
    uint16_t sampleRateHz{1000};

    Impl(const char* port, uint32_t baud)
        : connection(port, baud) {}

    static void accelCallback(void* user, const mip::FieldView& field, mip::Timestamp) {
        auto* self = static_cast<Impl*>(user);
        mip::data_sensor::ScaledAccel data;
        if (field.extract(data)) {
            self->accel = Eigen::Vector3d(data.scaled_accel[0], data.scaled_accel[1], data.scaled_accel[2]);
        }
    }

    static void gyroCallback(void* user, const mip::FieldView& field, mip::Timestamp) {
        auto* self = static_cast<Impl*>(user);
        mip::data_sensor::ScaledGyro data;
        if (field.extract(data)) {
            self->gyro = Eigen::Vector3d(data.scaled_gyro[0], data.scaled_gyro[1], data.scaled_gyro[2]);
        }
    }
};

IMU_Sensor::IMU_Sensor() = default;
IMU_Sensor::~IMU_Sensor() = default;

bool IMU_Sensor::init(const char* port, uint32_t baud, uint16_t sampleHz) {
    static std::once_flag logInit;
    std::call_once(logInit, []() {
        MICROSTRAIN_LOG_INIT(&logCallback, MICROSTRAIN_LOG_LEVEL_INFO, nullptr);
    });

    pImpl = std::make_unique<Impl>(port, baud);
    if (sampleHz == 0) {
        sampleHz = 1000;
    }
    pImpl->sampleRateHz = sampleHz;

    logStage("Connecting to device");
    if (!pImpl->connection.connect()) {
        std::cerr << "Failed to connect to IMU\n";
        pImpl.reset();
        return false;
    }

    pImpl->device = std::make_unique<mip::Interface>(
        &pImpl->connection,
        mip::C::mip_timeout_from_baudrate(baud),
        2000
    );

    auto cleanupOnFailure = [this]() {
        pImpl.reset();
        return false;
    };

    logStage("Pinging device");
    if (!mip::commands_base::ping(*pImpl->device).isAck()) {
        std::cerr << "Failed to ping IMU\n";
        return cleanupOnFailure();
    }

    logStage("Setting device idle");
    if (!mip::commands_base::setIdle(*pImpl->device).isAck()) {
        std::cerr << "Failed to set device idle\n";
        return cleanupOnFailure();
    }

    logStage("Querying device info");
    mip::commands_base::BaseDeviceInfo info{};
    if (!mip::commands_base::getDeviceInfo(*pImpl->device, &info).isAck()) {
        std::cerr << "Failed to read device info\n";
        return cleanupOnFailure();
    }

    logStage("Loading default settings");
    if (!mip::commands_3dm::defaultDeviceSettings(*pImpl->device).isAck()) {
        std::cerr << "Failed to load default device settings\n";
        return cleanupOnFailure();
    }

    if (!pImpl->connection.isConnected()) {
        std::cerr << "Connection dropped after default settings, reconnecting...\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (!pImpl->connection.connect()) {
            std::cerr << "Reconnect failed\n";
            return cleanupOnFailure();
        }
        pImpl->device = std::make_unique<mip::Interface>(
            &pImpl->connection,
            mip::C::mip_timeout_from_baudrate(baud),
            2000
        );
    }

    logStage("Retrieving supported descriptors");
    constexpr uint8_t MAX_SUPPORTED_DESCRIPTORS = 255;
    uint16_t supportedDescriptors[MAX_SUPPORTED_DESCRIPTORS] = {};
    uint8_t descriptorCount = 0;
    auto descResult = mip::commands_base::getDeviceDescriptors(
        *pImpl->device,
        supportedDescriptors,
        MAX_SUPPORTED_DESCRIPTORS,
        &descriptorCount
    );
    if (!descResult.isAck()) {
        std::cerr << "Failed to get supported descriptors\n";
        return cleanupOnFailure();
    }

    const uint8_t limit = static_cast<uint8_t>((mip::FieldView::PAYLOAD_LENGTH_MAX - 4) / sizeof(uint16_t));
    if (descriptorCount == limit) {
        uint8_t extraCount = 0;
        descResult = mip::commands_base::getExtendedDescriptors(
            *pImpl->device,
            &supportedDescriptors[descriptorCount],
            MAX_SUPPORTED_DESCRIPTORS - descriptorCount,
            &extraCount
        );
        if (!descResult.isAck()) {
            std::cerr << "Failed to get extended descriptors\n";
            return cleanupOnFailure();
        }
        descriptorCount = static_cast<uint8_t>(descriptorCount + extraCount);
    }

    auto descriptorSupported = [&](const mip::CompositeDescriptor& descriptor) {
        const uint16_t value = descriptor.as_u16();
        for (uint8_t i = 0; i < descriptorCount; ++i) {
            if (supportedDescriptors[i] == value) return true;
        }
        return false;
    };

    if (!descriptorSupported(mip::data_sensor::ScaledAccel::DESCRIPTOR) ||
        !descriptorSupported(mip::data_sensor::ScaledGyro::DESCRIPTOR)) {
        std::cerr << "Required sensor descriptors not supported on device\n";
        return cleanupOnFailure();
    }

    logStage("Querying base rate");
    uint16_t baseRate = 0;
    if (!mip::commands_3dm::getBaseRate(*pImpl->device, mip::data_sensor::DESCRIPTOR_SET, &baseRate).isAck()) {
        std::cerr << "Failed to get base rate\n";
        return cleanupOnFailure();
    }
    if (baseRate == 0) {
        std::cerr << "Device returned base rate 0\n";
        return cleanupOnFailure();
    }

    if (pImpl->sampleRateHz > baseRate) {
        std::cerr << "Requested sample rate above base rate, clamping\n";
        pImpl->sampleRateHz = baseRate;
    }

    uint16_t decimation = static_cast<uint16_t>(std::max(1.0, std::round(static_cast<double>(baseRate) / pImpl->sampleRateHz)));
    const uint16_t actualRate = baseRate / decimation;
    if (actualRate != pImpl->sampleRateHz) {
        std::cerr << "Adjusting sample rate to supported " << actualRate << "Hz\n";
        pImpl->sampleRateHz = actualRate;
    }

    logStage("Writing message format");
    mip::DescriptorRate descriptors[3];
    uint8_t descriptorUsed = 0;
    descriptors[descriptorUsed++] = {mip::data_sensor::ScaledAccel::FIELD_DESCRIPTOR, decimation};
    descriptors[descriptorUsed++] = {mip::data_sensor::ScaledGyro::FIELD_DESCRIPTOR, decimation};

    mip::CmdResult formatResult = mip::commands_3dm::writeMessageFormat(
        *pImpl->device,
        mip::data_sensor::DESCRIPTOR_SET,
        descriptorUsed,
        descriptors
    );
    if (!formatResult.isAck()) {
        std::cerr << "Failed to configure message format: " << formatResult.name() << '\n';
        return cleanupOnFailure();
    }

    logStage("Registering callbacks");
    pImpl->device->registerFieldCallback<&Impl::accelCallback>(
        pImpl->accelHandler,
        mip::data_sensor::ScaledAccel::DESCRIPTOR_SET,
        mip::data_sensor::ScaledAccel::FIELD_DESCRIPTOR,
        pImpl.get()
    );

    pImpl->device->registerFieldCallback<&Impl::gyroCallback>(
        pImpl->gyroHandler,
        mip::data_sensor::ScaledGyro::DESCRIPTOR_SET,
        mip::data_sensor::ScaledGyro::FIELD_DESCRIPTOR,
        pImpl.get()
    );

    logStage("Resuming device");
    if (!mip::commands_base::resume(*pImpl->device).isAck()) {
        std::cerr << "Failed to resume device\n";
        return cleanupOnFailure();
    }

    logStage("Initialization complete");
    return true;
}

void IMU_Sensor::update() {
    if (!pImpl || !pImpl->device) return;
    pImpl->device->update(10, false);
}

Eigen::Vector3d IMU_Sensor::get_accel() const {
    if (!pImpl) return Eigen::Vector3d::Zero();
    return pImpl->accel;
}

Eigen::Vector3d IMU_Sensor::get_gyro() const {
    if (!pImpl) return Eigen::Vector3d::Zero();
    return pImpl->gyro;
}
