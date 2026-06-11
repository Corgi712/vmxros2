#include "bno055.h"
#include <iostream>
#include <chrono>
#include <thread>

using namespace studica_driver;

// BNO055 Registers (Register Page 0)
#define BNO055_CHIP_ID_ADDR          0x00
#define BNO055_PAGE_ID_ADDR          0x07
#define BNO055_TEMP_ADDR             0x34
#define BNO055_CALIB_STAT_ADDR       0x35
#define BNO055_ST_RESULT_ADDR        0x36
#define BNO055_PWR_MODE_ADDR         0x3E
#define BNO055_SYS_TRIGGER_ADDR      0x3F
#define BNO055_OPR_MODE_ADDR         0x3D

#define BNO055_GYRO_DATA_X_LSB_ADDR  0x14
#define BNO055_EULER_H_LSB_ADDR      0x1A
#define BNO055_QUATERNION_DATA_W_LSB_ADDR 0x20
#define BNO055_LINEAR_ACCEL_DATA_X_LSB_ADDR 0x28

#define OPERATION_MODE_CONFIG        0x00
#define OPERATION_MODE_NDOF          0x0C
#define POWER_MODE_NORMAL             0x00
#define CLOCK_SOURCE_INTERNAL         0x00

BNO055::BNO055(std::shared_ptr<VMXPi> vmx, uint8_t address) 
    : address_(address) {
    i2c_ = std::make_shared<I2C>(vmx);
}

BNO055::~BNO055() {
    // Optionally switch back to Config mode upon destruction
    uint8_t mode = OPERATION_MODE_CONFIG;
    if (i2c_) {
        i2c_->WriteI2C(address_, BNO055_OPR_MODE_ADDR, &mode, 1);
    }
}

bool BNO055::WriteRegister(uint8_t register_address, uint8_t value) {
    return i2c_ && i2c_->WriteI2C(address_, register_address, &value, 1);
}

bool BNO055::ReadRegister(uint8_t register_address, uint8_t& value) {
    return i2c_ && i2c_->ReadI2C(address_, register_address, &value, 1);
}

bool BNO055::ResetSensor() {
    if (!WriteRegister(BNO055_SYS_TRIGGER_ADDR, 0x20)) {
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    return true;
}

bool BNO055::SetPage(uint8_t page) {
    return WriteRegister(BNO055_PAGE_ID_ADDR, page);
}

bool BNO055::SetPowerMode(uint8_t mode) {
    return WriteRegister(BNO055_PWR_MODE_ADDR, mode);
}

bool BNO055::SetClockSource(uint8_t clock_source) {
    return WriteRegister(BNO055_SYS_TRIGGER_ADDR, clock_source);
}

bool BNO055::ReadCalibrationStatus(uint8_t& calib_status) {
    return ReadRegister(BNO055_CALIB_STAT_ADDR, calib_status);
}

uint8_t BNO055::ScanForAddress() {
    if (!i2c_) {
        return 0;
    }

    uint8_t found = i2c_->scanI2CBus();
    if (found == 0) {
        std::cout << "[BNO055] I2C scan found no device on the VMXPi bus." << std::endl;
    } else {
        std::cout << "[BNO055] I2C scan found a device at address 0x"
                  << std::hex << std::uppercase << static_cast<int>(found)
                  << std::dec << std::endl;
    }
    return found;
}

bool BNO055::WaitForChipId(uint8_t address, uint8_t& chip_id) {
    for (int attempt = 0; attempt < 25; ++attempt) {
        if (i2c_->ReadI2C(address, BNO055_CHIP_ID_ADDR, &chip_id, 1) && chip_id == 0xA0) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
}

uint8_t BNO055::GetAddress() const {
    return address_;
}

bool BNO055::TryInitAddress(uint8_t address) {
    uint8_t chip_id = 0;
    uint8_t calib_status = 0;

    std::cout << "[BNO055] Probing I2C address 0x" << std::hex << std::uppercase
              << static_cast<int>(address) << std::dec << std::endl;

    address_ = address;

    if (!WaitForChipId(address, chip_id)) {
        std::cout << "[BNO055] Address 0x" << std::hex << std::uppercase
                  << static_cast<int>(address) << std::dec
                  << " did not respond with CHIP_ID 0xA0." << std::endl;
        return false;
    }

    if (!SetPage(0x00)) {
        std::cout << "[BNO055] Failed to set page 0." << std::endl;
        return false;
    }

    if (!SetPowerMode(POWER_MODE_NORMAL)) {
        std::cout << "[BNO055] Failed to set power mode normal." << std::endl;
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    if (!SetClockSource(CLOCK_SOURCE_INTERNAL)) {
        std::cout << "[BNO055] Failed to set clock source." << std::endl;
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    uint8_t mode = OPERATION_MODE_CONFIG;
    if (!WriteRegister(BNO055_OPR_MODE_ADDR, mode)) {
        std::cout << "[BNO055] Failed to enter config mode." << std::endl;
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));

    mode = OPERATION_MODE_NDOF;
    if (!WriteRegister(BNO055_OPR_MODE_ADDR, mode)) {
        std::cout << "[BNO055] Failed to enter NDOF mode." << std::endl;
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));

    if (ReadCalibrationStatus(calib_status)) {
        std::cout << "[BNO055] calibration status 0x" << std::hex << std::uppercase
                  << static_cast<int>(calib_status) << std::dec << std::endl;
    }

    std::cout << "[BNO055] initialized successfully at address 0x"
              << std::hex << std::uppercase << static_cast<int>(address_)
              << std::dec << " in NDOF mode." << std::endl;
    return true;
}

bool BNO055::Init() {
    const uint8_t candidates[] = {address_, DEFAULT_ADDRESS, ALTERNATE_ADDRESS};

    ScanForAddress();

    if (ResetSensor()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    for (uint8_t candidate : candidates) {
        if (TryInitAddress(candidate)) {
            return true;
        }
    }

    std::cout << "[BNO055] Init Failed: no candidate address returned CHIP_ID 0xA0." << std::endl;
    return false;
}

bool BNO055::GetEuler(double& roll, double& pitch, double& yaw) {
    uint8_t buffer[6];
    if (!i2c_->ReadI2C(address_, BNO055_EULER_H_LSB_ADDR, buffer, 6)) return false;
    
    int16_t h = (buffer[1] << 8) | buffer[0];
    int16_t r = (buffer[3] << 8) | buffer[2];
    int16_t p = (buffer[5] << 8) | buffer[4];

    // Data format: 1 degree = 16 LSB
    yaw   = h / 16.0;
    roll  = r / 16.0;
    pitch = p / 16.0;
    return true;
}

bool BNO055::GetQuaternion(double& w, double& x, double& y, double& z) {
    uint8_t buffer[8];
    if (!i2c_->ReadI2C(address_, BNO055_QUATERNION_DATA_W_LSB_ADDR, buffer, 8)) return false;

    int16_t qw = (buffer[1] << 8) | buffer[0];
    int16_t qx = (buffer[3] << 8) | buffer[2];
    int16_t qy = (buffer[5] << 8) | buffer[4];
    int16_t qz = (buffer[7] << 8) | buffer[6];

    // Data format: 1 quaternion = 2^14 LSB
    w = qw / 16384.0;
    x = qx / 16384.0;
    y = qy / 16384.0;
    z = qz / 16384.0;
    return true;
}

bool BNO055::GetLinearAccel(double& ax, double& ay, double& az) {
    uint8_t buffer[6];
    if (!i2c_->ReadI2C(address_, BNO055_LINEAR_ACCEL_DATA_X_LSB_ADDR, buffer, 6)) return false;

    int16_t x = (buffer[1] << 8) | buffer[0];
    int16_t y = (buffer[3] << 8) | buffer[2];
    int16_t z = (buffer[5] << 8) | buffer[4];

    // Data format: 1 m/s^2 = 100 LSB
    ax = x / 100.0;
    ay = y / 100.0;
    az = z / 100.0;
    return true;
}

bool BNO055::GetGyro(double& gx, double& gy, double& gz) {
    uint8_t buffer[6];
    if (!i2c_->ReadI2C(address_, BNO055_GYRO_DATA_X_LSB_ADDR, buffer, 6)) return false;

    int16_t x = (buffer[1] << 8) | buffer[0];
    int16_t y = (buffer[3] << 8) | buffer[2];
    int16_t z = (buffer[5] << 8) | buffer[4];

    // Data format: 1 Dps = 16 LSB
    gx = x / 16.0;
    gy = y / 16.0;
    gz = z / 16.0;
    return true;
}