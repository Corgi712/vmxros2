#ifndef BNO055_H
#define BNO055_H

#include <memory>
#include "VMXPi.h"
#include "i2c.h"

namespace studica_driver {

class BNO055 {
public:
    // BNO055 default I2C addresses
    static constexpr uint8_t DEFAULT_ADDRESS = 0x28;
    static constexpr uint8_t ALTERNATE_ADDRESS = 0x29;

    BNO055(std::shared_ptr<VMXPi> vmx, uint8_t address = DEFAULT_ADDRESS);
    ~BNO055();

    /**
     * Initializes the BNO055 sensor by validating the CHIP ID 
     * and setting it to NDOF (Nine Degrees of Freedom) mode.
     * @return true if successful, false otherwise.
     */
    bool Init();
    uint8_t ScanForAddress();
    
    // Reads Euler angles (roll, pitch, yaw) in degrees. Returns true on success.
    bool GetEuler(double& roll, double& pitch, double& yaw);
    
    // Reads Quaternions (w, x, y, z). Returns true on success.
    bool GetQuaternion(double& w, double& x, double& y, double& z);
    
    // Reads Linear Acceleration (gravity-compensated) in m/s^2. Returns true on success.
    bool GetLinearAccel(double& ax, double& ay, double& az);
    
    // Reads Angular Velocity (Gyroscope) in degrees per second (dps). Returns true on success.
    bool GetGyro(double& gx, double& gy, double& gz);

    uint8_t GetAddress() const;

private:
    bool TryInitAddress(uint8_t address);
    bool WaitForChipId(uint8_t address, uint8_t& chip_id);
    bool WriteRegister(uint8_t register_address, uint8_t value);
    bool ReadRegister(uint8_t register_address, uint8_t& value);
    bool ResetSensor();
    bool SetPage(uint8_t page);
    bool SetPowerMode(uint8_t mode);
    bool SetClockSource(uint8_t clock_source);
    bool ReadCalibrationStatus(uint8_t& calib_status);

    std::shared_ptr<I2C> i2c_;
    uint8_t address_;
};

} // namespace studica_driver

#endif // BNO055_H
