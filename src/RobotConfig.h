#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

struct SensorConfig {
    float forwardOffset = 0.45f;  // Normalized offset from center (0-1 range, 1 = image height/2)
    float lateralGap = 0.15f;     // Normalized gap between adjacent sensors
    int sensorCount = 5;
};

struct WheelConfig {
    float lateralOffset = 0.4f;   // Normalized lateral offset from center (0-1 range, 1 = image width/2)
    float forwardOffset = 0.0f;   // Normalized forward offset from center
};

struct WheeledRobotConfig {
    // Image dimensions in pixels
    float imageWidth = 100.0f;
    float imageHeight = 100.0f;
    
    // Wheel configuration (normalized positions relative to center)
    WheelConfig leftWheel = {-0.4f, 0.0f};
    WheelConfig rightWheel = {0.4f, 0.0f};
    
    // Sensor configuration
    SensorConfig sensors = {0.45f, 0.12f, 5};
    
    // Physics
    float wheelBase = 40.0f;      // Actual wheel base in world units
    float baseSpeed = 80.0f;
    
    // Convert normalized sensor position to world offset
    float getSensorForwardOffset() const {
        return sensors.forwardOffset * (imageHeight / 2.0f);
    }
    
    float getSensorLateralGap() const {
        return sensors.lateralGap * (imageWidth / 2.0f);
    }
};

struct DroneConfig {
    // Image dimensions in pixels
    float imageWidth = 100.0f;
    float imageHeight = 100.0f;
    
    // Physics
    float maxSpeed = 150.0f;
    float maxAcceleration = 80.0f;
};

#endif // ROBOT_CONFIG_H