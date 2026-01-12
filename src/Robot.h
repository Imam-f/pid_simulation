#ifndef ROBOT_H
#define ROBOT_H

#include "RobotConfig.h"
#include <vector>
#include <string>

class Environment;

struct PIDController {
    float kp = 1.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float integral = 0.0f;
    float prevError = 0.0f;

    float compute(float error, float dt);
    void reset();
};

struct RobotState {
    float x = 0.0f;
    float y = 0.0f;
    float angle = 0.0f;
    float velocityX = 0.0f;
    float velocityY = 0.0f;
    float angularVelocity = 0.0f;
};

struct ControlOutput {
    float error = 0.0f;
    float proportional = 0.0f;
    float integral = 0.0f;
    float derivative = 0.0f;
    float output = 0.0f;
};

class Robot {
public:
    Robot(float startX, float startY, float startAngle);
    virtual ~Robot() = default;

    virtual void update(float dt, const Environment& env) = 0;
    virtual void reset();
    virtual std::string getTypeName() const = 0;
    virtual float getImageWidth() const = 0;
    virtual float getImageHeight() const = 0;

    void setPIDParams(float kp, float ki, float kd);
    void setTarget(float x, float y);

    const RobotState& getState() const;
    const ControlOutput& getControlOutput() const;

protected:
    RobotState m_state;
    RobotState m_initialState;
    PIDController m_pid;
    ControlOutput m_controlOutput;
    float m_targetX = 0.0f;
    float m_targetY = 0.0f;
};

class Drone : public Robot {
public:
    Drone(float startX, float startY, const DroneConfig& config = DroneConfig{});
    ~Drone() override = default;

    void update(float dt, const Environment& env) override;
    void reset() override;
    std::string getTypeName() const override;
    float getImageWidth() const override;
    float getImageHeight() const override;

    const DroneConfig& getConfig() const { return m_config; }

private:
    DroneConfig m_config;
    PIDController m_pidX;
    PIDController m_pidY;
};

struct LineSensor {
    float offsetX;  // World offset from robot center (forward direction)
    float offsetY;  // World offset from robot center (lateral direction)
    float normalizedX; // Normalized position for rendering
    float normalizedY;
    bool reading = false;
};

class WheeledRobot : public Robot {
public:
    WheeledRobot(float startX, float startY, float startAngle, 
                 const WheeledRobotConfig& config = WheeledRobotConfig{});
    ~WheeledRobot() override = default;

    void update(float dt, const Environment& env) override;
    void reset() override;
    std::string getTypeName() const override;
    float getImageWidth() const override;
    float getImageHeight() const override;

    const std::vector<LineSensor>& getLineSensors() const;
    std::vector<bool> getSensorReadings() const;
    const WheeledRobotConfig& getConfig() const { return m_config; }

private:
    WheeledRobotConfig m_config;
    std::vector<LineSensor> m_lineSensors;

    void initializeSensors();
    void updateSensorReadings(const Environment& env);
    float computeLineError() const;
};

#endif // ROBOT_H