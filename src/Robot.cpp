#include "Robot.h"
#include "Environment.h"
#include <cmath>
#include <algorithm>

// ============================================================================
// PIDController
// ============================================================================

float PIDController::compute(float error, float dt)
{
    if (dt <= 0.0f) return 0.0f;

    float p = kp * error;

    integral += error * dt;
    float maxIntegral = 1000.0f;
    integral = std::clamp(integral, -maxIntegral, maxIntegral);
    float i = ki * integral;

    float derivative = (error - prevError) / dt;
    float d = kd * derivative;
    prevError = error;

    return p + i + d;
}

void PIDController::reset()
{
    integral = 0.0f;
    prevError = 0.0f;
}

// ============================================================================
// Robot Base Class
// ============================================================================

Robot::Robot(float startX, float startY, float startAngle)
{
    m_state.x = startX;
    m_state.y = startY;
    m_state.angle = startAngle;
    m_initialState = m_state;
}

void Robot::reset()
{
    m_state = m_initialState;
    m_pid.reset();
    m_controlOutput = ControlOutput{};
}

void Robot::setPIDParams(float kp, float ki, float kd)
{
    m_pid.kp = kp;
    m_pid.ki = ki;
    m_pid.kd = kd;
}

void Robot::setTarget(float x, float y)
{
    m_targetX = x;
    m_targetY = y;
}

const RobotState& Robot::getState() const
{
    return m_state;
}

const ControlOutput& Robot::getControlOutput() const
{
    return m_controlOutput;
}

// ============================================================================
// Drone
// ============================================================================

Drone::Drone(float startX, float startY, const DroneConfig& config)
    : Robot(startX, startY, 0.0f)
    , m_config(config)
{
}

void Drone::update(float dt, const Environment& env)
{
    (void)env;

    float errorX = m_targetX - m_state.x;
    float errorY = m_targetY - m_state.y;
    float distanceError = std::sqrt(errorX * errorX + errorY * errorY);

    m_pidX.kp = m_pid.kp;
    m_pidX.ki = m_pid.ki;
    m_pidX.kd = m_pid.kd;
    m_pidY.kp = m_pid.kp;
    m_pidY.ki = m_pid.ki;
    m_pidY.kd = m_pid.kd;

    float controlX = m_pidX.compute(errorX, dt);
    float controlY = m_pidY.compute(errorY, dt);

    float desiredVelX = std::clamp(controlX, -m_config.maxSpeed, m_config.maxSpeed);
    float desiredVelY = std::clamp(controlY, -m_config.maxSpeed, m_config.maxSpeed);

    float accelX = (desiredVelX - m_state.velocityX) / dt;
    float accelY = (desiredVelY - m_state.velocityY) / dt;

    float accelMag = std::sqrt(accelX * accelX + accelY * accelY);
    if (accelMag > m_config.maxAcceleration) {
        float scale = m_config.maxAcceleration / accelMag;
        accelX *= scale;
        accelY *= scale;
    }

    m_state.velocityX += accelX * dt;
    m_state.velocityY += accelY * dt;

    float speed = std::sqrt(m_state.velocityX * m_state.velocityX +
                            m_state.velocityY * m_state.velocityY);
    if (speed > m_config.maxSpeed) {
        float scale = m_config.maxSpeed / speed;
        m_state.velocityX *= scale;
        m_state.velocityY *= scale;
    }

    m_state.x += m_state.velocityX * dt;
    m_state.y += m_state.velocityY * dt;

    if (speed > 1.0f) {
        m_state.angle = std::atan2(m_state.velocityY, m_state.velocityX);
    }

    m_controlOutput.error = distanceError;
    m_controlOutput.proportional = m_pid.kp * distanceError;
    m_controlOutput.integral = m_pid.ki * m_pidX.integral;
    m_controlOutput.derivative = m_pid.kd * (distanceError - m_pid.prevError) / dt;
    m_controlOutput.output = std::sqrt(controlX * controlX + controlY * controlY);
}

void Drone::reset()
{
    Robot::reset();
    m_pidX.reset();
    m_pidY.reset();
}

std::string Drone::getTypeName() const
{
    return "Drone";
}

float Drone::getImageWidth() const
{
    return m_config.imageWidth;
}

float Drone::getImageHeight() const
{
    return m_config.imageHeight;
}

// ============================================================================
// WheeledRobot
// ============================================================================

WheeledRobot::WheeledRobot(float startX, float startY, float startAngle,
                           const WheeledRobotConfig& config)
    : Robot(startX, startY, startAngle)
    , m_config(config)
{
    initializeSensors();
}

void WheeledRobot::initializeSensors()
{
    m_lineSensors.clear();

    float forwardOffset = m_config.getSensorForwardOffset();
    float lateralGap = m_config.getSensorLateralGap();
    int sensorCount = m_config.sensors.sensorCount;
    int halfCount = sensorCount / 2;

    for (int i = 0; i < sensorCount; ++i) {
        LineSensor sensor;
        
        // World space offsets
        sensor.offsetX = forwardOffset;
        sensor.offsetY = (i - halfCount) * lateralGap;
        
        // Normalized positions for rendering (relative to image center, range -0.5 to 0.5)
        sensor.normalizedX = m_config.sensors.forwardOffset * 0.5f;
        sensor.normalizedY = (static_cast<float>(i - halfCount) / halfCount) * 
                             m_config.sensors.lateralGap * 0.5f * halfCount;
        
        sensor.reading = false;
        m_lineSensors.push_back(sensor);
    }
}

void WheeledRobot::updateSensorReadings(const Environment& env)
{
    float cosA = std::cos(m_state.angle);
    float sinA = std::sin(m_state.angle);

    for (auto& sensor : m_lineSensors) {
        float worldX = m_state.x + sensor.offsetX * cosA - sensor.offsetY * sinA;
        float worldY = m_state.y + sensor.offsetX * sinA + sensor.offsetY * cosA;
        sensor.reading = env.isLineAt(worldX, worldY);
    }
}

float WheeledRobot::computeLineError() const
{
    float weightedSum = 0.0f;
    float totalWeight = 0.0f;
    int halfCount = static_cast<int>(m_lineSensors.size()) / 2;

    for (size_t i = 0; i < m_lineSensors.size(); ++i) {
        if (m_lineSensors[i].reading) {
            float weight = static_cast<float>(i) - halfCount;
            weightedSum += weight;
            totalWeight += 1.0f;
        }
    }

    if (totalWeight > 0.0f) {
        return weightedSum / totalWeight;
    }

    return (m_pid.prevError > 0.0f) ? 3.0f : -3.0f;
}

void WheeledRobot::update(float dt, const Environment& env)
{
    updateSensorReadings(env);

    float error = computeLineError();
    float steeringControl = m_pid.compute(error, dt);

    float leftSpeed = m_config.baseSpeed + steeringControl;
    float rightSpeed = m_config.baseSpeed - steeringControl;

    float maxWheelSpeed = m_config.baseSpeed * 2.0f;
    leftSpeed = std::clamp(leftSpeed, -maxWheelSpeed, maxWheelSpeed);
    rightSpeed = std::clamp(rightSpeed, -maxWheelSpeed, maxWheelSpeed);

    float linearVelocity = (leftSpeed + rightSpeed) / 2.0f;
    float angularVelocity = (leftSpeed - rightSpeed) / m_config.wheelBase;

    m_state.angularVelocity = angularVelocity;
    m_state.angle += angularVelocity * dt;

    while (m_state.angle > 3.14159f) m_state.angle -= 2.0f * 3.14159f;
    while (m_state.angle < -3.14159f) m_state.angle += 2.0f * 3.14159f;

    m_state.velocityX = linearVelocity * std::cos(m_state.angle);
    m_state.velocityY = linearVelocity * std::sin(m_state.angle);

    m_state.x += m_state.velocityX * dt;
    m_state.y += m_state.velocityY * dt;

    m_controlOutput.error = error;
    m_controlOutput.proportional = m_pid.kp * error;
    m_controlOutput.integral = m_pid.ki * m_pid.integral;
    m_controlOutput.derivative = m_pid.kd * (error - m_pid.prevError);
    m_controlOutput.output = steeringControl;
}

void WheeledRobot::reset()
{
    Robot::reset();
    for (auto& sensor : m_lineSensors) {
        sensor.reading = false;
    }
}

std::string WheeledRobot::getTypeName() const
{
    return "WheeledRobot";
}

float WheeledRobot::getImageWidth() const
{
    return m_config.imageWidth;
}

float WheeledRobot::getImageHeight() const
{
    return m_config.imageHeight;
}

const std::vector<LineSensor>& WheeledRobot::getLineSensors() const
{
    return m_lineSensors;
}

std::vector<bool> WheeledRobot::getSensorReadings() const
{
    std::vector<bool> readings;
    readings.reserve(m_lineSensors.size());
    for (const auto& sensor : m_lineSensors) {
        readings.push_back(sensor.reading);
    }
    return readings;
}