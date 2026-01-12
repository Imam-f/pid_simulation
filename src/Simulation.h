#ifndef SIMULATION_H
#define SIMULATION_H

#include "SimEvent.h"
#include "Robot.h"
#include "Environment.h"
#include <memory>
#include <atomic>

enum class TaskType {
    TargetReaching,
    LineFollowing
};

enum class RobotType {
    Drone,
    WheeledRobot
};

enum class EnvironmentType {
    GridWorld,
    ContinuousLine
};

class Simulation {
public:
    Simulation(
        EventQueue<SimCommand>& commandQueue,
        EventQueue<SimStateEvent>& stateQueue
    );
    ~Simulation();

    void run();
    void stop();

private:
    EventQueue<SimCommand>& m_commandQueue;
    EventQueue<SimStateEvent>& m_stateQueue;

    std::unique_ptr<Robot> m_robot;
    std::unique_ptr<Environment> m_environment;

    std::atomic<bool> m_running{false};
    std::atomic<bool> m_paused{true};
    std::atomic<bool> m_shouldStop{false};

    float m_dt = 0.016f;
    float m_kp = 1.0f;
    float m_ki = 0.0f;
    float m_kd = 0.1f;
    double m_simTime = 0.0;

    TaskType m_currentTask = TaskType::LineFollowing;
    RobotType m_currentRobotType = RobotType::WheeledRobot;
    EnvironmentType m_currentEnvType = EnvironmentType::ContinuousLine;

    int m_envWidth = 800;
    int m_envHeight = 600;

    void processCommands();
    void stepSimulation();
    void sendStateUpdates();
    void sendLog(LogMessage::Level level, const std::string& message);

    void createRobot();
    void createEnvironment();
    void resetSimulation();
    void sendEnvironmentUpdate();
    void sendStatusUpdate();
};

#endif // SIMULATION_H