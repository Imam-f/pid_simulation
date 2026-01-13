#include "Simulation.h"
#include <thread>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <fstream>

Simulation::Simulation(
    EventQueue<SimCommand>& commandQueue,
    EventQueue<SimStateEvent>& stateQueue
)
    : m_commandQueue(commandQueue)
    , m_stateQueue(stateQueue)
{
    resetSimulation();
}

Simulation::~Simulation()
{
    stop();
}

void Simulation::run()
{
    sendLog(LogMessage::Level::Info, "Simulation thread started");

    // Initialize environment and robot
    createEnvironment();
    createRobot();
    sendEnvironmentUpdate();
    sendStatusUpdate();
    sendStateUpdates();

    auto lastTime = std::chrono::steady_clock::now();
    double accumulator = 0.0;

    while (!m_shouldStop) {
        // Process incoming commands
        processCommands();

        auto currentTime = std::chrono::steady_clock::now();
        double frameTime = std::chrono::duration<double>(currentTime - lastTime).count();
        lastTime = currentTime;

        // Cap frame time to avoid spiral of death
        if (frameTime > 0.1) {
            frameTime = 0.1;
        }

        if (m_running && !m_paused) {
            accumulator += frameTime;

            // Fixed timestep simulation
            while (accumulator >= m_dt) {
                stepSimulation();
                m_simTime += m_dt;
                accumulator -= m_dt;
                sendStateUpdates();
                sendStatusUpdate();
            }
        }

        // Sleep to avoid busy waiting (target ~60 updates/sec when paused)
        if (m_paused || !m_running) {
            std::this_thread::sleep_for(std::chrono::milliseconds(16));
        } else {
            // Small sleep to prevent 100% CPU
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    sendLog(LogMessage::Level::Info, "Simulation thread stopped");
}

void Simulation::stop()
{
    m_shouldStop = true;
}

void Simulation::processCommands()
{
    SimCommand cmd;
    while (m_commandQueue.tryPop(cmd)) {
        std::visit([this](auto&& command) {
            using T = std::decay_t<decltype(command)>;

            if constexpr (std::is_same_v<T, StartCommand>) {
                m_running = true;
                m_paused = false;
                sendLog(LogMessage::Level::Info, "Simulation started");
                sendStatusUpdate();
            }
            else if constexpr (std::is_same_v<T, PauseCommand>) {
                m_paused = !m_paused;
                if (m_paused) {
                    sendLog(LogMessage::Level::Info, "Simulation paused");
                } else {
                    sendLog(LogMessage::Level::Info, "Simulation resumed");
                }
                sendStatusUpdate();
            }
            else if constexpr (std::is_same_v<T, ResetCommand>) {
                resetSimulation();
                sendLog(LogMessage::Level::Info, "Simulation reset");
                sendEnvironmentUpdate();
                sendStatusUpdate();
                sendStateUpdates();
            }
            else if constexpr (std::is_same_v<T, UpdateParamsCommand>) {
                m_dt = command.dt;
                m_kp = command.kp;
                m_ki = command.ki;
                m_kd = command.kd;

                if (m_robot) {
                    m_robot->setPIDParams(m_kp, m_ki, m_kd);
                }

                std::ostringstream oss;
                oss << std::fixed << std::setprecision(3);
                oss << "Parameters updated: dt=" << m_dt
                    << " Kp=" << m_kp << " Ki=" << m_ki << " Kd=" << m_kd;
                sendLog(LogMessage::Level::Info, oss.str());
            }
            else if constexpr (std::is_same_v<T, SetTaskCommand>) {
                m_currentTask = (command.task == SetTaskCommand::TaskType::TargetReaching)
                    ? TaskType::TargetReaching
                    : TaskType::LineFollowing;

                std::string taskName = (m_currentTask == TaskType::TargetReaching)
                    ? "Target Reaching" : "Line Following";
                sendLog(LogMessage::Level::Info, "Task set to: " + taskName);

                resetSimulation();
                sendEnvironmentUpdate();
                sendStatusUpdate();
                sendStateUpdates();
            }
            else if constexpr (std::is_same_v<T, SetRobotTypeCommand>) {
                m_currentRobotType = (command.type == SetRobotTypeCommand::RobotType::Drone)
                    ? RobotType::Drone
                    : RobotType::WheeledRobot;

                std::string robotName = (m_currentRobotType == RobotType::Drone)
                    ? "Drone" : "Wheeled Robot";
                sendLog(LogMessage::Level::Info, "Robot type set to: " + robotName);

                createRobot();
                sendStatusUpdate();
                sendStateUpdates();
            }
            else if constexpr (std::is_same_v<T, SetEnvironmentTypeCommand>) {
                m_currentEnvType = (command.type == SetEnvironmentTypeCommand::EnvType::GridWorld)
                    ? EnvironmentType::GridWorld
                    : EnvironmentType::ContinuousLine;

                std::string envName = (m_currentEnvType == EnvironmentType::GridWorld)
                    ? "Grid World" : "Continuous Line";
                sendLog(LogMessage::Level::Info, "Environment type set to: " + envName);

                createEnvironment();
                createRobot();
                sendEnvironmentUpdate();
                sendStatusUpdate();
                sendStateUpdates();
            }
            else if constexpr (std::is_same_v<T, SetTargetCommand>) {
                if (m_robot) {
                    m_robot->setTarget(command.x, command.y);

                    std::ostringstream oss;
                    oss << std::fixed << std::setprecision(1);
                    oss << "Target set to: (" << command.x << ", " << command.y << ")";
                    sendLog(LogMessage::Level::Info, oss.str());
                }

                if (m_currentEnvType == EnvironmentType::GridWorld) {
                    auto* grid = dynamic_cast<GridWorld*>(m_environment.get());
                    if (grid) {
                        grid->setTarget(command.x, command.y);
                        grid->generate();
                        sendEnvironmentUpdate();
                    }
                }
            }
        }, cmd);
    }
}

void Simulation::stepSimulation()
{
    if (!m_robot || !m_environment) return;

    m_robot->update(m_dt, *m_environment);

    // Check bounds
    const auto& state = m_robot->getState();
    if (state.x < 0 || state.x >= m_envWidth ||
        state.y < 0 || state.y >= m_envHeight) {
        sendLog(LogMessage::Level::Warning, "Robot out of bounds!");
    }
}

void Simulation::sendStateUpdates()
{
    if (!m_robot) return;

    // Send robot state
    const auto& state = m_robot->getState();
    RobotStateUpdate robotUpdate;
    robotUpdate.x = state.x;
    robotUpdate.y = state.y;
    robotUpdate.angle = state.angle;

    // Include sensor readings for wheeled robot
    auto* wheeled = dynamic_cast<WheeledRobot*>(m_robot.get());
    if (wheeled) {
        robotUpdate.lineSensorReadings = wheeled->getSensorReadings();
    }

    m_stateQueue.push(robotUpdate);

    // Send control state
    const auto& ctrl = m_robot->getControlOutput();
    ControlStateUpdate ctrlUpdate;
    ctrlUpdate.error = ctrl.error;
    ctrlUpdate.proportional = ctrl.proportional;
    ctrlUpdate.integral = ctrl.integral;
    ctrlUpdate.derivative = ctrl.derivative;
    ctrlUpdate.controlOutput = ctrl.output;

    m_stateQueue.push(ctrlUpdate);
}

void Simulation::sendLog(LogMessage::Level level, const std::string& message)
{
    LogMessage log;
    log.level = level;
    log.message = message;
    log.timestamp = m_simTime;

    m_stateQueue.push(log);
}

void Simulation::sendEnvironmentUpdate()
{
    if (!m_environment) return;

    EnvironmentUpdate envUpdate;
    envUpdate.pixelData = m_environment->getPixelData();
    envUpdate.width = m_environment->getWidth();
    envUpdate.height = m_environment->getHeight();

    m_stateQueue.push(envUpdate);
}

void Simulation::sendStatusUpdate()
{
    SimulationStatusUpdate status;
    status.isRunning = m_running;
    status.isPaused = m_paused;
    status.simTime = m_simTime;

    m_stateQueue.push(status);
}

void Simulation::createRobot()
{
    float startX, startY, startAngle;

    if (m_currentTask == TaskType::LineFollowing &&
        m_currentEnvType == EnvironmentType::ContinuousLine) {
        // Start at line beginning
        auto* line = dynamic_cast<ContinuousLine*>(m_environment.get());
        if (line) {
            auto pos = line->getStartPosition();
            startX = pos.first;
            startY = pos.second;
            startAngle = line->getStartAngle();
        } else {
            startX = 50.0f;
            startY = m_envHeight - 50.0f;
            startAngle = -3.14159f / 4.0f;
        }
    } else {
        // Start at center-bottom for target reaching
        startX = m_envWidth / 2.0f;
        startY = m_envHeight - 100.0f;
        startAngle = -3.14159f / 2.0f; // Facing up
    }

    if (m_currentRobotType == RobotType::Drone) {
        m_robot = std::make_unique<Drone>(startX, startY);
    } else {
        m_robot = std::make_unique<WheeledRobot>(startX, startY, startAngle);
    }

    m_robot->setPIDParams(m_kp, m_ki, m_kd);

    // Set target for target reaching task
    if (m_currentTask == TaskType::TargetReaching) {
        if (m_currentEnvType == EnvironmentType::GridWorld) {
            auto* grid = dynamic_cast<GridWorld*>(m_environment.get());
            if (grid) {
                float tx, ty;
                grid->getTarget(tx, ty);
                m_robot->setTarget(tx, ty);
            }
        } else {
            m_robot->setTarget(m_envWidth / 2.0f, 100.0f);
        }
    }

    std::string robotName = m_robot->getTypeName();
    sendLog(LogMessage::Level::Info, "Created robot: " + robotName);
}

void Simulation::createEnvironment()
{
    if (m_currentEnvType == EnvironmentType::GridWorld) {
        m_environment = std::make_unique<GridWorld>(m_envWidth, m_envHeight, 50);
    } else {
        m_environment = std::make_unique<ContinuousLine>(m_envWidth, m_envHeight, 20);
    }

    m_environment->generate();

    std::string envName = (m_currentEnvType == EnvironmentType::GridWorld)
        ? "Grid World" : "Continuous Line";
    sendLog(LogMessage::Level::Info, "Created environment: " + envName);
}

void Simulation::resetSimulation()
{
    m_running = false;
    m_paused = true;
    m_simTime = 0.0;

    if (m_environment) {
        m_environment->reset();
    }

    createRobot();
}