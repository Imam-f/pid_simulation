#ifndef SIM_EVENT_H
#define SIM_EVENT_H

#include <variant>
#include <string>
#include <vector>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <chrono>

// Command events (GUI -> Simulation)
struct StartCommand {};
struct PauseCommand {};
struct ResetCommand {};
struct UpdateParamsCommand {
    float dt;
    float kp;
    float ki;
    float kd;
};
struct SetTaskCommand {
    enum class TaskType { TargetReaching, LineFollowing };
    TaskType task;
};
struct SetRobotTypeCommand {
    enum class RobotType { Drone, WheeledRobot };
    RobotType type;
};
struct SetEnvironmentTypeCommand {
    enum class EnvType { GridWorld, ContinuousLine };
    EnvType type;
};
struct SetTargetCommand {
    float x;
    float y;
};

using SimCommand = std::variant<
    StartCommand,
    PauseCommand,
    ResetCommand,
    UpdateParamsCommand,
    SetTaskCommand,
    SetRobotTypeCommand,
    SetEnvironmentTypeCommand,
    SetTargetCommand
>;

// State events (Simulation -> GUI)
struct RobotStateUpdate {
    float x, y;
    float angle;
    std::vector<bool> lineSensorReadings;
};
struct ControlStateUpdate {
    float error;
    float proportional;
    float integral;
    float derivative;
    float controlOutput;
};
struct LogMessage {
    enum class Level { Info, Warning, Error };
    Level level;
    std::string message;
    double timestamp;
};
struct SimulationStatusUpdate {
    bool isRunning;
    bool isPaused;
    double simTime;
};
struct EnvironmentUpdate {
    std::vector<uint8_t> pixelData;
    int width;
    int height;
};

using SimStateEvent = std::variant<
    RobotStateUpdate,
    ControlStateUpdate,
    LogMessage,
    SimulationStatusUpdate,
    EnvironmentUpdate
>;

// Thread-safe event queue
template <typename T>
class EventQueue {
public:
    void push(const T& event)
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_queue.push(event);
        }
        m_cv.notify_one();
    }

    void push(T&& event)
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_queue.push(std::move(event));
        }
        m_cv.notify_one();
    }

    bool tryPop(T& event)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_queue.empty()) {
            return false;
        }
        event = std::move(m_queue.front());
        m_queue.pop();
        return true;
    }

    bool waitPop(T& event, std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        if (!m_cv.wait_for(lock, timeout, [this] { return !m_queue.empty(); })) {
            return false;
        }
        event = std::move(m_queue.front());
        m_queue.pop();
        return true;
    }

    void clear()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        while (!m_queue.empty()) {
            m_queue.pop();
        }
    }

    bool empty() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_queue.empty();
    }

private:
    std::queue<T> m_queue;
    mutable std::mutex m_mutex;
    std::condition_variable m_cv;
};

#endif // SIM_EVENT_H