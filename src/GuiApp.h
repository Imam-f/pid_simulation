#ifndef GUI_APP_H
#define GUI_APP_H

#include "SimEvent.h"
#include "RobotConfig.h"
#include <vector>
#include <deque>
#include <string>

struct PlotData {
    std::deque<double> time;
    std::deque<double> error;
    std::deque<double> proportional;
    std::deque<double> integral;
    std::deque<double> derivative;
    std::deque<double> controlOutput;

    static constexpr size_t MAX_POINTS = 500;

    void addPoint(double t, const ControlStateUpdate& ctrl);
    void clear();
};

struct ConsoleLog {
    struct Entry {
        LogMessage::Level level;
        std::string message;
        double timestamp;
    };
    std::deque<Entry> entries;
    bool autoScroll = true;

    static constexpr size_t MAX_ENTRIES = 200;

    void addEntry(const LogMessage& msg);
    void clear();
};

struct RobotTexture {
    unsigned int textureId = 0;
    int width = 0;
    int height = 0;
    bool loaded = false;
};

class GuiApp {
public:
    GuiApp(
        EventQueue<SimCommand>& commandQueue,
        EventQueue<SimStateEvent>& stateQueue
    );
    ~GuiApp();

    void gui();
    void processStateEvents();

    // Robot configurations - set these before running
    WheeledRobotConfig wheeledConfig;
    DroneConfig droneConfig;

private:
    EventQueue<SimCommand>& m_commandQueue;
    EventQueue<SimStateEvent>& m_stateQueue;

    // Robot textures
    RobotTexture m_wheeledTexture;
    RobotTexture m_droneTexture;
    std::string m_wheeledImagePath = "wheel.png";
    std::string m_droneImagePath = "drone.png";

    // Environment texture
    std::vector<uint8_t> m_envPixels;
    unsigned int m_envTextureId = 0;
    int m_envWidth = 800;
    int m_envHeight = 600;
    bool m_envTextureNeedsUpdate = false;
    bool m_envTextureCreated = false;

    // Current state
    RobotStateUpdate m_robotState{};
    SimulationStatusUpdate m_simStatus{};
    PlotData m_plotData;
    ConsoleLog m_console;

    // GUI input state
    float m_dt = 0.016f;
    float m_kp = 1.0f;
    float m_ki = 0.0f;
    float m_kd = 0.1f;
    int m_selectedRobotType = 1;
    int m_selectedEnvType = 1;
    int m_selectedTask = 1;
    float m_targetX = 400.0f;
    float m_targetY = 100.0f;
    bool m_paramsChanged = false;

    void renderCanvas();
    void renderPlots();
    void renderControls();
    void renderParameters();
    void renderConsole();

    void sendCommand(const SimCommand& cmd);
    
    // Texture management
    bool loadRobotTexture(const std::string& path, RobotTexture& texture);
    bool loadRobotTextures();
    void createEnvTexture();
    void updateEnvTexture();
    
    // Robot rendering
    void drawRobotOnCanvas(ImDrawList* drawList, ImVec2 canvasPos, ImVec2 canvasSize);
    void drawRotatedImage(ImDrawList* drawList, unsigned int textureId,
                          ImVec2 center, ImVec2 size, float angle);
    void drawSensorsOnCanvas(ImDrawList* drawList, ImVec2 canvasPos, ImVec2 canvasSize);
};

#endif // GUI_APP_H