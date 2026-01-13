#include <glad/glad.h>
#include "imgui.h"
#include "implot/implot.h"
#include "hello_imgui/hello_imgui.h"
#include "GuiApp.h"
#include "Simulation.h"

// #define STB_IMAGE_IMPLEMENTATION
// #include "stb_image.h"
#include <stb_image.h>

#include <cmath>
#include <algorithm>
#include <iostream>

#include <iostream>
#include <fstream>
// ============================================================================
// PlotData
// ============================================================================

void PlotData::addPoint(double t, const ControlStateUpdate& ctrl)
{
    time.push_back(t);
    error.push_back(ctrl.error);
    proportional.push_back(ctrl.proportional);
    integral.push_back(ctrl.integral);
    derivative.push_back(ctrl.derivative);
    controlOutput.push_back(ctrl.controlOutput);

    while (time.size() > MAX_POINTS) {
        time.pop_front();
        error.pop_front();
        proportional.pop_front();
        integral.pop_front();
        derivative.pop_front();
        controlOutput.pop_front();
    }
}

void PlotData::clear()
{
    time.clear();
    error.clear();
    proportional.clear();
    integral.clear();
    derivative.clear();
    controlOutput.clear();
}

// ============================================================================
// ConsoleLog
// ============================================================================

void ConsoleLog::addEntry(const LogMessage& msg)
{
    Entry entry;
    entry.level = msg.level;
    entry.message = msg.message;
    entry.timestamp = msg.timestamp;
    entries.push_back(entry);

    while (entries.size() > MAX_ENTRIES) {
        entries.pop_front();
    }
}

void ConsoleLog::clear()
{
    entries.clear();
}

// ============================================================================
// GuiApp
// ============================================================================

GuiApp::GuiApp(
    EventQueue<SimCommand>& commandQueue,
    EventQueue<SimStateEvent>& stateQueue
)
    : m_commandQueue(commandQueue)
    , m_stateQueue(stateQueue)
{
    m_envPixels.resize(static_cast<size_t>(m_envWidth * m_envHeight * 4), 255);
    
    // Default configurations
    wheeledConfig.imageWidth = 100.0f;
    wheeledConfig.imageHeight = 100.0f;
    wheeledConfig.sensors.forwardOffset = 0.45f;
    wheeledConfig.sensors.lateralGap = 0.12f;
    wheeledConfig.sensors.sensorCount = 5;
    wheeledConfig.leftWheel = {-0.4f, 0.0f};
    wheeledConfig.rightWheel = {0.4f, 0.0f};
    wheeledConfig.wheelBase = 40.0f;
    wheeledConfig.baseSpeed = 80.0f;
    
    droneConfig.imageWidth = 100.0f;
    droneConfig.imageHeight = 100.0f;
    droneConfig.maxSpeed = 150.0f;
    droneConfig.maxAcceleration = 80.0f;
}

GuiApp::~GuiApp()
{
    if (m_envTextureCreated && m_envTextureId != 0) {
        glDeleteTextures(1, &m_envTextureId);
    }
    if (m_wheeledTexture.loaded && m_wheeledTexture.textureId != 0) {
        glDeleteTextures(1, &m_wheeledTexture.textureId);
    }
    if (m_droneTexture.loaded && m_droneTexture.textureId != 0) {
        glDeleteTextures(1, &m_droneTexture.textureId);
    }
}

bool GuiApp::loadRobotTexture(const std::string& path, RobotTexture& texture)
{
    int width, height, channels;
    unsigned char* data = stbi_load(path.c_str(), &width, &height, &channels, 4);
    
    if (!data) {
        std::cerr << "Failed to load texture: " << path << std::endl;
        return false;
    }
    
    glGenTextures(1, &texture.textureId);
    glBindTexture(GL_TEXTURE_2D, texture.textureId);
    
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, 
                 GL_RGBA, GL_UNSIGNED_BYTE, data);
    
    glBindTexture(GL_TEXTURE_2D, 0);
    
    stbi_image_free(data);
    
    texture.width = width;
    texture.height = height;
    texture.loaded = true;
    
    std::cout << "Loaded texture: " << path << " (" << width << "x" << height << ")" << std::endl;
    return true;
}

bool GuiApp::loadRobotTextures()
{
    if (!m_wheeledTexture.loaded) {
        return loadRobotTexture(m_wheeledImagePath, m_wheeledTexture);
    }
    if (!m_droneTexture.loaded) {
        return loadRobotTexture(m_droneImagePath, m_droneTexture);
    }
    return m_wheeledTexture.loaded || m_droneTexture.loaded;
}

void GuiApp::processStateEvents()
{
    SimStateEvent event;
    int eventCount = 0;
    const int maxEventsPerFrame = 100;

    while (m_stateQueue.tryPop(event) && eventCount < maxEventsPerFrame) {
        eventCount++;

        std::visit([this](auto&& e) {
            using T = std::decay_t<decltype(e)>;

            if constexpr (std::is_same_v<T, RobotStateUpdate>) {
                m_robotState = e;
            }
            else if constexpr (std::is_same_v<T, ControlStateUpdate>) {
                // {
                //     std::ofstream outputFile("log.txt");
                //     outputFile << "here too";
                // }
                m_plotData.addPoint(m_simStatus.simTime, e);
            }
            else if constexpr (std::is_same_v<T, LogMessage>) {
                m_console.addEntry(e);
            }
            else if constexpr (std::is_same_v<T, SimulationStatusUpdate>) {
                m_simStatus = e;
            }
            else if constexpr (std::is_same_v<T, EnvironmentUpdate>) {
                m_envPixels = e.pixelData;
                m_envWidth = e.width;
                m_envHeight = e.height;
                m_envTextureNeedsUpdate = true;
            }
        }, event);
    }
}

void GuiApp::gui()
{
    // Load robot textures on first frame
    int texture_status = loadRobotTextures();
    
    char textstatus[50];
    sprintf(textstatus, "%s [%d]", "Simulation Canvas", texture_status);

    // sprintf(textstatus, "Assets folder: %s\n", HelloImGui::AssetExists);
    
    // ImGui::Text("Simulation Canvas");
    ImGui::Text(std::string(textstatus).c_str());
    ImGui::Text(m_wheeledImagePath.c_str());
    
    // Update environment texture if needed
    if (m_envTextureNeedsUpdate) {
        if (!m_envTextureCreated) {
            createEnvTexture();
        } else {
            updateEnvTexture();
        }
        m_envTextureNeedsUpdate = false;
    }

    ImGuiViewport* viewport = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);

    // ImGuiWindowFlags windowFlags =
    //     ImGuiWindowFlags_NoTitleBar |
    //     ImGuiWindowFlags_NoResize |
    //     ImGuiWindowFlags_NoMove |
    //     ImGuiWindowFlags_NoCollapse |
    //     ImGuiWindowFlags_NoBringToFrontOnFocus;

    ImGuiWindowFlags windowFlags =
        ImGuiWindowFlags_NoTitleBar |
        ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoCollapse;

    ImGui::Begin("MainWindow", nullptr, windowFlags);

    float leftPanelWidth = viewport->WorkSize.x * 0.55f;
    ImGui::BeginChild("LeftPanel", ImVec2(leftPanelWidth, 0), false);

    // ImGui::TextColored(ImVec4(1,0,0,1), "DEBUG: UI ACTIVE");
    // ImGui::SameLine();
    // ImGui::Text("Alpha=%.2f", ImGui::GetStyle().Alpha);

    renderCanvas();
    ImGui::Spacing();
    renderControls();
    ImGui::Spacing();
    renderParameters();

    ImGui::EndChild();

    ImGui::SameLine();

    ImGui::BeginChild("RightPanel", ImVec2(0, 0), false);

    renderPlots();
    ImGui::Spacing();
    renderConsole();

    ImGui::EndChild();

    ImGui::End();
}

void GuiApp::renderCanvas()
{
    ImGui::Text("Simulation Canvas");
    ImGui::Separator();

    ImVec2 canvasSize(
        std::min(static_cast<float>(m_envWidth), ImGui::GetContentRegionAvail().x),
        static_cast<float>(m_envHeight) * 0.7f
    );

    float aspectRatio = static_cast<float>(m_envWidth) / m_envHeight;
    if (canvasSize.x / canvasSize.y > aspectRatio) {
        canvasSize.x = canvasSize.y * aspectRatio;
    } else {
        canvasSize.y = canvasSize.x / aspectRatio;
    }

    ImVec2 canvasPos = ImGui::GetCursorScreenPos();

    // Draw environment texture
    if (m_envTextureCreated && m_envTextureId != 0) {
        ImGui::Image(
            (ImTextureID)(intptr_t)m_envTextureId,
            canvasSize,
            ImVec2(0, 0),
            ImVec2(1, 1)
        );
    } else {
        ImDrawList* drawList = ImGui::GetWindowDrawList();
        drawList->AddRectFilled(
            canvasPos,
            ImVec2(canvasPos.x + canvasSize.x, canvasPos.y + canvasSize.y),
            IM_COL32(240, 240, 240, 255)
        );
        ImGui::Dummy(canvasSize);
    }

    // Draw robot overlay
    ImDrawList* drawList = ImGui::GetWindowDrawList();
    drawRobotOnCanvas(drawList, canvasPos, canvasSize);

    // Handle mouse clicks for setting target
    if (ImGui::IsItemHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        ImVec2 mousePos = ImGui::GetMousePos();
        float relX = (mousePos.x - canvasPos.x) / canvasSize.x;
        float relY = (mousePos.y - canvasPos.y) / canvasSize.y;

        m_targetX = relX * m_envWidth;
        m_targetY = relY * m_envHeight;

        SetTargetCommand cmd;
        cmd.x = m_targetX;
        cmd.y = m_targetY;
        sendCommand(cmd);
    }

    // Status text
    ImGui::Text("Robot: (%.1f, %.1f) Angle: %.1f deg",
        m_robotState.x, m_robotState.y,
        m_robotState.angle * 180.0f / 3.14159f);
    ImGui::SameLine();
    ImGui::Text("| Time: %.2f s", m_simStatus.simTime);

    // Sensor readings display
    if (!m_robotState.lineSensorReadings.empty()) {
        ImGui::Text("Sensors: ");
        ImGui::SameLine();
        for (size_t i = 0; i < m_robotState.lineSensorReadings.size(); ++i) {
            bool on = m_robotState.lineSensorReadings[i];
            ImGui::SameLine();
            ImGui::TextColored(
                on ? ImVec4(0.2f, 0.8f, 0.2f, 1.0f) : ImVec4(0.5f, 0.5f, 0.5f, 1.0f),
                on ? "[#]" : "[ ]"
            );
        }
    }
}

void GuiApp::drawRotatedImage(ImDrawList* drawList, unsigned int textureId,
                               ImVec2 center, ImVec2 size, float angle)
{
    float cosA = std::cos(angle);
    float sinA = std::sin(angle);
    
    float halfW = size.x * 0.5f;
    float halfH = size.y * 0.5f;
    
    // Four corners relative to center (before rotation)
    // Note: In image space, Y increases downward, angle 0 = pointing right
    ImVec2 corners[4] = {
        {-halfW, -halfH},  // top-left
        { halfW, -halfH},  // top-right
        { halfW,  halfH},  // bottom-right
        {-halfW,  halfH},  // bottom-left
    };
    
    // Rotate and translate corners
    ImVec2 rotated[4];
    for (int i = 0; i < 4; ++i) {
        rotated[i].x = center.x + corners[i].x * cosA - corners[i].y * sinA;
        rotated[i].y = center.y + corners[i].x * sinA + corners[i].y * cosA;
    }
    
    // UV coordinates
    ImVec2 uvs[4] = {
        {0.0f, 0.0f},  // top-left
        {1.0f, 0.0f},  // top-right
        {1.0f, 1.0f},  // bottom-right
        {0.0f, 1.0f},  // bottom-left
    };
    
    drawList->AddImageQuad(
        (ImTextureID)(intptr_t)textureId,
        rotated[0], rotated[1], rotated[2], rotated[3],
        uvs[0], uvs[1], uvs[2], uvs[3],
        IM_COL32(255, 255, 255, 255)
    );
}

void GuiApp::drawRobotOnCanvas(ImDrawList* drawList, ImVec2 canvasPos, ImVec2 canvasSize)
{
    float scaleX = canvasSize.x / m_envWidth;
    float scaleY = canvasSize.y / m_envHeight;

    float robotX = canvasPos.x + m_robotState.x * scaleX;
    float robotY = canvasPos.y + m_robotState.y * scaleY;
    float angle = m_robotState.angle;

    ImVec2 center(robotX, robotY);

    // Select texture and size based on robot type
    RobotTexture* texture = nullptr;
    float imgWidth, imgHeight;
    
    if (m_selectedRobotType == 0) { // Drone
        texture = &m_droneTexture;
        imgWidth = droneConfig.imageWidth * scaleX;
        imgHeight = droneConfig.imageHeight * scaleY;
    } else { // Wheeled
        texture = &m_wheeledTexture;
        imgWidth = wheeledConfig.imageWidth * scaleX;
        imgHeight = wheeledConfig.imageHeight * scaleY;
    }

    // Draw robot image
    if (texture && texture->loaded && texture->textureId != 0) {
        drawRotatedImage(drawList, texture->textureId, center, 
                         ImVec2(imgWidth, imgHeight), angle);
    } else {
        // Fallback: draw simple shape
        float robotSize = 20.0f;
        drawList->AddCircleFilled(center, robotSize, IM_COL32(70, 130, 180, 220));
        drawList->AddCircle(center, robotSize, IM_COL32(30, 60, 90, 255), 0, 2.0f);
        
        // Direction indicator
        float arrowLen = robotSize * 1.2f;
        float arrowX = robotX + std::cos(angle) * arrowLen;
        float arrowY = robotY + std::sin(angle) * arrowLen;
        drawList->AddLine(center, ImVec2(arrowX, arrowY), IM_COL32(255, 100, 100, 255), 3.0f);
    }

    // Draw sensors for wheeled robot
    if (m_selectedRobotType == 1) {
        drawSensorsOnCanvas(drawList, canvasPos, canvasSize);
    }

    // Draw target marker for target reaching task
    if (m_selectedTask == 0) {
        float targetX = canvasPos.x + m_targetX * scaleX;
        float targetY = canvasPos.y + m_targetY * scaleY;

        drawList->AddCircle(ImVec2(targetX, targetY), 10.0f, IM_COL32(255, 50, 50, 255), 0, 2.0f);
        drawList->AddLine(ImVec2(targetX - 8, targetY), ImVec2(targetX + 8, targetY),
                          IM_COL32(255, 50, 50, 255), 2.0f);
        drawList->AddLine(ImVec2(targetX, targetY - 8), ImVec2(targetX, targetY + 8),
                          IM_COL32(255, 50, 50, 255), 2.0f);
    }
}

void GuiApp::drawSensorsOnCanvas(ImDrawList* drawList, ImVec2 canvasPos, ImVec2 canvasSize)
{
    if (m_robotState.lineSensorReadings.empty()) return;

    float scaleX = canvasSize.x / m_envWidth;
    float scaleY = canvasSize.y / m_envHeight;

    float robotX = m_robotState.x;
    float robotY = m_robotState.y;
    float angle = m_robotState.angle;

    float cosA = std::cos(angle);
    float sinA = std::sin(angle);

    // Get sensor positions from config
    float forwardOffset = wheeledConfig.getSensorForwardOffset();
    float lateralGap = wheeledConfig.getSensorLateralGap();
    int sensorCount = wheeledConfig.sensors.sensorCount;
    int halfCount = sensorCount / 2;

    for (size_t i = 0; i < m_robotState.lineSensorReadings.size(); ++i) {
        float offsetX = forwardOffset;
        float offsetY = (static_cast<float>(i) - halfCount) * lateralGap;

        float worldX = robotX + offsetX * cosA - offsetY * sinA;
        float worldY = robotY + offsetX * sinA + offsetY * cosA;

        float canvasX = canvasPos.x + worldX * scaleX;
        float canvasY = canvasPos.y + worldY * scaleY;

        bool on = m_robotState.lineSensorReadings[i];
        ImU32 fillColor = on ? IM_COL32(50, 255, 50, 255) : IM_COL32(200, 200, 200, 200);
        ImU32 borderColor = IM_COL32(0, 0, 0, 255);

        drawList->AddCircleFilled(ImVec2(canvasX, canvasY), 3.0f, fillColor);
        drawList->AddCircle(ImVec2(canvasX, canvasY), 3.5f, borderColor, 0, 1.5f);
    }
}

void GuiApp::renderPlots()
{
    ImGui::Text("Control Plots");
    ImGui::Separator();

    float plotHeight = ImGui::GetContentRegionAvail().y * 0.55f;

    if (ImPlot::BeginPlot("Error & Control", ImVec2(-1, plotHeight))) {
        ImPlot::SetupAxes("Time (s)", "Value");
        ImPlot::SetupAxisLimits(ImAxis_X1,
            m_plotData.time.empty() ? 0 : m_plotData.time.front(),
            m_plotData.time.empty() ? 10 : m_plotData.time.back() + 1,
            ImGuiCond_Always);

        if (!m_plotData.time.empty()) {
            std::vector<double> timeVec(m_plotData.time.begin(), m_plotData.time.end());
            std::vector<double> errorVec(m_plotData.error.begin(), m_plotData.error.end());
            std::vector<double> pVec(m_plotData.proportional.begin(), m_plotData.proportional.end());
            std::vector<double> iVec(m_plotData.integral.begin(), m_plotData.integral.end());
            std::vector<double> dVec(m_plotData.derivative.begin(), m_plotData.derivative.end());
            std::vector<double> outVec(m_plotData.controlOutput.begin(), m_plotData.controlOutput.end());

            int count = static_cast<int>(timeVec.size());

            {
                std::ofstream outputFile("log.txt", std::ios::app);
                if (count > 33)
                    outputFile << "plot size" << timeVec.size() << "  " << errorVec[20];
            }
            ImPlot::SetNextLineStyle(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), 2.0f);
            ImPlot::PlotLine("Error", timeVec.data(), errorVec.data(), count);

            ImPlot::SetNextLineStyle(ImVec4(0.4f, 0.8f, 0.4f, 1.0f), 1.5f);
            ImPlot::PlotLine("P", timeVec.data(), pVec.data(), count);

            ImPlot::SetNextLineStyle(ImVec4(0.4f, 0.4f, 0.8f, 1.0f), 1.5f);
            ImPlot::PlotLine("I", timeVec.data(), iVec.data(), count);

            ImPlot::SetNextLineStyle(ImVec4(0.8f, 0.4f, 0.8f, 1.0f), 1.5f);
            ImPlot::PlotLine("D", timeVec.data(), dVec.data(), count);

            ImPlot::SetNextLineStyle(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), 2.0f);
            ImPlot::PlotLine("Output", timeVec.data(), outVec.data(), count);
        }

        ImPlot::EndPlot();
    }
}

void GuiApp::renderControls()
{
    ImGui::Text("Simulation Controls");
    ImGui::Separator();

    bool isRunning = m_simStatus.isRunning && !m_simStatus.isPaused;

    if (isRunning) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.8f, 0.4f, 0.2f, 1.0f));
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.2f, 0.6f, 0.3f, 1.0f));
    }

    if (ImGui::Button(isRunning ? "Pause" : "Start", ImVec2(80, 30))) {
        if (m_simStatus.isRunning) {
            sendCommand(PauseCommand{});
        } else {
            sendCommand(StartCommand{});
        }
    }
    ImGui::PopStyleColor();

    ImGui::SameLine();

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.5f, 0.2f, 0.2f, 1.0f));
    if (ImGui::Button("Reset", ImVec2(80, 30))) {
        sendCommand(ResetCommand{});
        m_plotData.clear();
    }
    ImGui::PopStyleColor();

    ImGui::SameLine();
    ImGui::Spacing();
    ImGui::SameLine();

    ImVec4 statusColor = isRunning
        ? ImVec4(0.2f, 0.8f, 0.2f, 1.0f)
        : (m_simStatus.isPaused ? ImVec4(0.9f, 0.7f, 0.2f, 1.0f) : ImVec4(0.5f, 0.5f, 0.5f, 1.0f));
    const char* statusText = isRunning ? "Running" : (m_simStatus.isPaused ? "Paused" : "Stopped");
    ImGui::TextColored(statusColor, "[%s]", statusText);

    ImGui::Spacing();

    ImGui::Text("Task:");
    ImGui::SameLine();
    if (ImGui::RadioButton("Target Reaching", &m_selectedTask, 0)) {
        SetTaskCommand cmd;
        cmd.task = SetTaskCommand::TaskType::TargetReaching;
        sendCommand(cmd);
        m_plotData.clear();
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Line Following", &m_selectedTask, 1)) {
        SetTaskCommand cmd;
        cmd.task = SetTaskCommand::TaskType::LineFollowing;
        sendCommand(cmd);
        m_plotData.clear();
    }

    ImGui::Text("Robot:");
    ImGui::SameLine();
    if (ImGui::RadioButton("Drone", &m_selectedRobotType, 0)) {
        SetRobotTypeCommand cmd;
        cmd.type = SetRobotTypeCommand::RobotType::Drone;
        sendCommand(cmd);
        m_plotData.clear();
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Wheeled", &m_selectedRobotType, 1)) {
        SetRobotTypeCommand cmd;
        cmd.type = SetRobotTypeCommand::RobotType::WheeledRobot;
        sendCommand(cmd);
        m_plotData.clear();
    }

    ImGui::Text("Environment:");
    ImGui::SameLine();
    if (ImGui::RadioButton("Grid World", &m_selectedEnvType, 0)) {
        SetEnvironmentTypeCommand cmd;
        cmd.type = SetEnvironmentTypeCommand::EnvType::GridWorld;
        sendCommand(cmd);
        m_plotData.clear();
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Continuous Line", &m_selectedEnvType, 1)) {
        SetEnvironmentTypeCommand cmd;
        cmd.type = SetEnvironmentTypeCommand::EnvType::ContinuousLine;
        sendCommand(cmd);
        m_plotData.clear();
    }
}

void GuiApp::renderParameters()
{
    ImGui::Text("PID Parameters");
    ImGui::Separator();

    float inputWidth = 100.0f;
    ImGui::PushItemWidth(inputWidth);

    bool changed = false;

    ImGui::Text("dt:");
    ImGui::SameLine();
    changed |= ImGui::InputFloat("##dt", &m_dt, 0.001f, 0.01f, "%.4f");
    m_dt = std::clamp(m_dt, 0.001f, 0.1f);

    ImGui::SameLine();
    ImGui::Text("Kp:");
    ImGui::SameLine();
    changed |= ImGui::InputFloat("##kp", &m_kp, 0.1f, 1.0f, "%.2f");

    ImGui::Text("Ki:");
    ImGui::SameLine();
    changed |= ImGui::InputFloat("##ki", &m_ki, 0.01f, 0.1f, "%.3f");

    ImGui::SameLine();
    ImGui::Text("Kd:");
    ImGui::SameLine();
    changed |= ImGui::InputFloat("##kd", &m_kd, 0.01f, 0.1f, "%.3f");

    ImGui::PopItemWidth();

    ImGui::SameLine();
    if (ImGui::Button("Apply") || changed) {
        UpdateParamsCommand cmd;
        cmd.dt = m_dt;
        cmd.kp = m_kp;
        cmd.ki = m_ki;
        cmd.kd = m_kd;
        sendCommand(cmd);
    }

    ImGui::Spacing();
    ImGui::Text("Quick Adjust:");

    ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.7f);

    if (ImGui::SliderFloat("##kp_slider", &m_kp, 0.0f, 10.0f, "Kp: %.2f")) {
        m_paramsChanged = true;
    }
    if (ImGui::SliderFloat("##kd_slider", &m_kd, 0.0f, 2.0f, "Kd: %.3f")) {
        m_paramsChanged = true;
    }

    ImGui::PopItemWidth();

    if (m_paramsChanged && ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
        UpdateParamsCommand cmd;
        cmd.dt = m_dt;
        cmd.kp = m_kp;
        cmd.ki = m_ki;
        cmd.kd = m_kd;
        sendCommand(cmd);
        m_paramsChanged = false;
    }
}

void GuiApp::renderConsole()
{
    ImGui::Text("Console Log");
    ImGui::Separator();

    float consoleHeight = ImGui::GetContentRegionAvail().y - 5;

    ImGui::BeginChild("ConsoleScroll", ImVec2(0, consoleHeight), true);

    for (const auto& entry : m_console.entries) {
        ImVec4 color;
        const char* prefix;

        switch (entry.level) {
            case LogMessage::Level::Info:
                color = ImVec4(0.8f, 0.8f, 0.8f, 1.0f);
                prefix = "[INFO]";
                break;
            case LogMessage::Level::Warning:
                color = ImVec4(1.0f, 0.8f, 0.2f, 1.0f);
                prefix = "[WARN]";
                break;
            case LogMessage::Level::Error:
                color = ImVec4(1.0f, 0.3f, 0.3f, 1.0f);
                prefix = "[ERR]";
                break;
        }

        ImGui::TextColored(color, "[%.2f] %s %s",
            entry.timestamp, prefix, entry.message.c_str());
    }

    if (m_console.autoScroll && ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) {
        ImGui::SetScrollHereY(1.0f);
    }

    ImGui::EndChild();

    if (ImGui::BeginPopupContextItem("ConsoleContextMenu")) {
        if (ImGui::MenuItem("Clear")) {
            m_console.clear();
        }
        ImGui::MenuItem("Auto-scroll", nullptr, &m_console.autoScroll);
        ImGui::EndPopup();
    }
}

void GuiApp::sendCommand(const SimCommand& cmd)
{
    m_commandQueue.push(cmd);
}

void GuiApp::createEnvTexture()
{
    glGenTextures(1, &m_envTextureId);
    glBindTexture(GL_TEXTURE_2D, m_envTextureId);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, m_envWidth, m_envHeight, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, m_envPixels.data());

    glBindTexture(GL_TEXTURE_2D, 0);
    m_envTextureCreated = true;
}

void GuiApp::updateEnvTexture()
{
    if (!m_envTextureCreated || m_envTextureId == 0) {
        createEnvTexture();
        return;
    }

    glBindTexture(GL_TEXTURE_2D, m_envTextureId);

    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, m_envWidth, m_envHeight,
                    GL_RGBA, GL_UNSIGNED_BYTE, m_envPixels.data());

    glBindTexture(GL_TEXTURE_2D, 0);
}