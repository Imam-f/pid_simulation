// main.cpp
#include "imgui.h"
#include "implot.h"
#include "imgui_bundle/imgui_bundle.h"
#include "imgui_bundle/hello_imgui.h"
#include <vector>
#include <string>
#include <cmath>
#include <thread>
#include <mutex>
#include <atomic>
#include <memory>
#include <chrono>

struct PIDParams {
    float kp = 1.0f;
    float ki = 0.1f;
    float kd = 0.01f;
};

class Robot {
public:
    struct State {
        float x = 200.0f;
        float y = 200.0f;
        float angle = 0.0f;
        float leftSpeed = 0.0f;
        float rightSpeed = 0.0f;
    };
    
    struct Sensors {
        static constexpr int COUNT = 5;
        float values[COUNT] = {0};
    };
    
    Robot() = default;
    
    void Reset(float x, float y, float angle) {
        state_.x = x;
        state_.y = y;
        state_.angle = angle;
        state_.leftSpeed = 0.0f;
        state_.rightSpeed = 0.0f;
    }
    
    void SetWheelSpeeds(float left, float right) {
        state_.leftSpeed = left;
        state_.rightSpeed = right;
    }
    
    void Update(float dt) {
        float v = (state_.leftSpeed + state_.rightSpeed) * 0.5f;
        float omega = (state_.rightSpeed - state_.leftSpeed) / wheelBase_;
        
        state_.angle += omega * dt;
        state_.x += v * cosf(state_.angle) * dt;
        state_.y += v * sinf(state_.angle) * dt;
        
        while (state_.angle > M_PI) state_.angle -= 2 * M_PI;
        while (state_.angle < -M_PI) state_.angle += 2 * M_PI;
    }
    
    void UpdateSensors(const std::function<float(float, float)>& getLineDistance) {
        for (int i = 0; i < Sensors::COUNT; i++) {
            float offset = (i - (Sensors::COUNT - 1) / 2.0f) * sensorSpacing_;
            float sx = state_.x + cosf(state_.angle) * sensorOffset_ - sinf(state_.angle) * offset;
            float sy = state_.y + sinf(state_.angle) * sensorOffset_ + cosf(state_.angle) * offset;
            sensors_.values[i] = getLineDistance(sx, sy);
        }
    }
    
    const State& GetState() const { return state_; }
    const Sensors& GetSensors() const { return sensors_; }
    float GetSize() const { return size_; }

private:
    State state_;
    Sensors sensors_;
    float size_ = 30.0f;
    float wheelBase_ = 20.0f;
    float sensorOffset_ = 20.0f;
    float sensorSpacing_ = 8.0f;
};

class Simulation {
public:
    Simulation() {
        ResetRobot();
    }
    
    ~Simulation() {
        Stop();
    }
    
    void Start() {
        if (running_.load()) return;
        running_.store(true);
        simThread_ = std::thread(&Simulation::SimLoop, this);
    }
    
    void Stop() {
        running_.store(false);
        if (simThread_.joinable()) {
            simThread_.join();
        }
    }
    
    void ResetRobot() {
        std::lock_guard<std::mutex> lock(mutex_);
        float startX = trackCenterX_ + trackRadiusX_;
        float startY = trackCenterY_;
        robot_.Reset(startX, startY, -M_PI / 2);
        integral_ = 0.0f;
        lastError_ = 0.0f;
        currentError_ = 0.0f;
    }
    
    void SetPID(const PIDParams& pid) {
        std::lock_guard<std::mutex> lock(mutex_);
        pid_ = pid;
    }
    
    void SetBaseSpeed(float speed) {
        std::lock_guard<std::mutex> lock(mutex_);
        baseSpeed_ = speed;
    }
    
    Robot::State GetRobotState() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return robot_.GetState();
    }
    
    Robot::Sensors GetRobotSensors() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return robot_.GetSensors();
    }
    
    float GetCurrentError() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return currentError_;
    }
    
    float GetRobotSize() const { return robot_.GetSize(); }
    bool IsRunning() const { return running_.load(); }
    
    float GetTrackCenterX() const { return trackCenterX_; }
    float GetTrackCenterY() const { return trackCenterY_; }
    float GetTrackRadiusX() const { return trackRadiusX_; }
    float GetTrackRadiusY() const { return trackRadiusY_; }

private:
    void SimLoop() {
        auto lastTime = std::chrono::high_resolution_clock::now();
        
        while (running_.load()) {
            auto now = std::chrono::high_resolution_clock::now();
            float dt = std::chrono::duration<float>(now - lastTime).count();
            lastTime = now;
            
            Update(dt);
            
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    
    float GetDistanceToLine(float x, float y) const {
        float dx = (x - trackCenterX_) / trackRadiusX_;
        float dy = (y - trackCenterY_) / trackRadiusY_;
        float dist = sqrtf(dx * dx + dy * dy);
        return fabsf(dist - 1.0f) * (trackRadiusX_ + trackRadiusY_) * 0.5f;
    }
    
    void Update(float dt) {
        std::lock_guard<std::mutex> lock(mutex_);
        
        robot_.UpdateSensors([this](float x, float y) {
            return GetDistanceToLine(x, y);
        });
        
        const auto& sensors = robot_.GetSensors();
        float error = 0.0f;
        float totalWeight = 0.0f;
        for (int i = 0; i < Robot::Sensors::COUNT; i++) {
            float weight = 1.0f / (1.0f + sensors.values[i]);
            float position = (i - (Robot::Sensors::COUNT - 1) / 2.0f);
            error += position * weight;
            totalWeight += weight;
        }
        if (totalWeight > 0) error /= totalWeight;
        
        currentError_ = error;
        
        integral_ += error * dt;
        float derivative = (error - lastError_) / dt;
        lastError_ = error;
        
        float correction = pid_.kp * error + pid_.ki * integral_ + pid_.kd * derivative;
        
        float leftSpeed = baseSpeed_ - correction;
        float rightSpeed = baseSpeed_ + correction;
        robot_.SetWheelSpeeds(leftSpeed, rightSpeed);
        
        robot_.Update(dt);
    }
    
    Robot robot_;
    PIDParams pid_;
    
    float trackCenterX_ = 250.0f;
    float trackCenterY_ = 200.0f;
    float trackRadiusX_ = 150.0f;
    float trackRadiusY_ = 120.0f;
    
    float baseSpeed_ = 50.0f;
    float integral_ = 0.0f;
    float lastError_ = 0.0f;
    float currentError_ = 0.0f;
    
    mutable std::mutex mutex_;
    std::atomic<bool> running_{false};
    std::thread simThread_;
};

class LineFollowerApp {
public:
    LineFollowerApp() {
        AddLog("Application started");
        AddLog("Line Follower Robot Simulator");
    }
    
    ~LineFollowerApp() {
        Stop();
    }
    
    void Start() {
        if (appThread_.joinable()) return;
        shouldStop_.store(false);
        appThread_ = std::thread(&LineFollowerApp::Run, this);
    }
    
    void Stop() {
        simulation_.Stop();
        shouldStop_.store(true);
        if (appThread_.joinable()) {
            appThread_.join();
        }
    }
    
    void Wait() {
        if (appThread_.joinable()) {
            appThread_.join();
        }
    }
    
    void AddLog(const std::string& msg) {
        std::lock_guard<std::mutex> lock(logMutex_);
        logs_.push_back(msg);
    }

private:
    struct PlotData {
        std::vector<float> errorHistory;
        std::vector<float> timeHistory;
        float time = 0.0f;
        
        void Push(float t, float error) {
            timeHistory.push_back(t);
            errorHistory.push_back(error);
            if (timeHistory.size() > 500) {
                timeHistory.erase(timeHistory.begin());
                errorHistory.erase(errorHistory.begin());
            }
        }
        
        void Clear() {
            timeHistory.clear();
            errorHistory.clear();
            time = 0.0f;
        }
    };

    void Run() {
        HelloImGui::RunnerParams params;
        params.appWindowParams.windowTitle = "Line Follower Robot Simulator";
        params.appWindowParams.windowGeometry.size = {1280, 720};
        params.callbacks.ShowGui = [this]() { Gui(); };
        params.imGuiWindowParams.defaultImGuiWindowType = 
            HelloImGui::DefaultImGuiWindowType::ProvideFullScreenDockSpace;
        params.imGuiWindowParams.enableViewport = true;
        
        HelloImGui::Run(params);
    }
    
    void Gui() {
        if (shouldStop_.load()) {
            HelloImGui::GetRunnerParams()->appShallExit = true;
            return;
        }
        
        DrawSimulationWindow();
        DrawControlWindow();
        DrawPlotWindow();
        DrawLogWindow();
    }
    
    void DrawSimulationWindow() {
        ImGui::Begin("Simulation View");
        
        ImVec2 canvasSize = ImGui::GetContentRegionAvail();
        ImVec2 canvasPos = ImGui::GetCursorScreenPos();
        ImDrawList* drawList = ImGui::GetWindowDrawList();
        
        drawList->AddRectFilled(canvasPos, 
            ImVec2(canvasPos.x + canvasSize.x, canvasPos.y + canvasSize.y), 
            IM_COL32(240, 240, 240, 255));
        
        DrawTrack(drawList, canvasPos);
        DrawRobot(drawList, canvasPos);
        
        ImGui::Dummy(canvasSize);
        ImGui::End();
    }
    
    void DrawControlWindow() {
        ImGui::Begin("Controls");
        
        bool isRunning = simulation_.IsRunning();
        
        if (ImGui::Button(isRunning ? "Stop" : "Start")) {
            if (isRunning) {
                simulation_.Stop();
                AddLog("Simulation stopped");
            } else {
                simulation_.Start();
                AddLog("Simulation started");
            }
        }
        
        ImGui::SameLine();
        if (ImGui::Button("Reset")) {
            simulation_.ResetRobot();
            plotData_.Clear();
            AddLog("Robot reset");
        }
        
        ImGui::Separator();
        ImGui::Text("PID Parameters");
        
        if (ImGui::SliderFloat("Kp", &pid_.kp, 0, 10)) {
            simulation_.SetPID(pid_);
        }
        if (ImGui::SliderFloat("Ki", &pid_.ki, 0, 1)) {
            simulation_.SetPID(pid_);
        }
        if (ImGui::SliderFloat("Kd", &pid_.kd, 0, 1)) {
            simulation_.SetPID(pid_);
        }
        if (ImGui::SliderFloat("Base Speed", &baseSpeed_, 0, 100)) {
            simulation_.SetBaseSpeed(baseSpeed_);
        }
        
        ImGui::Separator();
        ImGui::Text("Robot State");
        auto state = simulation_.GetRobotState();
        ImGui::Text("Position: (%.1f, %.1f)", state.x, state.y);
        ImGui::Text("Angle: %.2f rad", state.angle);
        ImGui::Text("Wheels: L=%.1f R=%.1f", state.leftSpeed, state.rightSpeed);
        
        ImGui::Separator();
        ImGui::Text("Sensors");
        auto sensors = simulation_.GetRobotSensors();
        for (int i = 0; i < Robot::Sensors::COUNT; i++) {
            ImGui::Text("S%d: %.2f", i, sensors.values[i]);
            ImGui::SameLine();
        }
        ImGui::NewLine();
        
        ImGui::End();
    }
    
    void DrawPlotWindow() {
        ImGui::Begin("Plots");
        
        if (simulation_.IsRunning()) {
            plotData_.time += ImGui::GetIO().DeltaTime;
            plotData_.Push(plotData_.time, simulation_.GetCurrentError());
        }
        
        if (ImPlot::BeginPlot("Error over Time", ImVec2(-1, 200))) {
            ImPlot::SetupAxes("Time (s)", "Error");
            if (!plotData_.timeHistory.empty()) {
                ImPlot::PlotLine("Error", plotData_.timeHistory.data(), 
                                plotData_.errorHistory.data(),
                                (int)plotData_.timeHistory.size());
            }
            ImPlot::EndPlot();
        }
        
        ImGui::End();
    }
    
    void DrawLogWindow() {
        ImGui::Begin("Log");
        
        if (ImGui::Button("Clear")) {
            std::lock_guard<std::mutex> lock(logMutex_);
            logs_.clear();
        }
        ImGui::SameLine();
        ImGui::Checkbox("Auto-scroll", &autoScroll_);
        
        ImGui::Separator();
        
        ImGui::BeginChild("LogScroll", ImVec2(0, 0), false, 
                         ImGuiWindowFlags_HorizontalScrollbar);
        {
            std::lock_guard<std::mutex> lock(logMutex_);
            for (const auto& log : logs_) {
                ImGui::TextUnformatted(log.c_str());
            }
        }
        if (autoScroll_ && ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) {
            ImGui::SetScrollHereY(1.0f);
        }
        ImGui::EndChild();
        
        ImGui::End();
    }
    
    void DrawRobot(ImDrawList* drawList, ImVec2 origin) {
        auto state = simulation_.GetRobotState();
        float size = simulation_.GetRobotSize();
        
        float x = origin.x + state.x;
        float y = origin.y + state.y;
        float angle = state.angle;
        
        ImVec2 corners[4];
        float cos_a = cosf(angle);
        float sin_a = sinf(angle);
        float hw = size * 0.5f;
        float hh = size * 0.7f;
        
        corners[0] = ImVec2(x + cos_a * hw - sin_a * hh, y + sin_a * hw + cos_a * hh);
        corners[1] = ImVec2(x - cos_a * hw - sin_a * hh, y - sin_a * hw + cos_a * hh);
        corners[2] = ImVec2(x - cos_a * hw + sin_a * hh, y - sin_a * hw - cos_a * hh);
        corners[3] = ImVec2(x + cos_a * hw + sin_a * hh, y + sin_a * hw - cos_a * hh);
        
        drawList->AddQuadFilled(corners[0], corners[1], corners[2], corners[3], 
                               IM_COL32(100, 150, 200, 255));
        drawList->AddQuad(corners[0], corners[1], corners[2], corners[3], 
                         IM_COL32(50, 80, 120, 255), 2.0f);
        
        ImVec2 front = ImVec2(x + cos_a * hh * 1.2f, y + sin_a * hh * 1.2f);
        drawList->AddTriangleFilled(
            front,
            ImVec2(x + cos_a * hh * 0.6f + sin_a * hw * 0.5f, y + sin_a * hh * 0.6f - cos_a * hw * 0.5f),
            ImVec2(x + cos_a * hh * 0.6f - sin_a * hw * 0.5f, y + sin_a * hh * 0.6f + cos_a * hw * 0.5f),
            IM_COL32(200, 100, 100, 255));
        
        for (int i = 0; i < 4; i++) {
            drawList->AddCircleFilled(corners[i], 6, IM_COL32(50, 50, 50, 255));
        }
        
        auto sensors = simulation_.GetRobotSensors();
        for (int i = 0; i < Robot::Sensors::COUNT; i++) {
            float offset = (i - (Robot::Sensors::COUNT - 1) / 2.0f) * 8.0f;
            float sx = x + cos_a * 20.0f - sin_a * offset;
            float sy = y + sin_a * 20.0f + cos_a * offset;
            float intensity = 1.0f / (1.0f + sensors.values[i]);
            ImU32 color = IM_COL32(0, (int)(255 * intensity), 0, 255);
            drawList->AddCircleFilled(ImVec2(sx, sy), 3, color);
        }
    }
    
    void DrawTrack(ImDrawList* drawList, ImVec2 origin) {
        float cx = origin.x + simulation_.GetTrackCenterX();
        float cy = origin.y + simulation_.GetTrackCenterY();
        float rx = simulation_.GetTrackRadiusX();
        float ry = simulation_.GetTrackRadiusY();
        
        const int segments = 64;
        for (int i = 0; i < segments; i++) {
            float a1 = (float)i / segments * 2 * M_PI;
            float a2 = (float)(i + 1) / segments * 2 * M_PI;
            ImVec2 p1 = ImVec2(cx + cosf(a1) * rx, cy + sinf(a1) * ry);
            ImVec2 p2 = ImVec2(cx + cosf(a2) * rx, cy + sinf(a2) * ry);
            drawList->AddLine(p1, p2, IM_COL32(30, 30, 30, 255), 20.0f);
        }
    }
    
    Simulation simulation_;
    PIDParams pid_;
    float baseSpeed_ = 50.0f;
    
    PlotData plotData_;
    
    std::vector<std::string> logs_;
    std::mutex logMutex_;
    bool autoScroll_ = true;
    
    std::atomic<bool> shouldStop_{false};
    std::thread appThread_;
};

int main() {
    auto app = std::make_unique<LineFollowerApp>();
    
    app->Start();
    app->Wait();
    
    return 0;
}