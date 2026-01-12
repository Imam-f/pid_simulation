#include <stdlib.h>
#include <vector>
#include <thread>

#include "utils/stb_image.h"







// Part of ImGui Bundle - MIT License - Copyright (c) 2022-2024 Pascal Thomet - https://github.com/pthom/imgui_bundle
#include "immapp/immapp.h"
#ifdef IMGUI_BUNDLE_WITH_IMPLOT
#include "implot/implot.h"
#endif
#include "imgui_md_wrapper.h"

#include <cmath>


#include "asio.hpp"





struct Config {
    // Configuration parameters
    int dt;
    char environment_bitmap[20];
};

struct SensorPosition {
    ImVec2 ir[5];
};

const int DerivativeOrder = 2;
struct RobotState {
    // Robot state parameters
    ImVec2 position;
    ImVec2 velocity;
    float orientation;
    float angular_velocity;
    SensorPosition sensors;

    void drawRobot() {
    
    };
    void readEnvironment() {
    
    };
};

struct SensorReadings {
    float ir[5];
};








class EventHandler {
public:
    EventHandler() {}
    ~EventHandler() {}
};

class Environment {
public:
    Environment(const char* bitmap_path, EventHandler& event_handler) {}
    ~Environment() {}
};

class SIM {
public:
    SIM(Config& config, EventHandler& event_handler, Environment& env, RobotState& robot_state) {}
    
    ~SIM() {}
    
    void Start() {
    }

    void Stop() {
    }
};










void DemoImplot() {
    static std::vector<double> x, y1, y2;
    if (x.empty()) {
        double pi = 3.1415;
        for (int i = 0; i < 1000; ++i) {
            double x_ = pi * 4. * (double)i / 1000.;
            x.push_back(x_);
            y1.push_back(cos(x_));
            y2.push_back(sin(x_));
        }
    }

    ImGuiMd::Render("# This is the plot of _cosinus_ and *sinus*");
#ifdef IMGUI_BUNDLE_WITH_IMPLOT
    if (ImPlot::BeginPlot("Plot")) {
        ImPlot::PlotLine("y1", x.data(), y1.data(), (int)x.size());
        ImPlot::PlotLine("y2", x.data(), y2.data(), (int)x.size());
        ImPlot::EndPlot();
    }
#endif
}

void gui_render() {
    ImGuiMd::Render("# Robot Simulation");
    ImGuiMd::RenderUnindented(R"(
            # Dear ImGui Bundle
            [Dear ImGui Bundle](https://github.com/pthom/imgui_bundle) is a bundle for [Dear ImGui](https://github.com/ocornut/imgui.git), including various useful libraries from its ecosystem.
            It enables to easily create ImGui applications in C++, as well as in Python.

            This is an example of markdown widget, with an included image:

            ![world](images/world.png)

            ---
            And below is a graph created with ImPlot:
        )");

    DemoImplot();

    ImGui::Separator();
    ImGuiMd::RenderUnindented("*Note: the icon of this application is defined by `assets/app_settings/icon.png`*");
}

class GUI {
public:
    HelloImGui::SimpleRunnerParams runnnerParams;
    ImmApp::AddOnsParams addOnsParams;
    std::thread gui_thread;
    void (*gui_func)();

    GUI(void (*gui_func)()): gui_func(gui_func) {
        #ifdef ASSETS_LOCATION
        HelloImGui::SetAssetsFolder(ASSETS_LOCATION);
        #endif

        runnnerParams.guiFunction = gui_func;
        runnnerParams.windowSize = {600, 800};

        addOnsParams.withMarkdown = true;
        addOnsParams.withImplot = true;
    }

    ~GUI() {}
    
    void Start() {
        // Start GUI thread
        gui_thread = std::thread([this]() {
            ImmApp::Run(runnnerParams, addOnsParams);
        });
    }

    void Stop() {
        // Stop GUI thread
        if (gui_thread.joinable()) {
            gui_thread.join();
        }
    }
};






int main() {
    // Initialization
    Config config{ 16, "environment.bmp" };
    EventHandler event_handler;
    
    Environment env(config.environment_bitmap, event_handler);
    RobotState robot_state{ {0.0f, 0.0f}, {0.0f, 0.0f}, 0.0f, 0.0f };
    SIM sim_instance(config, event_handler, env, robot_state);
    
    GUI gui_instance(gui_render);


    // Start thread
    // simulation
    gui_instance.Start();
    sim_instance.Start();
    
    

    // Save configs

    // Cleanups
    gui_instance.Stop();

    return 0;
}



//////////////////////////////////////////

/*

make oop
    abstraction
    encapsulation
    inheritance
    polymorphism
make event driven
    or threading
    add sync
profile

make intro
add flowchart
add dfd/uml


-> make robot
    -> svg
    -> standarize robot size
    -> standarize sensor position
    -> export to png
-> write global state
-> write global config
-> write communication primitives
-> make gui
    -> make in threads
    -> canvas
    -> plot
    -> controls
-> make simulator
    -> make in threads

-> simulation event
    start
    stop
    pause
    reset
    tick    
-> gui event
    button press
        start
        stop
        pause
        reset
    input change
        reset

tech stack
    c++
    custom event
    imgui bundle
    cmake
    linux/windows
    git
    mermaidjs [docs]
    word [docs]

main
    state
        config
        simulator
            robot
                robot size
                wheel size
                sensor position
            environment
                robot position
                robot orientation
                robot velocity
                robot control variables
                env size
        gui
            window size
            fps
            canvas size
            plot size
            plot data
            buttons
                start
                pause
                reset
            input
                robot type
                    drone -> high priority
                    wheeled
                robot position
                robot orientation
                robot velocity
                control
                    pid -> high priority
                        kp
                        ki
                        kd
                    dead reckoning
                    dt
                task
                    line following
                    target reaching -> high priority
    init simulator
        robot
            2 wheels
                5 ir sensors
            drone
        environment
            grid world
            continuous world
        task
            line following
            target reaching
        controller
            pid
            dead reckoning
    init gui

    simulator event register
    gui event register

    start event loop
        on tick:
            simulator update
                get current state
                compute new state
                set new state
                send state to gui
            gui update
                get current state
                render gui

*/