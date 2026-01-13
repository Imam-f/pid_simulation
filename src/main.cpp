#include "immapp/immapp.h"
#include "SimEvent.h"
#include "Simulation.h"
#include "GuiApp.h"

#include <thread>
#include <memory>
#include <iostream>
#include <fstream>

int main(int argc, char* argv[]) {
    (void)argc;
    (void)argv;

#ifdef ASSETS_LOCATION
    HelloImGui::SetAssetsFolder(ASSETS_LOCATION);
#endif

    // Create event queues
    EventQueue<SimCommand> commandQueue;
    EventQueue<SimStateEvent> stateQueue;
    {
        std::ofstream outputFile("log.txt");
        outputFile << "here";
    }
    // Create simulation instance
    Simulation simulation(commandQueue, stateQueue);

    // Create GUI application with robot configurations
    auto guiApp = std::make_shared<GuiApp>(commandQueue, stateQueue);

    // Configure wheeled robot
    guiApp->wheeledConfig.imageWidth = 100.0f;
    guiApp->wheeledConfig.imageHeight = 100.0f;
    guiApp->wheeledConfig.wheelBase = 40.0f;
    guiApp->wheeledConfig.baseSpeed = 80.0f;

    // Sensor configuration
    guiApp->wheeledConfig.sensors.forwardOffset = 0.7f;
    guiApp->wheeledConfig.sensors.lateralGap = 0.18f;
    guiApp->wheeledConfig.sensors.sensorCount = 5;

    // Wheel positions (normalized, relative to center)
    guiApp->wheeledConfig.leftWheel = { -0.4f, 0.0f };
    guiApp->wheeledConfig.rightWheel = { 0.4f, 0.0f };

    // Configure drone
    guiApp->droneConfig.imageWidth = 100.0f;
    guiApp->droneConfig.imageHeight = 100.0f;
    guiApp->droneConfig.maxSpeed = 150.0f;
    guiApp->droneConfig.maxAcceleration = 80.0f;

    // Start simulation thread
    std::thread simThread([&simulation]() {
        try {
            simulation.run();
        } catch (const std::exception& e) {
            std::cerr << "Simulation thread error: " << e.what() << std::endl;
        }
        });

    // Configure HelloImGui runner
    HelloImGui::RunnerParams runnerParams;
    runnerParams.appWindowParams.windowTitle = "Robot Simulation - PID Control";
    runnerParams.appWindowParams.windowGeometry.size = { 1400, 900 };

    runnerParams.callbacks.ShowGui = [&guiApp]() {
        guiApp->processStateEvents();
        guiApp->gui();
        };

    runnerParams.callbacks.BeforeExit = [&simulation]() {
        simulation.stop();
        };

    ImmApp::AddOnsParams addOnsParams;
    addOnsParams.withImplot = true;

    // Run GUI (blocks until window closed)
    ImmApp::Run(runnerParams, addOnsParams);

    // Cleanup
    simulation.stop();
    if (simThread.joinable()) {
        simThread.join();
    }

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