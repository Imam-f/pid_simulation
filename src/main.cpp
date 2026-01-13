#include "immapp/immapp.h"
#include "SimEvent.h"
#include "Simulation.h"
#include "GuiApp.h"

#include <thread>
#include <memory>
#include <iostream>
#include <fstream>

int main(int argc, char* argv[])
{
    (void)argc;
    (void)argv;

#ifdef ASSETS_LOCATION
    HelloImGui::SetAssetsFolder(ASSETS_LOCATION);
#endif

    // Create shared event queues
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
    // Image: wheel.png (expected 100x100 pixels, robot facing up in image)
    guiApp->wheeledConfig.imageWidth = 100.0f;
    guiApp->wheeledConfig.imageHeight = 100.0f;
    guiApp->wheeledConfig.wheelBase = 40.0f;
    guiApp->wheeledConfig.baseSpeed = 80.0f;
    
    // Sensor configuration (normalized positions)
    // forwardOffset: 0.45 means sensors are at 45% of half-height from center (front)
    // lateralGap: 0.12 means each sensor is spaced 12% of half-width apart
    guiApp->wheeledConfig.sensors.forwardOffset = 0.7f;
    guiApp->wheeledConfig.sensors.lateralGap = 0.18f;
    guiApp->wheeledConfig.sensors.sensorCount = 5;
    
    // Wheel positions (normalized, relative to center)
    guiApp->wheeledConfig.leftWheel = {-0.4f, 0.0f};
    guiApp->wheeledConfig.rightWheel = {0.4f, 0.0f};
    
    // Configure drone
    // Image: drone.png (expected 100x100 pixels)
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
    runnerParams.appWindowParams.windowGeometry.size = {1400, 900};

    runnerParams.callbacks.ShowGui = [&guiApp]() {
        guiApp->processStateEvents();
        guiApp->gui();
    };

    runnerParams.callbacks.BeforeExit = [&simulation]() {
        simulation.stop();
    };

    // Configure addons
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
