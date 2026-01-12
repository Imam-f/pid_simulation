cmake_minimum_required(VERSION 3.12)
project(imgui_robot_simulator)
set(CMAKE_CXX_STANDARD 17)



set(HELLOIMGUI_DOWNLOAD_FREETYPE_IF_NEEDED ON)


if(ENABLE_WARNINGS)
    if(MSVC)
        add_compile_options(/W4)
    else()
        add_compile_options(-Wall -Wextra -Wpedantic)
    endif()
endif()


# include(FetchContent)
# FetchContent_Declare(
#   asio
#   GIT_REPOSITORY https://github.com/chriskohlhoff/asio.git
#   GIT_TAG        asio-1-36-0  # or latest tag
# )
# FetchContent_MakeAvailable(asio)


# Add imgui_bundle
# =================
# 1/  Option 1: if you added imgui_bundle in a subfolder, you can add it to your project with:
if(IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/external/imgui_bundle)
    add_subdirectory(external/imgui_bundle)
endif()

## 2/  Option 2: simply fetch imgui_bundle during the build
if (NOT TARGET imgui_bundle)
    message(STATUS "Fetching imgui_bundle...")
    include(FetchContent)
    Set(FETCHCONTENT_QUIET FALSE)
    FetchContent_Declare(imgui_bundle GIT_REPOSITORY https://github.com/pthom/imgui_bundle.git GIT_TAG main)
    FetchContent_MakeAvailable(imgui_bundle)

    # Uncomment the next line if you which to also automatically fetch and compile OpenCV for immvision support
    # set(IMMVISION_FETCH_OPENCV ON)
endif()


# -----------------------------------------------------------------------------
# stb_image (header-only library for image loading)
# -----------------------------------------------------------------------------
FetchContent_Declare(
    stb
    GIT_REPOSITORY https://github.com/nothings/stb.git
    GIT_TAG master
)
FetchContent_MakeAvailable(stb)


# Build your app
# ==============
# imgui_bundle_add_app is a helper function, similar to cmake's "add_executable"
# Usage:
# imgui_bundle_add_app(app_name file1.cpp file2.cpp ...)
#
# Features:
# * It will automatically link the target to the required libraries (hello_imgui, OpenGl, glad, etc)
# * It will embed the assets (for desktop, mobile, and emscripten apps)
# * It will perform additional customization (app icon and name on mobile platforms, etc)
#
# Now you can build your app with
#     mkdir build && cd build && cmake .. && cmake --build .

set(SOURCES
    src/main.cpp
    src/Simulation.cpp
    src/Robot.cpp
    src/Environment.cpp
    src/GuiApp.cpp
)

set(HEADERS
    src/SimEvent.h
    src/Simulation.h
    src/Robot.h
    src/RobotConfig.h
    src/Environment.h
    src/GuiApp.h
)



# By default, we install in a portable way (i.e. assets and executable are in the same folder)
option(EXAMPLE_INTEGRATION_PORTABLE_INSTALL "Install in a portable way" ON)


if (EXAMPLE_INTEGRATION_PORTABLE_INSTALL)
    # portable installation is the easiest way to install the app
    # imgui_bundle_add_app(imgui_bundle_example_integration hello_world.cpp)
    imgui_bundle_add_app(imgui_robot_simulator 
        ${SOURCES}
        ${HEADERS}
    )
    # install(TARGETS imgui_robot_simulator DESTINATION ${CMAKE_INSTALL_BINDIR})
    # set(assets_install_dir ${CMAKE_INSTALL_DATADIR}/imgui_robot_simulator)
    # if (NOT IS_ABSOLUTE ${assets_install_dir})
    #     set(assets_install_dir ${CMAKE_INSTALL_PREFIX}/${assets_install_dir})
    # endif()
    # install(DIRECTORY assets DESTINATION ${assets_install_dir})
    # target_compile_definitions(imgui_robot_simulator PRIVATE ASSETS_LOCATION="${assets_install_dir}/assets")
else()
    # Disable HelloImGui default install behavior
    set(HELLOIMGUI_ADD_APP_WITH_INSTALL OFF CACHE BOOL "" FORCE)

    imgui_bundle_add_app(imgui_robot_simulator 
        ${SOURCES}
        ${HEADERS}
    )

    # If not portable, we have to
    # - install the app manually
    # - install the assets manually
    # - pass the assets location to the app, and set this assets location in main() via the compile definition ASSETS_LOCATION:
    #     #ifdef ASSETS_LOCATION \n HelloImGui::SetAssetsFolder(ASSETS_LOCATION); \n #endif
    if (NOT EXAMPLE_INTEGRATION_PORTABLE_INSTALL)
        include(GNUInstallDirs)
        install(TARGETS imgui_robot_simulator DESTINATION ${CMAKE_INSTALL_BINDIR})
        set(assets_install_dir ${CMAKE_INSTALL_DATADIR}/imgui_robot_simulator)
        if (NOT IS_ABSOLUTE ${assets_install_dir})
            set(assets_install_dir ${CMAKE_INSTALL_PREFIX}/${assets_install_dir})
        endif()
        install(DIRECTORY assets DESTINATION ${assets_install_dir})
        target_compile_definitions(imgui_robot_simulator PRIVATE ASSETS_LOCATION="${assets_install_dir}/assets")
    endif()

endif()


target_include_directories(imgui_robot_simulator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${stb_SOURCE_DIR}
)

# target_include_directories(imgui_robot_simulator PRIVATE ${asio_SOURCE_DIR}/asio/include)

# =============================================================================
# Print Configuration Summary
# =============================================================================
message(STATUS "")
message(STATUS "========================================")
message(STATUS "  imgui_robot_simulator Configuration")
message(STATUS "========================================")
message(STATUS "  C++ Standard:     ${CMAKE_CXX_STANDARD}")
message(STATUS "  Build Type:       ${CMAKE_BUILD_TYPE}")
message(STATUS "  Portable Install: ${EXAMPLE_INTEGRATION_PORTABLE_INSTALL}")
message(STATUS "  Warnings:         ${ENABLE_WARNINGS}")
message(STATUS "========================================")
message(STATUS "")