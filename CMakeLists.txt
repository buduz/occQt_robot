cmake_minimum_required(VERSION 3.16)
project(occQt_robot LANGUAGES CXX)

include(CTest)
option(OCCQT_BUILD_APP "Build the desktop application and OCCT integration tests" ON)
option(OCCQT_GUI_TESTS "Run the GUI smoke test (requires a display with OpenGL)" OFF)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(MSVC)
    add_compile_options(/utf-8)
    add_compile_definitions(NOMINMAX _USE_MATH_DEFINES)
endif()

find_package(Qt5 5.9 REQUIRED COMPONENTS Core Gui)

# Each of these libraries can be tested without a display, OCCT or a robot.
add_library(kinematics STATIC src/robot/kinematics.cpp)
target_include_directories(kinematics PUBLIC src/robot)
target_include_directories(kinematics SYSTEM PUBLIC eigen-3.4.0)

add_library(planning STATIC src/planning/rrt_planner.cpp)
target_include_directories(planning PUBLIC src/planning)
target_link_libraries(planning PUBLIC Qt5::Gui)

add_library(welding STATIC src/welding/step_workpiece.cpp)
target_include_directories(welding PUBLIC src/welding)
target_link_libraries(welding PUBLIC Qt5::Core)

add_library(network STATIC src/network/point_protocol.cpp)
target_include_directories(network PUBLIC src/network)
target_link_libraries(network PUBLIC Qt5::Gui)

if(BUILD_TESTING)
    foreach(module IN ITEMS kinematics planning welding network)
        add_executable(${module}_test tests/${module}_test.cpp)
        target_link_libraries(${module}_test PRIVATE ${module})
        add_test(NAME ${module} COMMAND ${module}_test "${PROJECT_SOURCE_DIR}")
    endforeach()
endif()

if(NOT OCCQT_BUILD_APP)
    return()
endif()

find_package(Qt5 5.9 REQUIRED COMPONENTS Widgets Network)
set(CASROOT "$ENV{CASROOT}" CACHE PATH "OpenCASCADE SDK root")
find_path(OCCT_INCLUDE_DIR Standard_Version.hxx HINTS "${CASROOT}" PATH_SUFFIXES inc include/opencascade opencascade)
find_path(OCCT_LIB_DIR NAMES TKernel.lib libTKernel.so libTKernel.dylib
    HINTS "${CASROOT}" PATH_SUFFIXES win64/vc14/lib lib lib/${CMAKE_LIBRARY_ARCHITECTURE})
if(NOT OCCT_INCLUDE_DIR OR NOT OCCT_LIB_DIR)
    message(FATAL_ERROR "Set CASROOT, or OCCT_INCLUDE_DIR and OCCT_LIB_DIR, to your OCCT 7.7 SDK. For core tests only set OCCQT_BUILD_APP=OFF.")
endif()

add_library(occt INTERFACE)
target_include_directories(occt SYSTEM INTERFACE "${OCCT_INCLUDE_DIR}")
target_link_directories(occt INTERFACE "${OCCT_LIB_DIR}")
target_link_libraries(occt INTERFACE TKOpenGl TKV3d TKService TKSTEP TKXSBase TKSTL
    TKOffset TKFillet TKBool TKBO TKPrim TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel)
if(WIN32)
    target_compile_definitions(occt INTERFACE WNT)
endif()

add_library(model_io STATIC src/io/model_config.cpp src/io/model_io.cpp)
target_include_directories(model_io PUBLIC src/io)
target_compile_definitions(model_io PRIVATE OCCQT_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
target_link_libraries(model_io PUBLIC Qt5::Core occt)

add_library(desktop STATIC
    src/app/main_window.cpp src/app/main_window.ui src/app/scene.cpp src/app/simulation.cpp
    src/modeling/examples.cpp src/modeling/modeling.cpp
    src/network/tcp_server.cpp src/network/tcp_server.ui
    src/planning/path_planning.cpp
    src/robot/transforms.cpp src/robot/robot_model.cpp
    src/ui/axis_editor.cpp src/ui/axis_editor.ui src/ui/base_editor.cpp src/ui/base_editor.ui
    src/ui/teach_panel.cpp src/ui/workpiece_pose.cpp
    src/view/occ_view.cpp
    src/welding/weld_information.cpp src/welding/weld_information.ui)
set_target_properties(desktop PROPERTIES AUTOMOC ON AUTOUIC ON)
target_include_directories(desktop PUBLIC src/app src/modeling src/ui src/view)
target_link_libraries(desktop PUBLIC model_io kinematics network planning welding
    Qt5::Widgets Qt5::Network)
qt5_add_resources(icons occqt.qrc)
add_executable(occQt src/app/main.cpp ${icons})
target_link_libraries(occQt PRIVATE desktop)

if(BUILD_TESTING)
    add_executable(models_test tests/models_test.cpp)
    target_link_libraries(models_test PRIVATE desktop)
    add_test(NAME models COMMAND models_test "${PROJECT_SOURCE_DIR}/Robot")
    if(OCCQT_GUI_TESTS)
        add_executable(gui_test tests/gui_test.cpp ${icons})
        target_link_libraries(gui_test PRIVATE desktop)
        add_test(NAME gui COMMAND gui_test "${PROJECT_SOURCE_DIR}/Robot")
        set_tests_properties(gui PROPERTIES TIMEOUT 120)
    endif()
endif()
