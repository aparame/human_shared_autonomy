cmake_minimum_required(VERSION 3.16)
project(sac_calibration VERSION 0.1 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(SAC_WITH_UR_RTDE "Build the real-robot backend (needs ur_rtde)" ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

find_package(nlohmann_json 3.2 QUIET)
if(NOT nlohmann_json_FOUND)
  include(FetchContent)
  FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
  FetchContent_MakeAvailable(json)
endif()

# ---- core library: math, I/O, simulator --------------------------------------
add_library(sac_calib
  src/pose.cpp
  src/calibration.cpp
  src/calibration_io.cpp
  src/sim_robot.cpp
  src/keyboard_jog.cpp
  src/gripper.cpp
  src/term_ui.cpp
  src/progress.cpp
  src/ur_kinematics.cpp
  src/trajectory.cpp
  src/pick_place.cpp
  src/pnp_exec.cpp)
target_include_directories(sac_calib PUBLIC include)
target_link_libraries(sac_calib PUBLIC Eigen3::Eigen PRIVATE nlohmann_json::nlohmann_json)
target_compile_options(sac_calib PRIVATE -Wall -Wextra -Wpedantic)

find_package(Threads REQUIRED)
target_link_libraries(sac_calib PUBLIC Threads::Threads)

# X11 lets "hold Space = gripper closed" read the real key state; without it
# Space toggles the gripper instead.
option(SAC_WITH_X11 "Read the Space key state through X11" ON)
if(SAC_WITH_X11)
  find_package(X11)
  if(X11_FOUND)
    target_link_libraries(sac_calib PRIVATE X11::X11)
    target_compile_definitions(sac_calib PRIVATE SAC_HAVE_X11)
  else()
    message(STATUS "X11 not found: Space will toggle the gripper instead of hold-to-close")
  endif()
endif()

if(SAC_WITH_UR_RTDE)
  find_package(ur_rtde REQUIRED)
  target_sources(sac_calib PRIVATE src/ur_rtde_robot.cpp)
  target_link_libraries(sac_calib PUBLIC ur_rtde::rtde)
  target_compile_definitions(sac_calib PUBLIC SAC_HAVE_UR_RTDE)
endif()

# ---- executable -------------------------------------------------------------
add_executable(calibrate_workspace src/calibrate_workspace.cpp)
target_link_libraries(calibrate_workspace PRIVATE sac_calib)
target_compile_options(calibrate_workspace PRIVATE -Wall -Wextra -Wpedantic)

add_executable(pick_place src/pick_place_main.cpp)
target_link_libraries(pick_place PRIVATE sac_calib)
target_compile_options(pick_place PRIVATE -Wall -Wextra -Wpedantic)

add_executable(grid_tour src/grid_tour_main.cpp)
target_link_libraries(grid_tour PRIVATE sac_calib)
target_compile_options(grid_tour PRIVATE -Wall -Wextra -Wpedantic)

add_executable(jog src/jog_main.cpp)
target_link_libraries(jog PRIVATE sac_calib)
target_compile_options(jog PRIVATE -Wall -Wextra -Wpedantic)

# ---- tests ------------------------------------------------------------------
enable_testing()
add_executable(test_calibration tests/test_calibration.cpp)
target_link_libraries(test_calibration PRIVATE sac_calib)
add_test(NAME calibration_math COMMAND test_calibration)

add_executable(test_gripper tests/test_gripper.cpp)
target_link_libraries(test_gripper PRIVATE sac_calib)
add_test(NAME gripper COMMAND test_gripper)

add_executable(test_progress tests/test_progress.cpp)
target_link_libraries(test_progress PRIVATE sac_calib)
add_test(NAME progress COMMAND test_progress)

add_executable(test_pick_place tests/test_pick_place.cpp)
target_link_libraries(test_pick_place PRIVATE sac_calib)
add_test(NAME pick_place COMMAND test_pick_place WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
