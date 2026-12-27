# Onboard logic with no ROS dependency, so it can be built for the flight computer on its own.
cmake_minimum_required(VERSION 3.22)
project(buzz_core CXX)

add_library(buzz_core STATIC
  src/voxel_map.cpp src/map_matcher.cpp src/overview.cpp src/planner.cpp src/trail.cpp src/flown_web.cpp src/meeting.cpp src/docking.cpp src/dock_estimate.cpp src/marker_pose.cpp src/tracking_monitor.cpp
  src/path_follower.cpp src/openings.cpp src/glass_finder.cpp src/depth_rays.cpp src/scan_picker.cpp src/navigator.cpp src/energy.cpp
  src/pose.cpp src/vision_gate.cpp src/flow_witness.cpp src/gyro_offset.cpp src/learned_offset.cpp src/mission_script.cpp src/outbox.cpp src/warm_spots.cpp src/screen.cpp)
target_include_directories(buzz_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(buzz_core PUBLIC cxx_std_20)
target_compile_options(buzz_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
set_target_properties(buzz_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(TARGETS buzz_core EXPORT buzz_coreTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT buzz_coreTargets NAMESPACE buzz:: FILE buzz_coreConfig.cmake DESTINATION lib/cmake/buzz_core)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  foreach(name frames voxel_map map_matcher planner trail flown_web tracking_monitor path_follower depth_rays scan_picker navigator pose
               vision_gate flow_witness gyro_offset learned_offset openings glass_finder energy outbox docking marker_pose warm_spots screen)
    add_executable(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} buzz_core GTest::gtest_main)
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
endif()
