# Onboard logic with no ROS dependency, so it can be built for the flight computer on its own.
cmake_minimum_required(VERSION 3.22)
project(buzz_core CXX)

add_library(buzz_core STATIC src/hover_mission.cpp)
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
  foreach(name frames hover_mission)
    add_executable(test_${name} test/test_${name}.cpp)
    target_link_libraries(test_${name} buzz_core GTest::gtest_main)
    add_test(NAME ${name} COMMAND test_${name})
  endforeach()
endif()
