# Built inside the OKVIS2-X build tree, see docker/onboard/okvis/CMakeLists.txt.
add_library(buzz_vio SHARED src/visual_odometry.cpp src/no_image_files.cpp)
target_include_directories(buzz_vio PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(buzz_vio PUBLIC cxx_std_20)
target_link_libraries(buzz_vio PRIVATE okvis_multisensor_processing)
# OKVIS stays invisible to everything that links this library.
set_target_properties(buzz_vio PROPERTIES CXX_VISIBILITY_PRESET default)
target_link_options(buzz_vio PRIVATE -Wl,--exclude-libs,ALL -Wl,--as-needed)

add_executable(vio_replay src/replay.cpp ../buzz_core/src/gyro_offset.cpp)
target_include_directories(vio_replay PRIVATE ../buzz_core/include)
target_link_libraries(vio_replay PRIVATE buzz_vio)

install(TARGETS buzz_vio vio_replay LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
