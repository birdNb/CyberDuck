add_executable(wheel_drive
    src/main.cpp
    src/can_log.cpp
    src/config.cpp
    src/plant.cpp
    src/pitch_lqr.cpp
    src/pitch_lqr_test.cpp
    src/getup.cpp
    src/roll.cpp
    src/lateral.cpp
    src/side_clip.cpp
    src/health_log.cpp
    src/policy_log.cpp
    src/log_prune.cpp
)
target_include_directories(wheel_drive PRIVATE
    include
    ${CMAKE_SOURCE_DIR}/IMU/cpp/include
)
get_filename_component(WHEEL_LOG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../logs" ABSOLUTE)
target_compile_definitions(wheel_drive PRIVATE WHEEL_LOG_DIR="${WHEEL_LOG_DIR}")
target_link_libraries(wheel_drive PRIVATE motor_can imu_lsm6 pthread)
target_compile_features(wheel_drive PRIVATE cxx_std_17)
