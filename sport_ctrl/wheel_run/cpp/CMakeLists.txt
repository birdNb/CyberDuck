add_executable(wheel_drive
    src/main.cpp
    src/bus.cpp
    src/can_log.cpp
    src/config.cpp
    src/plant.cpp
    src/getup.cpp
    src/roll.cpp
    src/policy_log.cpp
    src/log_prune.cpp
)
target_include_directories(wheel_drive PRIVATE
    include
    ${CMAKE_SOURCE_DIR}/IMU/cpp/include
)
target_link_libraries(wheel_drive PRIVATE imu_lsm6 pthread)
target_compile_features(wheel_drive PRIVATE cxx_std_17)
