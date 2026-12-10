add_library(motor_can STATIC
    src/protocol.cpp
    src/bus.cpp
    src/ht_protocol.cpp
    src/ht_bus.cpp
)
target_include_directories(motor_can PUBLIC include)
target_compile_features(motor_can PUBLIC cxx_std_17)
