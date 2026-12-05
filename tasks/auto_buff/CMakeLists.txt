cmake_minimum_required(VERSION 3.16)

find_package(OpenVINO REQUIRED)

add_subdirectory(zju)

add_library(auto_buff OBJECT
    zju_system.cpp
    buff_type.cpp
    buff_detector.cpp
    buff_solver.cpp
    buff_aimer.cpp
    buff_target.cpp
    yolo11_buff.cpp
)

target_link_libraries(auto_buff PUBLIC auto_aim tools yaml-cpp openvino::runtime zju_buff_algorithm)
