cmake_minimum_required(VERSION 3.16)

project(lidar_cam_eval LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Qt5 REQUIRED COMPONENTS Widgets Concurrent)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/lib)

add_executable(lidar_cam_eval
    src/evalWindow.cpp
    src/Config.cpp
    src/PcdReader.cpp
    src/Projection.cpp
    src/ZoomableImageView.cpp
    src/main.cpp
)

target_include_directories(lidar_cam_eval PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(lidar_cam_eval PRIVATE
    Qt5::Widgets
    Qt5::Concurrent
    ${OpenCV_LIBS}
)

