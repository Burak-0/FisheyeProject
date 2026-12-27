cmake_minimum_required(VERSION 3.10)
project(receiver CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)

find_package(OpenCV REQUIRED)
find_package(cppzmq REQUIRED)

add_executable(receiver receiver.cpp)
target_link_libraries(receiver ${OpenCV_LIBS} cppzmq)
