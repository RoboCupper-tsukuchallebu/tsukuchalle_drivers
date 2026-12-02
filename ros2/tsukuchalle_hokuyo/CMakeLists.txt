cmake_minimum_required(VERSION 3.16)
project(tsukuchalle_hokuyo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
