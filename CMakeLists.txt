cmake_minimum_required(VERSION 3.16)
project(pid_daemon LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(pid_daemon src/main.cpp)
target_compile_options(pid_daemon PRIVATE -O2 -Wall -Wextra -Wpedantic)