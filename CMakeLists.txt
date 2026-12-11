cmake_minimum_required(VERSION 3.20)
project(SimuCore VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(simucore src/main.cpp)
target_include_directories(simucore PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")

if(MSVC)
  target_compile_options(simucore PRIVATE /W4 /permissive- /utf-8 /EHsc)
else()
  target_compile_options(simucore PRIVATE -Wall -Wextra)
endif()

# 后续接入 EnTT / yaml-cpp 时在此添加 FetchContent，
# 当前阶段保持零依赖，保证任何 CS 工具链都能构建。
