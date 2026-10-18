cmake_minimum_required(VERSION 3.24)
project(AGE VERSION 0.1.0 LANGUAGES CXX)

add_library(age_core STATIC
  src/mesh.cpp
  src/bones.cpp
  src/geometry.cpp
)
target_compile_features(age_core PUBLIC cxx_std_20)
target_include_directories(age_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen")
target_include_directories(age_core PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_definitions(age_core PUBLIC EIGEN_MPL2_ONLY)

if(MSVC)
  target_compile_definitions(age_core PUBLIC NOMINMAX _CRT_SECURE_NO_WARNINGS)
  target_compile_options(age_core PUBLIC /bigobj /utf-8 /Zc:__cplusplus)
endif()
