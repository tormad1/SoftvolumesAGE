cmake_minimum_required(VERSION 3.24)
project(AGE VERSION 0.1.0 LANGUAGES CXX)

#just getting eigen hooked up first
add_library(age_core INTERFACE)
target_compile_features(age_core INTERFACE cxx_std_20)
target_include_directories(age_core INTERFACE
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen")
target_compile_definitions(age_core INTERFACE EIGEN_MPL2_ONLY)
