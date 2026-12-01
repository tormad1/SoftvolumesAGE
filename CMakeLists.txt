cmake_minimum_required(VERSION 3.24)
project(SoftVolume VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

add_library(softvolume_core STATIC
  src/mesh.cpp
  src/bones.cpp
  src/geometry.cpp
  src/couplings.cpp
  src/reconstruct.cpp
  src/exterior.cpp
  src/animation.cpp
  src/surface_clip.cpp
  src/support_volume.cpp
  src/redistribution.cpp
  src/reconstruction/branch_contacts.cpp
  src/reconstruction/volume_topology.cpp
  src/reconstruction/volume_constraints.cpp
  src/reconstruction/volume_shell.cpp
  src/reconstruction/live_flesh.cpp
)
target_compile_features(softvolume_core PUBLIC cxx_std_20)
target_include_directories(softvolume_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/eigen>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_include_directories(softvolume_core PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
)
target_compile_definitions(softvolume_core PUBLIC EIGEN_MPL2_ONLY)

if(MSVC)
  target_compile_definitions(softvolume_core PUBLIC NOMINMAX _CRT_SECURE_NO_WARNINGS)
  target_compile_options(softvolume_core PUBLIC /bigobj /utf-8 /Zc:__cplusplus)
endif()

add_library(softvolume SHARED plugin/plugin.cpp)
target_link_libraries(softvolume PRIVATE softvolume_core)
target_compile_definitions(softvolume PRIVATE SOFTVOLUME_BUILDING_PLUGIN)
set_target_properties(softvolume PROPERTIES PREFIX "" OUTPUT_NAME "softvolume")

install(TARGETS softvolume_core softvolume
  EXPORT SoftVolumeTargets
  RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}"
  LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}"
  ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)
install(DIRECTORY include/softvolume DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(FILES PLUGIN.md THIRD_PARTY.md DESTINATION "${CMAKE_INSTALL_DOCDIR}")
install(EXPORT SoftVolumeTargets
  NAMESPACE SoftVolume::
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/SoftVolume"
)

configure_package_config_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/SoftVolumeConfig.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/SoftVolumeConfig.cmake"
  INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/SoftVolume"
)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/SoftVolumeConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/SoftVolumeConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/SoftVolumeConfigVersion.cmake"
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/SoftVolume"
)
