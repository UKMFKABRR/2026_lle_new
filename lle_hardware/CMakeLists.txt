cmake_minimum_required(VERSION 3.16)
project(lle_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

find_package(ament_cmake REQUIRED)
foreach(dep IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

# ros2_control hardware plugin. The maxon library is loaded at run time (dlopen), so it is not
# needed to build.
add_library(lle_hardware SHARED
  src/epos4_system.cpp
  src/epos_library.cpp
)
target_include_directories(lle_hardware PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/lle_hardware>
)
ament_target_dependencies(lle_hardware PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})
target_link_libraries(lle_hardware PUBLIC ${CMAKE_DL_LIBS})
pluginlib_export_plugin_description_file(hardware_interface lle_hardware.xml)

# Simulated EPOS Command Library (same C API) for testing without the rig
add_library(EposCmdSim SHARED src/epos_cmd_sim.cpp)

install(DIRECTORY include/ DESTINATION include/lle_hardware)
install(TARGETS lle_hardware EposCmdSim
  EXPORT export_lle_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_conversions test/test_conversions.cpp)
  target_link_libraries(test_conversions lle_hardware)

  ament_add_gtest(test_epos4_system test/test_epos4_system.cpp SKIP_LINKING_MAIN_LIBRARIES
    ENV EPOS_SIM_LIB=$<TARGET_FILE:EposCmdSim>)
  target_link_libraries(test_epos4_system lle_hardware)
  add_dependencies(test_epos4_system EposCmdSim)
endif()

ament_export_targets(export_lle_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
