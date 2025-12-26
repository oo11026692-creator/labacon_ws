cmake_minimum_required(VERSION 3.8)
project(controller_pkg LANGUAGES CXX CUDA)

# Default to C++17 and set CUDA architecture
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CUDA_ARCHITECTURES 86) # For RTX 3060

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# 1. Build the CUDA solver as a separate static library
add_library(mpc_solver_cuda STATIC src/mpc_solver.cu src/mpc_solver_cpu.cpp)

target_include_directories(mpc_solver_cuda PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>
)

# Link the CUDA library against its own dependencies (tf2)
ament_target_dependencies(mpc_solver_cuda PUBLIC
  nav_msgs
  tf2
  tf2_ros # Ensure tf2_ros transitive dependencies are visible
  tf2_geometry_msgs
)

target_link_libraries(mpc_solver_cuda PUBLIC Eigen3::Eigen)

# 2. Build the main C++ node executable
add_executable(mpc_controller_node src/mpc_controller_node.cpp)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(mpc_controller_node PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(mpc_solver_cuda PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-Wall>
    $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
    $<$<COMPILE_LANGUAGE:CXX>:-Wpedantic>
  )
endif()

if(CMAKE_CUDA_COMPILER_ID MATCHES "NVIDIA")
  target_compile_options(mpc_solver_cuda PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-Wall,-Wextra>
  )
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(mpc_solver_cuda PRIVATE
      $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=-Wno-gnu-line-marker>
    )
  endif()
endif()

ament_target_dependencies(mpc_controller_node
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# 3. Link the main executable against our new CUDA library
target_link_libraries(mpc_controller_node mpc_solver_cuda)

# 4. Install the final executable
install(TARGETS mpc_controller_node
  DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS controller_pkg/controller_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME controller_node)

# --- Python part ---
ament_python_install_package(${PROJECT_NAME})

# --- Finalize ---
ament_package()
