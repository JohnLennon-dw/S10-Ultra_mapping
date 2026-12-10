cmake_minimum_required(VERSION 3.10)
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
project(fast_livo)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type" FORCE)
endif()
message(STATUS "Build Type: ${CMAKE_BUILD_TYPE}")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Specific settings for Debug build
set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -O0 -g")

# Detect CPU architecture
message(STATUS "Current CPU architecture: ${CMAKE_SYSTEM_PROCESSOR}")

# Specific settings for Release build
option(FAST_LIVO_ENABLE_FAST_MATH "Enable -ffast-math on supported ARM targets." OFF)
option(FAST_LIVO_ENABLE_ASAN "Enable AddressSanitizer instrumentation." OFF)
option(FAST_LIVO_ENABLE_NATIVE_ARCH "Enable native CPU tuning flags for this machine." OFF)

if(FAST_LIVO_ENABLE_ASAN)
  set(FAST_LIVO_ASAN_FLAGS "-fsanitize=address -fno-omit-frame-pointer")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${FAST_LIVO_ASAN_FLAGS}")
  set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${FAST_LIVO_ASAN_FLAGS}")
  set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} ${FAST_LIVO_ASAN_FLAGS}")
  message(STATUS "AddressSanitizer enabled")
endif()

set(FAST_LIVO_COMMON_COMPILE_DEFINITIONS
  ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/"
)
set(FAST_LIVO_COMMON_COMPILE_OPTIONS "")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|aarch64|ARM|AARCH64)")
  list(APPEND FAST_LIVO_COMMON_COMPILE_DEFINITIONS ARM_ARCH)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    if(FAST_LIVO_ENABLE_NATIVE_ARCH)
      list(APPEND FAST_LIVO_COMMON_COMPILE_OPTIONS
        $<$<CONFIG:Release>:-mcpu=native>
        $<$<CONFIG:Release>:-mtune=native>
      )
      message(STATUS "FAST-LIVO native tuning enabled for 64-bit ARM")
    else()
      message(STATUS "FAST-LIVO native tuning disabled for 64-bit ARM")
    endif()
  else()
    if(FAST_LIVO_ENABLE_NATIVE_ARCH)
      list(APPEND FAST_LIVO_COMMON_COMPILE_OPTIONS
        $<$<CONFIG:Release>:-mcpu=native>
        $<$<CONFIG:Release>:-mtune=native>
        $<$<CONFIG:Release>:-mfpu=neon>
      )
      message(STATUS "FAST-LIVO native tuning enabled for 32-bit ARM")
    else()
      message(STATUS "FAST-LIVO native tuning disabled for 32-bit ARM")
    endif()
  endif()
else()
  list(APPEND FAST_LIVO_COMMON_COMPILE_DEFINITIONS X86_ARCH)
  list(APPEND FAST_LIVO_COMMON_COMPILE_OPTIONS
    $<$<CONFIG:Release>:-funroll-loops>
  )
  if(FAST_LIVO_ENABLE_NATIVE_ARCH)
    list(APPEND FAST_LIVO_COMMON_COMPILE_OPTIONS
      $<$<CONFIG:Release>:-march=native>
      $<$<CONFIG:Release>:-mtune=native>
    )
    message(STATUS "FAST-LIVO native tuning enabled for x86")
  else()
    message(STATUS "FAST-LIVO native tuning disabled for x86")
  endif()
endif()

if(FAST_LIVO_ENABLE_FAST_MATH)
  list(APPEND FAST_LIVO_COMMON_COMPILE_OPTIONS
    $<$<CONFIG:Release>:-ffast-math>
  )
endif()

# Detect CPU core count for potential multithreading optimization
include(ProcessorCount)
ProcessorCount(N)
message(STATUS "Processor count: ${N}")

# Set the number of cores for multithreading
if(N GREATER 4)
  math(EXPR PROC_NUM "4")
  list(APPEND FAST_LIVO_COMMON_COMPILE_DEFINITIONS MP_EN MP_PROC_NUM=${PROC_NUM})
  message(STATUS "Multithreading enabled. Cores: ${PROC_NUM}")
elseif(N GREATER 1)
  math(EXPR PROC_NUM "${N}")
  list(APPEND FAST_LIVO_COMMON_COMPILE_DEFINITIONS MP_EN MP_PROC_NUM=${PROC_NUM})
  message(STATUS "Multithreading enabled. Cores: ${PROC_NUM}")
else()
  list(APPEND FAST_LIVO_COMMON_COMPILE_DEFINITIONS MP_PROC_NUM=1)
  message(STATUS "Single core detected. Multithreading disabled.")
endif()

# Check for OpenMP support
find_package(OpenMP QUIET)
if(OpenMP_CXX_FOUND)
  message(STATUS "OpenMP found")
else()
  message(STATUS "OpenMP not found, proceeding without it")
endif()

# Check for mimalloc support
find_package(mimalloc QUIET)
if(mimalloc_FOUND)
  message(STATUS "mimalloc found")
else()
  message(STATUS "mimalloc not found, proceeding without it")
endif()

# Find ament and required dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(vikit_common REQUIRED)
find_package(vikit_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Sophus REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)
find_package(Threads REQUIRED)
find_package(fmt REQUIRED)

set(dependencies
  rclcpp
  rclpy
  geometry_msgs
  nav_msgs
  diagnostic_msgs
  sensor_msgs
  visualization_msgs
  cv_bridge
  image_transport
  pcl_ros
  pcl_conversions
  tf2_ros
  livox_ros_driver2
)

set(FAST_LIVO_VIKIT_COMMON_TARGET "")
if(TARGET vikit_common)
  set(FAST_LIVO_VIKIT_COMMON_TARGET vikit_common)
endif()
if(NOT FAST_LIVO_VIKIT_COMMON_TARGET)
  message(FATAL_ERROR "vikit_common target was not exported by find_package(vikit_common).")
endif()

set(FAST_LIVO_VIKIT_ROS_TARGET "")
if(TARGET vikit_ros::vikit_ros)
  set(FAST_LIVO_VIKIT_ROS_TARGET vikit_ros::vikit_ros)
elseif(TARGET vikit_ros)
  set(FAST_LIVO_VIKIT_ROS_TARGET vikit_ros)
endif()
if(NOT FAST_LIVO_VIKIT_ROS_TARGET)
  message(FATAL_ERROR "vikit_ros target was not exported by find_package(vikit_ros).")
endif()

set(COMMON_DEPENDENCIES Threads::Threads fmt::fmt Sophus::Sophus)
if(OpenMP_CXX_FOUND)
  list(APPEND COMMON_DEPENDENCIES OpenMP::OpenMP_CXX)
endif()

add_library(fast_livo_build_config INTERFACE)
target_compile_features(fast_livo_build_config INTERFACE cxx_std_17)
target_compile_definitions(fast_livo_build_config INTERFACE ${FAST_LIVO_COMMON_COMPILE_DEFINITIONS})
target_compile_options(fast_livo_build_config INTERFACE ${FAST_LIVO_COMMON_COMPILE_OPTIONS})
target_link_libraries(fast_livo_build_config INTERFACE Sophus::Sophus)
target_include_directories(fast_livo_build_config INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${Sophus_INCLUDE_DIRS}
)

# Add libraries
add_library(data_contract
  src/data_contract/timestamps.cpp
  src/data_contract/frame_convention.cpp
  src/data_contract/imu_packet.cpp
  src/data_contract/lidar_frame.cpp
)
add_library(sensor_bridge
  src/sensor_bridge/ros_input_adapter.cpp
)
add_library(runtime_state
  src/runtime/runtime_state.cpp
  src/runtime/runtime_state_machine.cpp
)
add_library(diagnostics
  src/diagnostics/runtime_state_diagnostics.cpp
)
add_library(roi_deskew_timing
  src/deskew/roi_timing.cpp
)
add_library(vio src/vio.cpp src/frame.cpp src/visual_point.cpp)
add_library(lio src/voxel_map.cpp)
add_library(pre src/preprocess.cpp)
add_library(imu_proc src/IMU_Processing.cpp)
add_library(laser_mapping src/LIVMapper.cpp)
add_library(utils src/utils.cpp)

target_link_libraries(data_contract fast_livo_build_config)
target_link_libraries(sensor_bridge fast_livo_build_config)
target_link_libraries(runtime_state fast_livo_build_config)
target_link_libraries(diagnostics fast_livo_build_config)
target_link_libraries(roi_deskew_timing fast_livo_build_config)
target_link_libraries(vio fast_livo_build_config)
target_link_libraries(lio fast_livo_build_config)
target_link_libraries(pre fast_livo_build_config)
target_link_libraries(imu_proc fast_livo_build_config)
target_link_libraries(laser_mapping fast_livo_build_config)
target_link_libraries(utils fast_livo_build_config)

ament_target_dependencies(vio ${dependencies} )
ament_target_dependencies(sensor_bridge ${dependencies})
ament_target_dependencies(runtime_state ${dependencies})
ament_target_dependencies(diagnostics ${dependencies})
ament_target_dependencies(roi_deskew_timing ${dependencies})
ament_target_dependencies(lio ${dependencies})
ament_target_dependencies(pre ${dependencies})
ament_target_dependencies(imu_proc ${dependencies})
ament_target_dependencies(laser_mapping ${dependencies})

# linking libraries or executables to public dependencies
target_link_libraries(laser_mapping 
    diagnostics
    runtime_state
    roi_deskew_timing
    sensor_bridge
    data_contract
    ${FAST_LIVO_VIKIT_COMMON_TARGET}
    ${FAST_LIVO_VIKIT_ROS_TARGET}
    ${COMMON_DEPENDENCIES}
)
target_link_libraries(sensor_bridge data_contract ${COMMON_DEPENDENCIES})
target_link_libraries(runtime_state ${COMMON_DEPENDENCIES})
target_link_libraries(diagnostics runtime_state ${COMMON_DEPENDENCIES})
target_link_libraries(vio
  ${FAST_LIVO_VIKIT_COMMON_TARGET}
  ${FAST_LIVO_VIKIT_ROS_TARGET}
  ${COMMON_DEPENDENCIES}
)
target_link_libraries(lio utils ${COMMON_DEPENDENCIES})
target_link_libraries(pre sensor_bridge data_contract roi_deskew_timing ${COMMON_DEPENDENCIES})
target_link_libraries(imu_proc roi_deskew_timing ${COMMON_DEPENDENCIES})

# Add the main executable
add_executable(fastlivo_mapping src/main.cpp)

ament_target_dependencies(fastlivo_mapping ${dependencies})
target_link_libraries(fastlivo_mapping fast_livo_build_config)

# Link libraries to the executable
target_link_libraries(fastlivo_mapping
  laser_mapping
  vio
  lio
  pre
  imu_proc
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  Sophus::Sophus
  ${Boost_LIBRARIES}
)

# Link mimalloc if found
if(mimalloc_FOUND)
  target_link_libraries(fastlivo_mapping mimalloc)
endif()

# Install the executable
install(TARGETS
  data_contract
  sensor_bridge
  runtime_state
  diagnostics
  fastlivo_mapping
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch rviz_cfg
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/wait_for_sensor_ready.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_point_time_assessment
    test/test_point_time_assessment.cpp
  )
  if(TARGET test_point_time_assessment)
    target_link_libraries(test_point_time_assessment sensor_bridge data_contract)
    ament_target_dependencies(test_point_time_assessment sensor_msgs)
  endif()

  ament_add_gtest(test_pointcloud2_contract
    test/test_pointcloud2_contract.cpp
  )
  if(TARGET test_pointcloud2_contract)
    target_link_libraries(test_pointcloud2_contract sensor_bridge data_contract)
    ament_target_dependencies(test_pointcloud2_contract sensor_msgs)
  endif()

  ament_add_gtest(test_sync_decision
    test/test_sync_decision.cpp
  )
  if(TARGET test_sync_decision)
    target_link_libraries(test_sync_decision fast_livo_build_config)
  endif()

  ament_add_gtest(test_runtime_state_transition
    test/test_runtime_state_transition.cpp
  )
  if(TARGET test_runtime_state_transition)
    target_link_libraries(test_runtime_state_transition diagnostics runtime_state)
    ament_target_dependencies(test_runtime_state_transition diagnostic_msgs rclcpp std_msgs)
  endif()

  ament_add_gtest(test_true_roi_timing
    test/test_true_roi_timing.cpp
  )
  if(TARGET test_true_roi_timing)
    target_link_libraries(test_true_roi_timing roi_deskew_timing)
    ament_target_dependencies(test_true_roi_timing sensor_msgs tf2_ros)
  endif()
endif()

# Export dependencies
ament_export_dependencies(
  rclcpp
  rclpy
  geometry_msgs
  nav_msgs
  diagnostic_msgs
  sensor_msgs
  pcl_ros
  pcl_conversions
  tf2_ros
  livox_ros_driver2
  Eigen3
  PCL
  OpenCV 
  Sophus
)

ament_package()
