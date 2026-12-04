cmake_minimum_required(VERSION 3.18)
project(rt_of_ros2)
set(CMAKE_CUDA_ARCHITECTURES 75 CACHE STRING "CUDA architectures")
enable_language(CUDA)
find_package(CUDAToolkit REQUIRED)
set(CMAKE_CXX_STANDARD 17)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

add_executable(distance_surface_node
  src/distance_surface_node.cpp
  src/distance_surface_gpu.cu)
ament_target_dependencies(distance_surface_node rclcpp sensor_msgs cv_bridge)
target_include_directories(distance_surface_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(distance_surface_node
  ${OpenCV_LIBS} CUDA::cudart)
install(TARGETS distance_surface_node DESTINATION lib/${PROJECT_NAME})

# GPU_FLOW_NODE_BEGIN
add_executable(optical_flow_node src/optical_flow_node.cpp)
ament_target_dependencies(optical_flow_node rclcpp sensor_msgs cv_bridge std_msgs)
# External GPU optical-flow library.
# Override with -DFLOWFILTER_ROOT=/path/to/optical-flow-filter if needed.
set(FLOWFILTER_ROOT
    "${CMAKE_CURRENT_SOURCE_DIR}/../optical-flow-filter"
    CACHE PATH "Path to optical-flow-filter source tree")

find_path(FLOWFILTER_INCLUDE_DIR
    NAMES flowfilter/gpu/flowfilter.h
    PATHS "${FLOWFILTER_ROOT}/include"
    NO_DEFAULT_PATH
    REQUIRED)

find_library(FLOWFILTER_GPU_LIBRARY
    NAMES flowfilter_gpu
    PATHS "${FLOWFILTER_ROOT}/build/lib"
    NO_DEFAULT_PATH
    REQUIRED)

target_include_directories(optical_flow_node PRIVATE
    ${OpenCV_INCLUDE_DIRS}
    ${FLOWFILTER_INCLUDE_DIR}
    ${CUDAToolkit_INCLUDE_DIRS})

target_link_libraries(optical_flow_node
    ${OpenCV_LIBS}
    ${FLOWFILTER_GPU_LIBRARY}
    CUDA::cudart)

get_filename_component(FLOWFILTER_LIBRARY_DIR
    "${FLOWFILTER_GPU_LIBRARY}" DIRECTORY)

set_target_properties(optical_flow_node PROPERTIES
    BUILD_RPATH "${FLOWFILTER_LIBRARY_DIR}"
    INSTALL_RPATH "${FLOWFILTER_LIBRARY_DIR}")
install(TARGETS optical_flow_node DESTINATION lib/${PROJECT_NAME})
# GPU_FLOW_NODE_END

# Denoising and filling module
add_executable(denoising_filling_node
  src/denoising_filling_node.cpp
  src/denoising_filling_gpu.cu)
ament_target_dependencies(denoising_filling_node rclcpp sensor_msgs cv_bridge)
target_include_directories(denoising_filling_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(denoising_filling_node ${OpenCV_LIBRARIES} CUDA::cudart)
install(TARGETS denoising_filling_node DESTINATION lib/${PROJECT_NAME})

# Optional HDF5 support for DSEC event replay.
option(ENABLE_HDF5 "Enable HDF5 event replay support" ON)

if(ENABLE_HDF5)
  find_package(HDF5 QUIET COMPONENTS CXX)

  if(HDF5_FOUND)
    # Direct HDF5-to-edge-image replay.
    add_executable(
      edges_node_replay
      src/edges_node_replay.cpp
    )

    ament_target_dependencies(
      edges_node_replay
      rclcpp sensor_msgs cv_bridge std_msgs
    )

    target_include_directories(
      edges_node_replay PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${HDF5_INCLUDE_DIRS}
      ${OpenCV_INCLUDE_DIRS}
    )

    target_link_libraries(
      edges_node_replay
      ${HDF5_CXX_LIBRARIES}
      ${HDF5_LIBRARIES}
      ${OpenCV_LIBS}
    )

    target_compile_options(
      edges_node_replay PRIVATE -O3
    )

    install(
      TARGETS edges_node_replay
      DESTINATION lib/${PROJECT_NAME}
    )

    message(STATUS "HDF5 replay support: ENABLED")
  else()
    message(WARNING "HDF5 not found: HDF5 replay disabled")
  endif()
else()
  message(STATUS "HDF5 replay support: DISABLED")
endif()

# Optional EVK4 / Metavision event adapter.
option(ENABLE_EVK4 "Enable EVK4 event adapter" ON)

if(ENABLE_EVK4)
  find_package(event_camera_msgs REQUIRED)
  find_package(event_camera_codecs REQUIRED)

  add_executable(
    edges_node_live
    src/edges_node_live.cpp
  )

  ament_target_dependencies(
    edges_node_live
    rclcpp
    sensor_msgs
    cv_bridge
    std_msgs
    std_msgs
    event_camera_msgs
    event_camera_codecs
  )

  target_include_directories(
    edges_node_live PRIVATE
    ${OpenCV_INCLUDE_DIRS}
  )

  target_link_libraries(
    edges_node_live
    ${OpenCV_LIBS}
  )

  target_compile_options(
    edges_node_live PRIVATE -O3
  )

  install(
    TARGETS edges_node_live
    DESTINATION lib/${PROJECT_NAME}
  )

  message(STATUS "EVK4 support: ENABLED")
endif()

ament_package()
