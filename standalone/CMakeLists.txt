cmake_minimum_required(VERSION 3.18)

if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES 75)
endif()

project(rt_of_standalone LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CUDA_STANDARD 17)

find_package(CUDAToolkit REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui)
find_package(HDF5 REQUIRED COMPONENTS CXX)

set(FLOWFILTER_ROOT "" CACHE PATH "Optical-flow-filter directory")

find_path(FLOWFILTER_INCLUDE_DIR
    NAMES flowfilter/gpu/flowfilter.h
    PATHS "${FLOWFILTER_ROOT}/include"
    REQUIRED)

find_library(FLOWFILTER_GPU_LIBRARY
    NAMES flowfilter_gpu
    PATHS "${FLOWFILTER_ROOT}/build/lib"
    REQUIRED)

add_executable(rt_of_standalone
    src/main.cpp
    cuda/denoising_filling.cu
    cuda/distance_surface.cu)

target_include_directories(rt_of_standalone PRIVATE
    include
    ../ros2/rt_of_ros2/cuda
    ${OpenCV_INCLUDE_DIRS}
    ${HDF5_INCLUDE_DIRS}
    ${FLOWFILTER_INCLUDE_DIR})

target_link_libraries(rt_of_standalone PRIVATE
    ${OpenCV_LIBS}
    ${HDF5_CXX_LIBRARIES}
    ${FLOWFILTER_GPU_LIBRARY}
    CUDA::cudart)

get_filename_component(FLOWFILTER_LIBRARY_DIR
    "${FLOWFILTER_GPU_LIBRARY}" DIRECTORY)

set_target_properties(rt_of_standalone PROPERTIES
    BUILD_RPATH "${FLOWFILTER_LIBRARY_DIR}")


option(ENABLE_METAVISION "Enable live Metavision camera" ON)

if(ENABLE_METAVISION)
    find_package(MetavisionSDK REQUIRED COMPONENTS stream)

    add_executable(rt_of_live
        src/live_camera.cpp
        cuda/denoising_filling.cu
        cuda/distance_surface.cu)

    target_include_directories(rt_of_live PRIVATE
        include
        ../ros2/rt_of_ros2/cuda
        ${OpenCV_INCLUDE_DIRS}
        ${FLOWFILTER_INCLUDE_DIR})

    target_link_libraries(rt_of_live PRIVATE
        ${OpenCV_LIBS}
        ${FLOWFILTER_GPU_LIBRARY}
        MetavisionSDK::stream
        CUDA::cudart)

    set_target_properties(rt_of_live PROPERTIES
        BUILD_RPATH "${FLOWFILTER_LIBRARY_DIR}")
endif()
