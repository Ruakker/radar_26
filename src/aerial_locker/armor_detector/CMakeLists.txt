cmake_minimum_required(VERSION 3.10)
project(armor_detector)

## Use C++14
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)
add_definitions(-O3)


## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)
find_package(TBB REQUIRED COMPONENTS tbb)
ament_auto_find_build_dependencies()

find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  PATHS /usr/include /usr/local/include /usr/include/x86_64-linux-gnu
)
find_library(TENSORRT_LIBRARY nvinfer
  PATHS /usr/lib /usr/local/lib /usr/lib/x86_64-linux-gnu
)
find_library(TENSORRT_PLUGIN_LIBRARY nvinfer_plugin
  PATHS /usr/lib /usr/local/lib /usr/lib/x86_64-linux-gnu
)
find_library(CUDA_CUDART_LIBRARY cudart
  PATHS /usr/lib /usr/local/cuda/lib64 /usr/local/lib /usr/lib/x86_64-linux-gnu
)

if(NOT TENSORRT_INCLUDE_DIR OR NOT TENSORRT_LIBRARY OR NOT TENSORRT_PLUGIN_LIBRARY OR NOT CUDA_CUDART_LIBRARY)
  message(FATAL_ERROR "TensorRT or CUDA not found. Please install TensorRT 10.12+ and CUDA runtime.")
endif()

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_include_directories(${PROJECT_NAME} PUBLIC
${OpenCV_INCLUDE_DIRS}
${EIGEN3_INCLUDE_DIRS}
${TENSORRT_INCLUDE_DIR}
)

target_link_libraries(${PROJECT_NAME}
${OpenCV_LIBS}
tbb
${TENSORRT_LIBRARY}
${TENSORRT_PLUGIN_LIBRARY}
${CUDA_CUDART_LIBRARY}
)


rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN armor_detector::ArmorDetectorNode
  EXECUTABLE armor_detector_node
)

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  model
  launch
)
