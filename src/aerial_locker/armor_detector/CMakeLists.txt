cmake_minimum_required(VERSION 3.10)
project(armor_detector)

## Enable CUDA language for .cu files
set(CMAKE_CUDA_COMPILER /usr/local/cuda/bin/nvcc)
enable_language(CUDA)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_ARCHITECTURES "89")

## Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall>)
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Werror>)
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-O3>)


## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)
find_package(TBB REQUIRED COMPONENTS tbb)
find_package(CUDAToolkit REQUIRED)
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

if(NOT TENSORRT_INCLUDE_DIR OR NOT TENSORRT_LIBRARY OR NOT TENSORRT_PLUGIN_LIBRARY)
  message(FATAL_ERROR "TensorRT not found. Please install TensorRT 10.12+.")
endif()

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

# CUDA source files must be listed explicitly — DIRECTORY glob only picks up .c/.cc/.cpp/.cxx
target_sources(${PROJECT_NAME} PRIVATE src/pose_trt_preprocess.cu)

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
CUDA::cudart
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
