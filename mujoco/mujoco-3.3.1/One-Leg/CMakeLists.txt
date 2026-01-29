# CMake 프로그램의 최소 버전
cmake_minimum_required(VERSION 3.11)

# 프로젝트 정보
project(
  JinSong
  VERSION 0.1
  DESCRIPTION "Quad simulation"
  LANGUAGES CXX)

  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  add_compile_options(-std=gnu++17)
  
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread")

find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(glfw3 REQUIRED)
find_package(crocoddyl REQUIRED)
find_package(OpenGL REQUIRED)   # Linux면 필요

# list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/libtorch")
# find_package(Torch REQUIRED)
# MuJoCo 라이브러리/헤더 (경로 환경에 맞게)
find_library(MUJOCO_LIB mujoco REQUIRED)
find_path(MUJOCO_INCLUDE_DIR /../include/mujoco/mujoco.h REQUIRED)


# 샘플 유틸 구현파일(정확히 필요 것만!)
set(SIM_SOURCES
  ${CMAKE_SOURCE_DIR}/../simulate/simulate.cc
  ${CMAKE_SOURCE_DIR}/../simulate/glfw_adapter.cc
  ${CMAKE_SOURCE_DIR}/../simulate/glfw_dispatch.cc
  ${CMAKE_SOURCE_DIR}/../simulate/platform_ui_adapter.cc
)

set(LODEPNG_SOURCES ${CMAKE_SOURCE_DIR}/../simulate/lodepng.cpp)


file(GLOB_RECURSE SOURCES  
  "main.cc"
  "Actuator.cc"
  "filter.cc"
  "globals.cc"
  "Controller.cc"
  "Trajectory.cc"
  "Integrate.cc"
  "Kinematics.cc"
  "Sensordata.cc"
  "dataLogging.cc"
  "FSM.cc"
  "Inference.cc"
  
  

)


add_executable (main 
${SOURCES}
${SIM_SOURCES}
${LODEPNG_SOURCES}
)
# target_compile_options(main PRIVATE -std=gnu++17 -pthread)

target_include_directories(main PUBLIC
  ${CMAKE_SOURCE_DIR}/simulate         # simulate/*.h, lodepng.h
  ${MUJOCO_INCLUDE_DIR}                # contains mujoco/mujoco.h
  ${CMAKE_SOURCE_DIR}/util
  ${CMAKE_SOURCE_DIR}/../../../include
  ${CMAKE_SOURCE_DIR}/robot
  ${CMAKE_SOURCE_DIR}/robot/Motion
  ${CMAKE_SOURCE_DIR}/robot/State
  ${CMAKE_SOURCE_DIR}/robot/Action
  ${CMAKE_SOURCE_DIR}/robot/Policy
  
  
  )



target_link_libraries(main

    Eigen3::Eigen
    pinocchio::pinocchio
    crocoddyl::crocoddyl
    ${MUJOCO_LIB}
    glfw
    ${TORCH_LIBRARIES} 
    # osqp
    
)