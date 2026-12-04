cmake_minimum_required(VERSION 3.16)
project(NeuralMechCPP LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(glfw3 REQUIRED)
find_package(box2d CONFIG REQUIRED)

option(BUILD_GPU "Enable GPU compute shader path for neural network evaluation" ON)

set(SOURCES
  src/main.cpp
  src/mech_math.cpp
  src/physics.cpp
  src/neat/neat_genome.cpp
  src/neat/roulette_wheel.cpp
  src/neat/specie.cpp
  src/neat/kmeans_speciation.cpp
  src/neat/genetic_algorithm.cpp
  src/robot/robot.cpp
  src/render/renderer.cpp
  src/simulation.cpp
  src/editor/robot_design.cpp
  src/editor/ui_text.cpp
  src/editor/editor.cpp
)

if(BUILD_GPU)
  set(SOURCES ${SOURCES} src/neat/nn_gpu.cpp)
endif()

add_executable(neuralmech ${SOURCES})

target_include_directories(neuralmech PRIVATE src)

if(APPLE)
  target_link_libraries(neuralmech PRIVATE glfw box2d::box2d)
  target_link_options(neuralmech PRIVATE
    "-framework" "OpenGL"
  )
else()
  find_package(OpenGL REQUIRED)
  target_link_libraries(neuralmech PRIVATE
    OpenGL::GL
    glfw
    box2d::box2d
  )
endif()

set_target_properties(neuralmech PROPERTIES
  CXX_EXTENSIONS OFF
  POSITION_INDEPENDENT_CODE ON
)
