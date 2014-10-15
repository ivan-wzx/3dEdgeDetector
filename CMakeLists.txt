#Project
cmake_minimum_required(VERSION 2.4)
project(3dEdgeDetector)

set(CMAKE_MODULE_PATH cmake)
find_package(Eigen3 REQUIRED)

find_package(OpenMP REQUIRED)
if (OPENMP_FOUND)
	set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
	set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

find_package(PCL 1.2 REQUIRED)

# Include directories
include_directories(include ${PCL_INCLUDE_DIRS})

link_directories(${PCL_LIBRARY_DIRS})

add_definitions(${PCL_DEFINITIONS})

# Flags
set(CMAKE_CXX_FLAGS_RELEASE "-Wall -O3 -msse4.2")
set(CMAKE_BUILD_TYPE Release)
#set(CMAKE_BUILD_TYPE Debug)

# Output directories
set(EXECUTABLE_OUTPUT_PATH bin)

# pc_edge_detector
file(GLOB PCED_SRC_FILES "*.cpp")
add_executable(pced ${PCED_SRC_FILES})
target_link_libraries(pced ${PCL_LIBRARIES})

