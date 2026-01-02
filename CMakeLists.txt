cmake_minimum_required(VERSION 3.10)
project(KalmanFusion)

# 1. Set C++ standard
set(CMAKE_CXX_STANDARD 14)

# 2. Find Eigen (Ubuntu's default location)
include_directories(/usr/include/eigen3)

# 3. Tell CMake where YOUR header files are
include_directories(include)

# 4. Create the executable from your main file
add_executable(main 
                src/main.cpp
                src/DataLoader.cpp
                src/KalmanFilter.cpp)