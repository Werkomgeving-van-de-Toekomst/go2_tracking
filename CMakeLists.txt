cmake_minimum_required(VERSION 3.16)
project(sdk2_tracking)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Include directories for DDS and SDK
include_directories(/usr/local/include/ddscxx /usr/local/include/iceoryx/v2.0.2)

# Link libraries
link_libraries(unitree_sdk2 ddsc ddscxx rt pthread)

# UWB Subscriber - read UWB data
add_executable(uwb_subscriber src/uwb_subscriber.cpp)

# UWB Tracker - follow tag based on UWB data
add_executable(uwb_tracker src/uwb_tracker.cpp)
