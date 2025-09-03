cmake_minimum_required(VERSION 3.10)
project(PCLUtils)

find_package(PCL REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Cleaners
add_executable(cluster_cleaner cleaners/cluster_cleaner.cpp)
target_link_libraries(cluster_cleaner ${PCL_LIBRARIES})

# Filters
add_executable(box_filter filters/box_filter.cpp)
target_link_libraries(box_filter ${PCL_LIBRARIES})