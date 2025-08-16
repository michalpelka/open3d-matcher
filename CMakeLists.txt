cmake_minimum_required(VERSION 3.15)
project(global_registration_cpp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# open3d
set(Open3D_DIR /home/michal/Downloads/open3d-devel-linux-x86_64-cxx11-abi-0.19.0/lib/cmake/Open3D)
find_package(Open3D REQUIRED)

#liblaszip
add_subdirectory(3rdparty/LASzip/)


add_executable(global_registration global_registration.cpp utils.cpp)
target_link_libraries(global_registration PRIVATE Open3D::Open3D laszip)
add_executable(global_registration_laz global_registration_laz.cpp utils.cpp)
target_link_libraries(global_registration_laz PRIVATE Open3D::Open3D laszip)