cmake_minimum_required(VERSION 3.16)
project(aerial_contact_gazebo LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(aerial_contact_aero SHARED src/leaf_aerodynamics.cpp)
target_include_directories(aerial_contact_aero
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_link_libraries(aerial_contact_aero
  PRIVATE
    gz-sim8::gz-sim8
    gz-plugin2::register)
target_compile_options(aerial_contact_aero PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS aerial_contact_aero
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_aero_model test/test_aero_model.cpp)
  target_include_directories(test_aero_model PRIVATE include)
endif()

ament_package()
