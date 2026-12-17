cmake_minimum_required(VERSION 3.8)
project(go2_elrs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(crsf_decoder src/crsf_decoder.cpp)
target_include_directories(crsf_decoder PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(crsf_receiver_node
  src/main.cpp
  src/crsf_receiver_node.cpp
)
target_include_directories(crsf_receiver_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(crsf_receiver_node rclcpp geometry_msgs std_msgs)
target_link_libraries(crsf_receiver_node crsf_decoder)

install(TARGETS crsf_decoder crsf_receiver_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_crsf_decoder test/test_crsf_decoder.cpp)
  target_link_libraries(test_crsf_decoder crsf_decoder)
  ament_add_gtest(test_channel_mapping test/test_channel_mapping.cpp)
  target_include_directories(test_channel_mapping PRIVATE include)
endif()

ament_package()
