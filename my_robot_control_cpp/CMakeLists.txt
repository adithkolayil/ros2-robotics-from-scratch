cmake_minimum_required(VERSION 3.8)
project(my_robot_control_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# 1) Library with YOUR algorithm code (no ROS inside -> easy to test)
add_library(${PROJECT_NAME}_core
  src/pid.cpp
  src/go_to_goal_math.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)

# 2) The ROS node, linked against the library
add_executable(go_to_goal_cpp src/go_to_goal_node.cpp)
target_link_libraries(go_to_goal_cpp ${PROJECT_NAME}_core)
ament_target_dependencies(go_to_goal_cpp rclcpp geometry_msgs nav_msgs)

install(TARGETS go_to_goal_cpp DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

# 3) Unit tests (GoogleTest)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pid test/test_pid.cpp)
  target_link_libraries(test_pid ${PROJECT_NAME}_core)
  ament_add_gtest(test_go_to_goal_math test/test_go_to_goal_math.cpp)
  target_link_libraries(test_go_to_goal_math ${PROJECT_NAME}_core)
endif()

ament_package()
