cmake_minimum_required(VERSION 3.8)
project(ffw_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(xtensor REQUIRED)
find_package(xsimd REQUIRED)

add_library(is_path_length_under_plugin SHARED
  src/is_path_length_under.cpp
)

target_include_directories(is_path_length_under_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(is_path_length_under_plugin
  behaviortree_cpp
  nav_msgs
  geometry_msgs
  rclcpp
)

install(TARGETS is_path_length_under_plugin
  EXPORT export_is_path_length_under_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  launch
  rviz
  config
  maps
  DESTINATION share/${PROJECT_NAME}
)

target_compile_definitions(is_path_length_under_plugin PRIVATE BT_PLUGIN_EXPORT)

ament_export_libraries(is_path_length_under_plugin)
ament_export_dependencies(behaviortree_cpp nav_msgs geometry_msgs rclcpp)

# The Omni profile uses this critic to align with the complete navigation goal.
add_library(final_goal_heading_critic SHARED src/final_goal_heading_critic.cpp)
target_compile_features(final_goal_heading_critic PUBLIC cxx_std_17)
target_include_directories(final_goal_heading_critic PRIVATE include)
# Match the tensor ABI of the installed Jazzy MPPI controller on ARM64.
target_compile_definitions(final_goal_heading_critic PUBLIC XTENSOR_ENABLE_XSIMD XTENSOR_USE_XSIMD)
target_link_libraries(final_goal_heading_critic xtensor xtensor::use_xsimd)
ament_target_dependencies(final_goal_heading_critic nav2_mppi_controller pluginlib rclcpp)
pluginlib_export_plugin_description_file(nav2_mppi_controller mppi_critics.xml)
install(TARGETS final_goal_heading_critic LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_final_goal_heading_critic test/test_final_goal_heading_critic.cpp)
  target_compile_features(test_final_goal_heading_critic PRIVATE cxx_std_17)
  target_include_directories(test_final_goal_heading_critic PRIVATE include)
  target_link_libraries(test_final_goal_heading_critic final_goal_heading_critic)
  ament_target_dependencies(test_final_goal_heading_critic nav2_mppi_controller pluginlib)
  add_test(NAME final_goal_heading COMMAND test_final_goal_heading_critic)
endif()

ament_package()
