cmake_minimum_required(VERSION 3.16)
project(piper_rviz_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(${PROJECT_NAME} SHARED
  src/step_response_panel.hpp
  src/step_response_panel.cpp
  src/response_plot.hpp
  src/response_plot.cpp
)
target_link_libraries(${PROJECT_NAME}
  rclcpp::rclcpp
  rviz_common::rviz_common
  pluginlib::pluginlib
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  Qt5::Widgets
)
# rviz_common headers use Qt "signals"/"slots" keywords
target_compile_definitions(${PROJECT_NAME} PRIVATE QT_NO_KEYWORDS)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

ament_export_libraries(${PROJECT_NAME})
ament_package()
