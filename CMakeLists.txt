cmake_minimum_required(VERSION 3.8)
project(color_detection)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Abhängigkeiten finden
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)

# Executable erstellen
add_executable(color_detector_node src/color_detection_node.cpp)

# Header-Dateien und Bibliotheken verknüpfen
target_include_directories(color_detector_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(color_detector_node rclcpp std_msgs sensor_msgs cv_bridge image_transport OpenCV)

# Install-Regeln (damit "ros2 run" den Node findet)
install(TARGETS
  color_detector_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
