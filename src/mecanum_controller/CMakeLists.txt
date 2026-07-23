cmake_minimum_required(VERSION 3.8)
project(mecanum_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(GPIOD_CXX REQUIRED libgpiodcxx)

find_library(GPIOD_LIB gpiod REQUIRED)
find_library(LGPIO_LIB lgpio REQUIRED)


add_executable(mecanum_motor_node src/mecanum_motor_center.cpp)
ament_target_dependencies(mecanum_motor_node rclcpp geometry_msgs std_msgs sensor_msgs)
target_include_directories(mecanum_motor_node SYSTEM PUBLIC ${GPIOD_CXX_INCLUDE_DIRS})
target_link_libraries(mecanum_motor_node 
  ${GPIOD_CXX_LIBRARIES}
  ${LGPIO_LIB} 
)

add_executable(wheel_encoder_node src/wheel_encoder_publisher.cpp)
ament_target_dependencies(wheel_encoder_node rclcpp geometry_msgs sensor_msgs nav_msgs tf2_geometry_msgs)
target_include_directories(wheel_encoder_node SYSTEM PUBLIC ${GPIOD_CXX_INCLUDE_DIRS})
target_link_libraries(wheel_encoder_node ${GPIOD_CXX_LIBRARIES})

add_executable(unified_mecanum_controller src/unified_mecanum_controller.cpp)
ament_target_dependencies(unified_mecanum_controller rclcpp sensor_msgs geometry_msgs nav_msgs)
target_include_directories(unified_mecanum_controller SYSTEM PUBLIC ${GPIOD_CXX_INCLUDE_DIRS})
target_link_libraries(unified_mecanum_controller
  ${LGPIO_LIB}
  ${GPIOD_CXX_LIBRARIES}
)

add_executable(distance_cmd_controller src/distance_cmd_controller.cpp)
ament_target_dependencies(distance_cmd_controller rclcpp sensor_msgs geometry_msgs std_srvs)


install(TARGETS
  unified_mecanum_controller  
  mecanum_motor_node
  wheel_encoder_node
  distance_cmd_controller
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()