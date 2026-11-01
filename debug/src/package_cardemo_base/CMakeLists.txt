cmake_minimum_required(VERSION 3.16)
project(package_cardemo_base LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

add_executable(base
  app/base_node.cc
  src/manager/master_manager.cc
  src/task/task_base.cc
  src/task/task_manager.cc
  src/task/base_task.cc
  src/parser/base_task_parser.cc
  src/param/base_task_config.cc
  src/drivers/base_task_serial.cc
)

target_include_directories(base PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(base Threads::Threads)

ament_target_dependencies(base
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  builtin_interfaces
)

install(TARGETS base DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES package_info.yaml README.md README_en.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_package()
