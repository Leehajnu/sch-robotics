cmake_minimum_required(VERSION 3.8)
project(cone_drive)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(cone_driver
  src/main.cpp
  src/cone_drive.cpp
)

target_include_directories(cone_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(cone_driver
  rclcpp
  sensor_msgs
  geometry_msgs
)

install(TARGETS
  cone_driver
  DESTINATION lib/${PROJECT_NAME}
)

install(CODE "execute_process(
  COMMAND ${CMAKE_COMMAND} -E create_symlink cone_driver
  \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/cone_drive\"
)")

install(DIRECTORY
  include/
  DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_lint_copyright_FOUND TRUE)
  set(ament_lint_cmake_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()