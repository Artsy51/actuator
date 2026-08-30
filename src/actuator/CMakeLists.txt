cmake_minimum_required(VERSION 3.5)
project(actuator)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(actuator_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

include_directories(
  include
  library
)

# 测试可执行文件
add_executable(test_node src/test.cpp)
ament_target_dependencies(test_node rclcpp std_msgs geometry_msgs actuator_msgs ament_index_cpp)
target_link_libraries(test_node yaml-cpp)

# 主控制节点可执行文件
add_executable(actuator_node src/actuator_node.cpp)
ament_target_dependencies(actuator_node rclcpp std_msgs geometry_msgs actuator_msgs ament_index_cpp)
target_link_libraries(actuator_node yaml-cpp ${CMAKE_CURRENT_SOURCE_DIR}/library/can/libusb_can.so)
set_target_properties(actuator_node PROPERTIES
  INSTALL_RPATH "$ORIGIN"
  BUILD_WITH_INSTALL_RPATH TRUE
)

# 安装共享库到可执行文件同目录
install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/library/can/libusb_can.so
  DESTINATION lib/${PROJECT_NAME}
)

# 安装可执行文件
install(TARGETS test_node actuator_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装配置文件到包路径
install(
  FILES config.yaml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
