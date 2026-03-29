cmake_minimum_required(VERSION 3.8)
project(bt_logic)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(behaviortree_cpp_DIR "/home/perry_lin/workplace/vcpkg/packages/behaviortree-cpp_x64-linux/share/behaviortree_cpp/")
# include_directories("/home/perry_lin/workplace/vcpkg/installed/x64-linux/include")
# link_directories("/home/perry_lin/workplace/vcpkg/installed/x64-linux/lib")
# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
include_directories(include)
add_executable(bt_logic_node 
	src/bt_main.cpp
	src/actions/nav2_client.cpp
)
ament_target_dependencies(bt_logic_node rclcpp behaviortree_cpp geometry_msgs)
install(TARGETS
  bt_logic_node
  DESTINATION lib/${PROJECT_NAME}
)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
