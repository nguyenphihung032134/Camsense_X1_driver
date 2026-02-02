cmake_minimum_required(VERSION 3.8)
project(camsense_x1)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ================= Dependencies =================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)

# ================= Include =================
include_directories(
  include
)

# ================= Node =================
add_executable(camsense_x1_node
  src/camsense_x1_node.cpp
  src/main.cpp
)


ament_target_dependencies(camsense_x1_node
  rclcpp
  sensor_msgs
  Boost
)

# ================= Install =================
install(TARGETS
  camsense_x1_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

# ================= Testing =================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()