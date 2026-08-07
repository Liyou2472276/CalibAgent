cmake_minimum_required(VERSION 3.5)
project(calibagent_go2_watchdog)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)

find_package(ament_cmake REQUIRED)
find_package(calibagent_p8_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(p8_watchdog_relay
  src/watchdog_node.cpp
  src/vendor_command_relay.cpp
  src/generic_twist_vendor_adapter.cpp
)
target_include_directories(p8_watchdog_relay PUBLIC include)
ament_target_dependencies(p8_watchdog_relay calibagent_p8_msgs geometry_msgs rclcpp)

option(CALIBAGENT_ENABLE_UNITREE_VENDOR_ADAPTER "Build a pinned Unitree bridge adapter" OFF)
if(CALIBAGENT_ENABLE_UNITREE_VENDOR_ADAPTER)
  find_package(unitree_api REQUIRED)
  target_sources(p8_watchdog_relay PRIVATE src/unitree_vendor_adapter.cpp)
  target_compile_definitions(p8_watchdog_relay PRIVATE CALIBAGENT_HAS_UNITREE_VENDOR_ADAPTER=1)
  ament_target_dependencies(p8_watchdog_relay unitree_api)
endif()

install(TARGETS p8_watchdog_relay DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_watchdog_core test/test_watchdog_core.cpp)
  target_include_directories(test_watchdog_core PUBLIC include)
endif()

ament_package()
