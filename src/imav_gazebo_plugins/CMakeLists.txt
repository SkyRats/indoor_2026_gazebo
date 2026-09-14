cmake_minimum_required(VERSION 3.8)
project(imav_gazebo_plugins)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Aciona a plataforma de pouso movel (models/landing_platform).
add_library(MovingPlatformPlugin SHARED src/moving_platform_plugin.cc)
target_include_directories(MovingPlatformPlugin PUBLIC ${GAZEBO_INCLUDE_DIRS})
target_link_directories(MovingPlatformPlugin PUBLIC ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(MovingPlatformPlugin ${GAZEBO_LIBRARIES})

# Desprende fisicamente o cone quando o contrato ROS do atuador e acionado.
add_library(PayloadReleasePlugin SHARED src/payload_release_plugin.cc)
target_include_directories(PayloadReleasePlugin PUBLIC ${GAZEBO_INCLUDE_DIRS})
target_link_directories(PayloadReleasePlugin PUBLIC ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(PayloadReleasePlugin ${GAZEBO_LIBRARIES})
ament_target_dependencies(PayloadReleasePlugin gazebo_ros rclcpp std_msgs std_srvs)

install(TARGETS MovingPlatformPlugin PayloadReleasePlugin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

# poe o lib/ do pacote no GAZEBO_PLUGIN_PATH ao dar source no install/
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

ament_package()
