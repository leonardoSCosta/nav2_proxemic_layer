cmake_minimum_required(VERSION 3.8)
project(nav2_proxemic_layer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(people_msgs REQUIRED)
find_package(hri_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

set(PROXEMIC_DEPS
  rclcpp
  rclcpp_lifecycle
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  people_msgs
  hri_msgs
  pluginlib
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# Pure mathematical engine (fast, standalone unit-testable)
add_library(nav2_proxemic_layer_core SHARED
  src/proxemic_math.cpp
)
target_include_directories(nav2_proxemic_layer_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(nav2_proxemic_layer_core SYSTEM PUBLIC
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(nav2_proxemic_layer_core Eigen3::Eigen)

# Nav2 Costmap2D Layer Plugin
add_library(nav2_proxemic_layer_plugin SHARED
  src/proxemic_layer.cpp
)
target_include_directories(nav2_proxemic_layer_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(nav2_proxemic_layer_plugin nav2_proxemic_layer_core)
ament_target_dependencies(nav2_proxemic_layer_plugin ${PROXEMIC_DEPS})

pluginlib_export_plugin_description_file(nav2_costmap_2d proxemic_layer.xml)

install(TARGETS
  nav2_proxemic_layer_core
  nav2_proxemic_layer_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES proxemic_layer.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_proxemic_layer
    test/test_proxemic_layer.cpp
  )
  target_link_libraries(test_proxemic_layer
    nav2_proxemic_layer_core
    nav2_proxemic_layer_plugin
  )
  ament_target_dependencies(test_proxemic_layer ${PROXEMIC_DEPS})
endif()

ament_export_include_directories(include)
ament_export_libraries(nav2_proxemic_layer_core nav2_proxemic_layer_plugin)
ament_export_dependencies(${PROXEMIC_DEPS})
ament_package()

