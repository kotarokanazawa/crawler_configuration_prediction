cmake_minimum_required(VERSION 3.8)
project(crawler_configuration_prediction)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(OpenMP)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PolynomialTerm.msg"
  "msg/Polynomial.msg"
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(polynomial_fitting src/Regression/PolynomialFitting.cpp)
target_include_directories(polynomial_fitting PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(polynomial_fitting grid_map_core)
target_link_libraries(polynomial_fitting Eigen3::Eigen)

add_library(terrain_patch_evaluator src/Costmap/terrain_patch_evaluator.cpp)
target_include_directories(terrain_patch_evaluator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
ament_target_dependencies(terrain_patch_evaluator
  rclcpp grid_map_core grid_map_msgs grid_map_ros geometry_msgs sensor_msgs
  tf2 tf2_geometry_msgs tf2_ros visualization_msgs)
target_link_libraries(terrain_patch_evaluator
  polynomial_fitting Eigen3::Eigen ${PCL_LIBRARIES}
  ${cpp_typesupport_target})
if(OpenMP_CXX_FOUND)
  target_link_libraries(terrain_patch_evaluator OpenMP::OpenMP_CXX)
endif()

add_library(rviz_visualization src/visualization/rviz_visualization.cpp)
target_include_directories(rviz_visualization PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(rviz_visualization
  rclcpp geometry_msgs tf2 tf2_geometry_msgs visualization_msgs)

add_executable(gridmap_publisher src/Simulation/gridmap_publisher.cpp)
target_include_directories(gridmap_publisher PRIVATE ${PCL_INCLUDE_DIRS})
ament_target_dependencies(gridmap_publisher
  rclcpp grid_map_core grid_map_msgs grid_map_ros pcl_conversions sensor_msgs
  std_srvs tf2_ros tf2_sensor_msgs)
target_link_libraries(gridmap_publisher ${PCL_LIBRARIES})

add_executable(global_costmap_builder
  src/Costmap/global_costmap_builder.cpp
  src/Costmap/global_costmap_builder_main.cpp)
target_include_directories(global_costmap_builder PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(global_costmap_builder
  rclcpp grid_map_core grid_map_msgs grid_map_ros geometry_msgs nav_msgs
  pcl_conversions pcl_ros sensor_msgs std_msgs std_srvs tf2 tf2_geometry_msgs
  tf2_ros visualization_msgs)
target_link_libraries(global_costmap_builder
  terrain_patch_evaluator polynomial_fitting Eigen3::Eigen
  ${OpenCV_LIBRARIES} ${cpp_typesupport_target})
if(OpenMP_CXX_FOUND)
  target_link_libraries(global_costmap_builder OpenMP::OpenMP_CXX)
endif()

add_executable(lattice_astar src/PathPlanner/lattice_astar.cpp)
ament_target_dependencies(lattice_astar
  rclcpp rcl_interfaces grid_map_core grid_map_msgs grid_map_ros geometry_msgs
  nav_msgs std_msgs tf2 visualization_msgs)

add_executable(terrain_polynomial
  src/terrain_polynomial/terrain_polynomial_class.cpp)
target_include_directories(terrain_polynomial PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(terrain_polynomial
  rclcpp grid_map_core grid_map_msgs grid_map_ros geometry_msgs sensor_msgs
  std_msgs tf2 tf2_geometry_msgs tf2_ros visualization_msgs)
target_link_libraries(terrain_polynomial
  rviz_visualization polynomial_fitting Eigen3::Eigen
  ${cpp_typesupport_target})

add_executable(twist_based_2d_nav_goal src/twistbased2dnavgoal.cpp)
ament_target_dependencies(twist_based_2d_nav_goal
  rclcpp geometry_msgs tf2 tf2_geometry_msgs tf2_ros)

install(TARGETS polynomial_fitting terrain_patch_evaluator
  rviz_visualization
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS gridmap_publisher global_costmap_builder lattice_astar
  terrain_polynomial twist_based_2d_nav_goal
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch pcd xacro DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
