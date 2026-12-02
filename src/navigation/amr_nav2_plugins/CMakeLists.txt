cmake_minimum_required(VERSION 3.8)
project(amr_nav2_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# tracetools가 두 경로에 있다(/opt/ros/humble/lib, docker/scripts/build_tracetools.sh가
# LTTng를 넣어 다시 빌드한 /opt/tracing_ws/install) - 이 패키지가 그 둘을 모두 요구하는
# 의존성(nav2_core 등은 원본, amr_msgs는 새로 빌드되며 오버레이 경로로 풀린다)을 같이
# 링크해서 CMake가 build-tree RPATH 순서를 못 정한다("cycle in the constraint graph").
# install RPATH(고정된 가장 짧은 경로 집합)를 build에도 그대로 쓰게 하면 그 순서 계산을
# 안 거친다.
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)

find_package(ament_cmake REQUIRED)
find_package(amr_planning_core REQUIRED)
find_package(amr_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(sensor_msgs REQUIRED)
# nav2_mppi_controller(Humble 1.1.20 바이너리)는 xtensor를 xsimd로 빌드했다 - critic이 읽는 텐서 타입이 같아야 한다
find_package(xtensor REQUIRED)

set(dependencies
  amr_msgs
  rclcpp
  rclcpp_lifecycle
  pluginlib
  nav2_core
  nav2_costmap_2d
  nav2_util
  tf2
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
  nav_msgs
  std_msgs
)

add_library(waypoint SHARED
  src/waypoint.cpp
)
target_include_directories(waypoint PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(waypoint geometry_msgs nav_msgs)

add_library(dwa_controller SHARED
  src/dwa_controller.cpp
)
target_include_directories(dwa_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(dwa_controller
  waypoint
  amr_planning_core::amr_planning_core
)
ament_target_dependencies(dwa_controller ${dependencies})

add_library(plan_path SHARED
  src/plan_path.cpp
)
target_include_directories(plan_path PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(plan_path amr_planning_core::amr_planning_core)
ament_target_dependencies(plan_path builtin_interfaces geometry_msgs nav_msgs)

add_library(astar_planner SHARED
  src/astar_planner.cpp
)
target_include_directories(astar_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(astar_planner
  plan_path
  amr_planning_core::amr_planning_core
)
ament_target_dependencies(astar_planner ${dependencies})

add_library(fleet_peer_layer SHARED
  src/fleet_peer_layer.cpp
)
target_include_directories(fleet_peer_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(fleet_peer_layer ${dependencies})

# 안전 노드 진행 경로 판정(collision.path_hazard stopping_band)의 C++ 판 - ROS 비의존, critic과 gtest가 같이 쓴다
add_library(safety_band SHARED
  src/safety_band.cpp
)
target_include_directories(safety_band PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# MPPI critic: 안전 노드가 막을 궤적에 비용 (식당 critics 목록, amr_bringup nav2_profile.py)
add_library(safety_band_critic SHARED
  src/safety_band_critic.cpp
)
target_include_directories(safety_band_critic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# xtensor::use_xsimd = XTENSOR_USE_XSIMD (할당자 xsimd::aligned_allocator<float, 32>, libmppi_critics.so와 같은 타입).
# xtensor::optimize(-march=native)는 넣지 않는다 - 타입은 정의 매크로만으로 같아지고, 빌드한 기계 전용 명령이 섞이지 않게
target_link_libraries(safety_band_critic safety_band xtensor xtensor::use_xsimd)
# critic은 매 주기 샘플 2000 × 스텝 × 점 × 시각을 돈다. 빌드 종류를 안 줘도(-O 없음) 최적화한다
# (nav2_mppi_controller도 자기 CMakeLists에서 -O3를 강제한다)
target_compile_options(safety_band PRIVATE -O2)
target_compile_options(safety_band_critic PRIVATE -O2)
ament_target_dependencies(safety_band_critic
  rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_costmap_2d nav2_mppi_controller sensor_msgs tf2 tf2_ros
  geometry_msgs)

pluginlib_export_plugin_description_file(nav2_core plugins.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d layers.xml)
pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS waypoint dwa_controller plan_path astar_planner fleet_peer_layer safety_band safety_band_critic
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(include)
ament_export_libraries(waypoint dwa_controller plan_path astar_planner fleet_peer_layer safety_band safety_band_critic)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(${dependencies} amr_planning_core)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_waypoint test/test_waypoint.cpp)
  target_link_libraries(test_waypoint waypoint)

  ament_add_gtest(test_obstacles test/test_obstacles.cpp)
  target_include_directories(test_obstacles PRIVATE include)
  target_link_libraries(test_obstacles amr_planning_core::amr_planning_core)
  ament_target_dependencies(test_obstacles amr_msgs)

  ament_add_gtest(test_avoid_mode test/test_avoid_mode.cpp)
  target_include_directories(test_avoid_mode PRIVATE include)

  ament_add_gtest(test_speed_limit test/test_speed_limit.cpp)
  target_include_directories(test_speed_limit PRIVATE include)

  ament_add_gtest(test_plan_path test/test_plan_path.cpp)
  target_link_libraries(test_plan_path plan_path)
  ament_target_dependencies(test_plan_path tf2 tf2_geometry_msgs)

  ament_add_gtest(test_fleet_peers test/test_fleet_peers.cpp)
  target_include_directories(test_fleet_peers PRIVATE include)

  # Python 판정(amr_perception_core collision.path_hazard)과 같은 결과인지: 그쪽이 만든 시험 벡터를 그대로 읽는다
  find_package(nlohmann_json REQUIRED)
  ament_add_gtest(test_safety_band test/test_safety_band.cpp)
  target_link_libraries(test_safety_band safety_band nlohmann_json::nlohmann_json)
  target_compile_definitions(test_safety_band PRIVATE
    SAFETY_BAND_VECTORS="${CMAKE_CURRENT_SOURCE_DIR}/../../perception/amr_perception_core/test/data/path_hazard_band_vectors.json")

  ament_add_gtest(test_plugin_loadable test/test_plugin_loadable.cpp)
  target_link_libraries(test_plugin_loadable dwa_controller astar_planner fleet_peer_layer safety_band_critic
    xtensor xtensor::use_xsimd)
  ament_target_dependencies(test_plugin_loadable pluginlib nav2_core nav2_costmap_2d nav2_mppi_controller)
endif()

ament_package()
