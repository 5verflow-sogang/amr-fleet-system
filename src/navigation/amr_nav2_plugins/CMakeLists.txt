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
# LaneCostLayer: 마스크 yaml 읽기(nav2_map_server와 같은 yaml-cpp), package:// 경로 풀기
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)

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

add_library(escape_planner SHARED
  src/escape_planner.cpp
)
target_include_directories(escape_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(escape_planner amr_planning_core::amr_planning_core)
ament_target_dependencies(escape_planner ${dependencies})

add_library(fleet_peer_layer SHARED
  src/fleet_peer_layer.cpp
)
target_include_directories(fleet_peer_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(fleet_peer_layer ${dependencies})

# 식당 길 비용 층 (전역 costmap, 12/3 길 지도): 마스크 읽기·max 결합은 ROS 비의존 lane_mask, 층은 lane_cost_layer
add_library(lane_mask SHARED
  src/lane_mask.cpp
)
target_include_directories(lane_mask PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(lane_mask yaml-cpp)
ament_target_dependencies(lane_mask nav2_costmap_2d)

add_library(lane_cost_layer SHARED
  src/lane_cost_layer.cpp
)
target_include_directories(lane_cost_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(lane_cost_layer lane_mask)
ament_target_dependencies(lane_cost_layer ${dependencies} ament_index_cpp)

# 손님 = 사람 + 개인 공간 (식당 로컬·전역 costmap, amr_bringup nav2_profile.py). 계산은 people.hpp
add_library(people_layer SHARED
  src/people_layer.cpp
)
target_include_directories(people_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(people_layer ${dependencies})

# 안전 노드 진행 경로 판정(collision.path_hazard stopping_band)의 C++ 판 - ROS 비의존, critic과 gtest가 같이 쓴다
add_library(safety_band SHARED
  src/safety_band.cpp
)
target_include_directories(safety_band PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Nav2 nav2_mppi_controller 1.1.20 CMakeLists와 같은 SIMD 옵션 - x86은 AVX2(정렬 32)·FMA, AVX-512는 끔.
# arm은 이 옵션이 없고 NEON이 이미 정렬 32. 안 붙이면 x86(CI·GCP)은 SSE 정렬 16이라 텐서 타입이 Nav2 바이너리와 달라진다
# (6034acab와 같은 고침 - 이 갈래에는 빠져 12/5 GCP 이미지 빌드가 static_assert로 실패했다)
include(CheckCXXCompilerFlag)
set(MPPI_SIMD_OPTIONS "")
foreach(_flag -mno-avx512f -msse4.2 -mavx2 -mfma)
  string(MAKE_C_IDENTIFIER "HAS${_flag}" _var)
  check_cxx_compiler_flag("${_flag}" ${_var})
  if(${_var})
    list(APPEND MPPI_SIMD_OPTIONS ${_flag})
  endif()
endforeach()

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
target_compile_options(safety_band_critic PRIVATE -O2 ${MPPI_SIMD_OPTIONS})
ament_target_dependencies(safety_band_critic
  rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_costmap_2d nav2_mppi_controller sensor_msgs tf2 tf2_ros
  geometry_msgs)

# MPPI critic: Humble ObstaclesCritic과 같은 비용, 몸 모양(consider_footprint) 검사만 할당 없이 (식당 critics 목록)
add_library(footprint_obstacles_critic SHARED
  src/footprint_obstacles_critic.cpp
  src/footprint_cost.cpp
)
target_include_directories(footprint_obstacles_critic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# safety_band_critic과 같은 이유: 텐서 할당자 타입을 libmppi_critics.so에 맞추고, 빌드 종류와 상관없이 최적화
target_link_libraries(footprint_obstacles_critic xtensor xtensor::use_xsimd)
target_compile_options(footprint_obstacles_critic PRIVATE -O2 ${MPPI_SIMD_OPTIONS})
# 비용 계산(score)은 Nav2 nav2_mppi_controller 1.1.20 CMakeLists와 같은 옵션 - 같은 식이 같은 반올림을 내게
# (몸 둘레 칸 footprint_cost.cpp는 nav2_costmap_2d처럼 빠른 수학 없이 -O2 그대로)
set_source_files_properties(src/footprint_obstacles_critic.cpp PROPERTIES
  COMPILE_OPTIONS "-O3;-finline-limit=10000000;-ffp-contract=fast;-ffast-math;-mtune=generic")
ament_target_dependencies(footprint_obstacles_critic
  rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_costmap_2d nav2_util nav2_mppi_controller geometry_msgs)

pluginlib_export_plugin_description_file(nav2_core plugins.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d layers.xml)
pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS waypoint dwa_controller plan_path astar_planner escape_planner fleet_peer_layer people_layer safety_band safety_band_critic
    footprint_obstacles_critic lane_mask lane_cost_layer
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(include)
ament_export_libraries(waypoint dwa_controller plan_path astar_planner escape_planner fleet_peer_layer people_layer safety_band safety_band_critic
  footprint_obstacles_critic lane_mask lane_cost_layer)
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

  # 사람 층: 고르기(로봇 자리·유령·오래된 트랙·가구)와 칠하기(정지·움직임·손님 옆 0.65 m 틈)를 실제 Costmap2D에
  ament_add_gtest(test_people_layer test/test_people_layer.cpp)
  target_include_directories(test_people_layer PRIVATE include)
  ament_target_dependencies(test_people_layer nav2_costmap_2d geometry_msgs)

  # Python 판정(amr_perception_core collision.path_hazard)과 같은 결과인지: 그쪽이 만든 시험 벡터를 그대로 읽는다
  find_package(nlohmann_json REQUIRED)
  ament_add_gtest(test_safety_band test/test_safety_band.cpp)
  target_link_libraries(test_safety_band safety_band nlohmann_json::nlohmann_json)
  target_compile_definitions(test_safety_band PRIVATE
    SAFETY_BAND_VECTORS="${CMAKE_CURRENT_SOURCE_DIR}/../../perception/amr_perception_core/test/data/path_hazard_band_vectors.json")

  ament_add_gtest(test_plugin_loadable test/test_plugin_loadable.cpp)
  target_link_libraries(test_plugin_loadable dwa_controller astar_planner escape_planner fleet_peer_layer people_layer safety_band_critic
    lane_cost_layer xtensor xtensor::use_xsimd)
  target_compile_options(test_plugin_loadable PRIVATE ${MPPI_SIMD_OPTIONS})
  ament_target_dependencies(test_plugin_loadable pluginlib nav2_core nav2_costmap_2d nav2_mppi_controller)

  # FootprintObstaclesCritic이 Nav2 ObstaclesCritic과 비트 단위로 같은 비용인지 (식당 정답 지도 + 좁은 통로 궤적)
  ament_add_gtest(test_footprint_obstacles_critic test/test_footprint_obstacles_critic.cpp TIMEOUT 300)
  target_include_directories(test_footprint_obstacles_critic PRIVATE include)
  target_link_libraries(test_footprint_obstacles_critic footprint_obstacles_critic xtensor xtensor::use_xsimd)
  target_compile_options(test_footprint_obstacles_critic PRIVATE -O2 ${MPPI_SIMD_OPTIONS})
  target_compile_definitions(test_footprint_obstacles_critic PRIVATE
    RESTAURANT_MAP_PGM="${CMAKE_CURRENT_SOURCE_DIR}/../../localization/amr_mapping/maps/restaurant_gt.pgm")
  ament_target_dependencies(test_footprint_obstacles_critic
    rclcpp rclcpp_lifecycle pluginlib nav2_costmap_2d nav2_util nav2_mppi_controller geometry_msgs)

  # 식당 길 비용 층: 마스크 읽기·max 결합·lethal 안 씀 + LayeredCostmap 안에서 얹기 (저장소 식당 마스크도 읽는다)
  ament_add_gtest(test_lane_cost_layer test/test_lane_cost_layer.cpp)
  target_link_libraries(test_lane_cost_layer lane_cost_layer lane_mask)
  target_compile_definitions(test_lane_cost_layer PRIVATE
    RESTAURANT_LANE_MASK_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../../bringup/amr_bringup/lanes/restaurant_lane_mask.yaml")
  ament_target_dependencies(test_lane_cost_layer rclcpp nav2_costmap_2d nav2_util tf2_ros)

  # MPPI 제어 한 주기 계산 시간 벤치 (Gazebo 없이, 식당 지도·고정 경로·가짜 odom/scan). 설치하지 않는다 -
  # tools/dev/mppi_cycle_bench.py가 식당 프로필 yaml을 만들어 build 폴더의 실행 파일을 변형별로 부른다.
  # 컨트롤러·critic은 pluginlib로 읽어 설치된 nav2_mppi_controller·이 패키지 critic을 그대로 잰다
  add_executable(mppi_cycle_bench test/bench/mppi_cycle_bench.cpp)
  target_compile_options(mppi_cycle_bench PRIVATE -O2)
  ament_target_dependencies(mppi_cycle_bench
    rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_costmap_2d nav_msgs sensor_msgs geometry_msgs tf2 tf2_ros)
endif()

ament_package()
