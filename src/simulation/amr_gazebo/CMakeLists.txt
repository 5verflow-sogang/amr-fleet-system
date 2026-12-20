cmake_minimum_required(VERSION 3.8)
project(amr_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# 동적 장애물 이동 패턴 (amr_gazebo/obstacle_motion.py)과 노드, 화물 상자 배치 (amr_gazebo/cargo.py),
# 연구 2 RL 평가 환경 (amr_gazebo/rl_eval.py, rl_policies.py, scripts/rl_eval_node.py),
# 시뮬레이션 시계 발행 속도 줄이기 (amr_gazebo/clock_throttle.py, scripts/clock_throttle_node.py)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/dynamic_obstacles_node.py scripts/rl_eval_node.py scripts/clock_throttle_node.py scripts/bag_to_mp4.py
  DESTINATION lib/${PROJECT_NAME})

# 바퀴 joint_states 발행 속도 줄이기 (src/joint_state_throttle_node.cpp, 규칙 include/amr_gazebo/throttle.hpp)
add_executable(joint_state_throttle src/joint_state_throttle_node.cpp)
target_include_directories(joint_state_throttle PRIVATE include)
target_compile_features(joint_state_throttle PRIVATE cxx_std_17)
ament_target_dependencies(joint_state_throttle rclcpp sensor_msgs)
install(TARGETS joint_state_throttle DESTINATION lib/${PROJECT_NAME})

# Gazebo 시스템 플러그인 셋 (amr_robot_status는 아래). Gazebo 개발 헤더가 없는 곳(로봇만 빌드)에서는 건너뛴다
# - amr_guest_actor: 식당 손님 겉모습 actor를 손님 몸에 붙인다 (src/guest_actor_system.cpp, guest_look:=actor)
# - amr_fleet_handoff_system: 판 월드 겉모습 — 음식 주고받기·따라가는 카메라 (src/fleet_handoff_system.cpp,
#   규칙 include/amr_gazebo/handoff.hpp). world.launch.py realism:=handoff 또는 follow=<로봇>일 때만 월드에 실린다
find_package(ignition-gazebo6 QUIET)
find_package(ignition-plugin1 QUIET COMPONENTS register)
find_package(amr_msgs REQUIRED)
if(ignition-gazebo6_FOUND AND ignition-plugin1_FOUND)
  add_library(amr_guest_actor SHARED src/guest_actor_system.cpp)
  target_include_directories(amr_guest_actor PRIVATE include)
  target_compile_features(amr_guest_actor PRIVATE cxx_std_17)
  target_link_libraries(amr_guest_actor ignition-gazebo6::ignition-gazebo6 ignition-plugin1::register)
  add_library(amr_fleet_handoff_system SHARED src/fleet_handoff_system.cpp)
  target_include_directories(amr_fleet_handoff_system PRIVATE include)
  target_compile_features(amr_fleet_handoff_system PRIVATE cxx_std_17)
  target_link_libraries(amr_fleet_handoff_system ignition-gazebo6::ignition-gazebo6 ignition-plugin1::register)
  ament_target_dependencies(amr_fleet_handoff_system rclcpp amr_msgs nav_msgs)
  install(TARGETS amr_guest_actor amr_fleet_handoff_system LIBRARY DESTINATION lib)

  # 로봇 위 상태 표시: 관제 토픽 → 머리 위 화면·몸 LED·쟁반 불 (src/robot_status_system.cpp, robot_status:=true).
  # 시스템 하나가 모든 로봇을 맡는다 (rclcpp 노드 하나, 로봇별 프로세스 없음)
  find_package(yaml-cpp REQUIRED)
  add_library(amr_robot_status SHARED src/robot_status_system.cpp)
  target_include_directories(amr_robot_status PRIVATE include)
  target_compile_features(amr_robot_status PRIVATE cxx_std_17)
  target_link_libraries(amr_robot_status ignition-gazebo6::ignition-gazebo6 ignition-plugin1::register yaml-cpp)
  ament_target_dependencies(amr_robot_status rclcpp amr_msgs)
  install(TARGETS amr_robot_status LIBRARY DESTINATION lib)
else()
  message(STATUS "ignition-gazebo6 없음: Gazebo 시스템 플러그인(손님 actor·판 월드 겉모습)을 건너뛴다")
endif()

# OPTIONAL: 비어 있거나 없는 폴더는 건너뛴다
install(DIRECTORY launch config worlds models
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
  PATTERN ".gitkeep" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # TIMEOUT: 기본 60 s로는 CI(x86_64 runner)에서 넘는다 (dev 77개 48 s → 101개에서 60 s 초과, 12/20 #425)
  ament_add_pytest_test(test_obstacle_motion test/test_obstacle_motion.py TIMEOUT 180)
  ament_add_pytest_test(test_guest_facing test/test_guest_facing.py)
  ament_add_pytest_test(test_guest_actor test/test_guest_actor.py)
  ament_add_pytest_test(test_guest_routes test/test_guest_routes.py)
  ament_add_pytest_test(test_cargo test/test_cargo.py)
  ament_add_pytest_test(test_rl_eval test/test_rl_eval.py)
  ament_add_pytest_test(test_clock_throttle test/test_clock_throttle.py)
  ament_add_pytest_test(test_demo_cameras test/test_demo_cameras.py)
  ament_add_pytest_test(test_demo_video test/test_demo_video.py)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_pytest_test(test_realism_world test/test_realism_world.py)
  ament_add_pytest_test(test_handoff_story test/test_handoff_story.py)
  ament_add_gtest(test_actor_anim test/test_actor_anim.cpp)
  target_include_directories(test_actor_anim PRIVATE include)
  target_compile_features(test_actor_anim PRIVATE cxx_std_17)
  ament_add_gtest(test_handoff test/test_handoff.cpp)
  target_include_directories(test_handoff PRIVATE include)
  target_compile_features(test_handoff PRIVATE cxx_std_17)
  ament_add_gtest(test_throttle test/test_throttle.cpp)
  target_include_directories(test_throttle PRIVATE include)
  target_compile_features(test_throttle PRIVATE cxx_std_17)
  ament_add_gtest(test_robot_status_logic test/test_robot_status_logic.cpp)
  target_include_directories(test_robot_status_logic PRIVATE include)
  target_compile_features(test_robot_status_logic PRIVATE cxx_std_17)
  ament_add_pytest_test(test_status_textures test/test_status_textures.py)
endif()

ament_package()
