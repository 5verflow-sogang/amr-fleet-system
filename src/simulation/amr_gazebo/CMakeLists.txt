cmake_minimum_required(VERSION 3.8)
project(amr_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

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

# 식당 손님 겉모습: actor를 손님 몸에 붙이는 Gazebo 시스템 (src/guest_actor_system.cpp, guest_look:=actor).
# Gazebo 개발 헤더가 없는 곳(로봇만 빌드)에서는 건너뛴다
find_package(ignition-gazebo6 QUIET)
find_package(ignition-plugin1 QUIET COMPONENTS register)
if(ignition-gazebo6_FOUND AND ignition-plugin1_FOUND)
  add_library(amr_guest_actor SHARED src/guest_actor_system.cpp)
  target_compile_features(amr_guest_actor PRIVATE cxx_std_17)
  target_link_libraries(amr_guest_actor ignition-gazebo6::ignition-gazebo6 ignition-plugin1::register)
  install(TARGETS amr_guest_actor LIBRARY DESTINATION lib)
else()
  message(STATUS "ignition-gazebo6 없음: amr_guest_actor (손님 actor 시스템)를 건너뛴다")
endif()

# OPTIONAL: 비어 있거나 없는 폴더는 건너뛴다
install(DIRECTORY launch config worlds models
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
  PATTERN ".gitkeep" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_obstacle_motion test/test_obstacle_motion.py)
  ament_add_pytest_test(test_guest_facing test/test_guest_facing.py)
  ament_add_pytest_test(test_guest_actor test/test_guest_actor.py)
  ament_add_pytest_test(test_guest_routes test/test_guest_routes.py)
  ament_add_pytest_test(test_cargo test/test_cargo.py)
  ament_add_pytest_test(test_rl_eval test/test_rl_eval.py)
  ament_add_pytest_test(test_clock_throttle test/test_clock_throttle.py)
  ament_add_pytest_test(test_demo_cameras test/test_demo_cameras.py)
  ament_add_pytest_test(test_demo_video test/test_demo_video.py)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_throttle test/test_throttle.cpp)
  target_include_directories(test_throttle PRIVATE include)
  target_compile_features(test_throttle PRIVATE cxx_std_17)
endif()

ament_package()
