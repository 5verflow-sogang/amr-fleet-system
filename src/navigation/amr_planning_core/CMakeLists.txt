cmake_minimum_required(VERSION 3.8)
project(amr_planning_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# amr_nav2_plugins가 이 정적 라이브러리를 공유 라이브러리(플러그인)에 링크한다 -
# PIC 없이 빌드하면 "can not be used when making a shared object"로 링크가 깨진다.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME}
  src/grid.cpp
  src/astar.cpp
  src/path_smoothing.cpp
  src/dwa.cpp
  src/passing.cpp
  src/escape.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_astar test/test_astar.cpp)
  target_link_libraries(test_astar ${PROJECT_NAME})
  ament_add_gtest(test_path_smoothing test/test_path_smoothing.cpp)
  target_link_libraries(test_path_smoothing ${PROJECT_NAME})
  ament_add_gtest(test_dwa test/test_dwa.cpp)
  target_link_libraries(test_dwa ${PROJECT_NAME})
  ament_add_gtest(test_passing test/test_passing.cpp)
  target_link_libraries(test_passing ${PROJECT_NAME})
  ament_add_gtest(test_escape test/test_escape.cpp)
  target_link_libraries(test_escape ${PROJECT_NAME})
endif()

ament_package()
