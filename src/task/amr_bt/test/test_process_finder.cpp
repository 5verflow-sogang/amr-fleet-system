// 굳은 Nav2 컨테이너 찾기 (process_finder.hpp): 가짜 /proc 폴더로 인자 토큰 맞춤을 본다
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "amr_bt/process_finder.hpp"

namespace fs = std::filesystem;
using amr_bt::find_processes_with_args;
using amr_bt::nav2_container_args;
using amr_bt::read_cmdline;

class FakeProc : public ::testing::Test
{
protected:
  void SetUp() override
  {
    root = fs::temp_directory_path() / ("fake_proc_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) +
      "_" + ::testing::UnitTest::GetInstance()->current_test_info()->name());
    fs::remove_all(root);
    fs::create_directories(root);
  }
  void TearDown() override {fs::remove_all(root);}

  void add(const std::string & pid, const std::vector<std::string> & args)
  {
    fs::create_directories(root / pid);
    std::ofstream out(root / pid / "cmdline", std::ios::binary);
    for (const auto & a : args) {
      out << a << '\0';
    }
  }

  static std::vector<std::string> container(const std::string & ns)
  {
    return {"/opt/ros/humble/lib/rclcpp_components/component_container_isolated", "--ros-args",
      "-r", "__node:=nav2_container", "-r", "__ns:=" + ns, "--params-file", "/tmp/x.yaml"};
  }

  fs::path root;
};

TEST_F(FakeProc, FindsOnlyTheContainerOfThisRobot)
{
  add("101", container("/amr_01"));
  add("102", container("/amr_010"));     // 이름 앞부분이 같은 다른 로봇
  add("103", container("/amr_02"));
  add("104", {"/usr/bin/amr_bt_node", "--ros-args", "-r", "__node:=amr_bt", "-r", "__ns:=/amr_01"});
  add("self", container("/amr_01"));     // 숫자가 아닌 폴더(/proc/self 등)는 안 본다
  fs::create_directories(root / "105");  // cmdline 없는 프로세스(끝난 것)
  EXPECT_EQ(find_processes_with_args(root.string(), nav2_container_args("/amr_01"), -1), std::vector<int>{101});
  EXPECT_EQ(find_processes_with_args(root.string(), nav2_container_args("/amr_02"), -1), std::vector<int>{103});
  EXPECT_TRUE(find_processes_with_args(root.string(), nav2_container_args("/amr_03"), -1).empty());
}

TEST_F(FakeProc, SkipsItselfAndMatchesWholeTokensOnly)
{
  add("201", container("/amr_01"));
  add("202", {"bash", "-c", "echo __node:=nav2_container __ns:=/amr_01"});   // 한 토큰 안에 섞인 글자는 안 맞는다
  EXPECT_TRUE(find_processes_with_args(root.string(), nav2_container_args("/amr_01"), 201).empty());
  EXPECT_EQ(find_processes_with_args(root.string(), nav2_container_args("/amr_01"), 999), std::vector<int>{201});
}

TEST_F(FakeProc, MissingRootGivesNothing)
{
  EXPECT_TRUE(find_processes_with_args((root / "none").string(), nav2_container_args("/amr_01"), -1).empty());
  EXPECT_TRUE(read_cmdline((root / "none").string()).empty());
}

TEST(Nav2ContainerArgs, AddsLeadingSlash)
{
  EXPECT_EQ(nav2_container_args("amr_04")[1], "__ns:=/amr_04");
  EXPECT_EQ(nav2_container_args("/amr_04")[1], "__ns:=/amr_04");
  EXPECT_EQ(nav2_container_args("/amr_04")[0], "__node:=nav2_container");
}
