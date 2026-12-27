// 같은 컴퓨터의 프로세스를 명령줄 인자로 찾는다 (/proc/<pid>/cmdline). ROS 의존 없음.
//
// 굳은 Nav2 컨테이너를 amr_bt가 끊어 launch respawn에 넘길 때 쓴다 (12/5 4시간 운용 1순위 위험). 실제 사고 2건(12/4 시연
// 판 amr_05 굳음, bv3_arena2 amr_03 힙 깨짐)은 프로세스가 '죽지 않고' 섰거나 죽었다 - 죽으면 respawn이 받지만 선 것은
// 아무도 끝내지 않았다. 감시자가 생존 검사 실패 시 죽이고 감독자(launch)가 다시 띄우는 구조는 실제 로봇에서도 같다.
// 인자는 토큰(NUL로 나뉜 한 칸) 단위로 정확히 맞춘다: "__ns:=/amr_01"이 "__ns:=/amr_010"에 걸리지 않게.

#pragma once

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace amr_bt
{

// /proc/<pid>/cmdline 한 파일을 인자 목록으로 (NUL 구분). 못 읽으면 빈 목록
inline std::vector<std::string> read_cmdline(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return {};
  }
  const std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  std::vector<std::string> args;
  std::string cur;
  for (char c : raw) {
    if (c == '\0') {
      args.push_back(cur);
      cur.clear();
    } else {
      cur.push_back(c);
    }
  }
  if (!cur.empty()) {
    args.push_back(cur);
  }
  return args;
}

// proc_root(보통 "/proc") 아래에서 required의 인자를 모두 가진 프로세스 번호. skip_pid(자기 자신)는 뺀다
inline std::vector<int> find_processes_with_args(
  const std::string & proc_root, const std::vector<std::string> & required, int skip_pid)
{
  std::vector<int> pids;
  std::error_code ec;
  for (const auto & entry : std::filesystem::directory_iterator(proc_root, ec)) {
    const std::string name = entry.path().filename().string();
    if (name.empty() || !std::all_of(name.begin(), name.end(), [](unsigned char c) {return std::isdigit(c);})) {
      continue;
    }
    const int pid = std::stoi(name);
    if (pid == skip_pid) {
      continue;
    }
    const auto args = read_cmdline((entry.path() / "cmdline").string());
    const bool all = !args.empty() && std::all_of(
      required.begin(), required.end(),
      [&args](const std::string & r) {return std::find(args.begin(), args.end(), r) != args.end();});
    if (all) {
      pids.push_back(pid);
    }
  }
  std::sort(pids.begin(), pids.end());
  return pids;
}

// 한 로봇의 Nav2 컨테이너를 가리키는 인자 (launch_ros가 붙이는 리맵: -r __node:=nav2_container -r __ns:=/amr_01)
inline std::vector<std::string> nav2_container_args(const std::string & node_namespace)
{
  const std::string ns = node_namespace.empty() || node_namespace.front() == '/' ?
    node_namespace : "/" + node_namespace;
  return {"__node:=nav2_container", "__ns:=" + ns};
}

}  // namespace amr_bt
