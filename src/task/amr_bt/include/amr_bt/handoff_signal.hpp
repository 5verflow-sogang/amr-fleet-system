// /fleet/handoff_done 한 줄 (std_msgs/String JSON) 읽기. 사람(매장 직원·손님)이 싣기·내리기를 끝냈다는 신호다.
//   {"robot_id": "amr_03", "task_id": "...", "phase": "loading"|"unloading", "by": "staff"|"guest", "station": "stall_3"}
// 문자열 값만 있는 평평한 JSON이라 JSON 라이브러리 없이 읽는다 (amr_bt 의존성을 늘리지 않는다)
#pragma once

#include <optional>
#include <regex>
#include <string>

namespace amr_bt
{

struct HandoffSignal
{
  std::string robot_id;
  std::string task_id;
  std::string phase;
  std::string by;
  std::string station;
};

inline std::string json_string_field(const std::string & json, const std::string & key)
{
  const std::regex re("\"" + key + "\"\\s*:\\s*\"([^\"\\\\]*)\"");
  std::smatch m;
  return std::regex_search(json, m, re) ? m[1].str() : std::string();
}

// robot_id·task_id·phase(loading·unloading)가 없으면 nullopt
inline std::optional<HandoffSignal> parse_handoff(const std::string & json)
{
  HandoffSignal s;
  s.robot_id = json_string_field(json, "robot_id");
  s.task_id = json_string_field(json, "task_id");
  s.phase = json_string_field(json, "phase");
  s.by = json_string_field(json, "by");
  s.station = json_string_field(json, "station");
  if (s.robot_id.empty() || s.task_id.empty() || (s.phase != "loading" && s.phase != "unloading")) {
    return std::nullopt;
  }
  return s;
}

}  // namespace amr_bt
