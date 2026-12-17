// go_area 판단 (ROS 없음, 12-17 C++ 전환). 노드(go_area_server)는 이걸 부르고 Nav2·도킹 자식만 다룸.
//
// 하는 일: "자리 이름" → 할 단계 [빠지기(언도킹) → Nav2 이동 → 도킹].  Nav2 opennav_docking 의 DockRobot
// (대기 자리까지 이동 → 도킹 하나의 액션)·UndockRobot 과 같은 모양. 도킹 자체는 자리마다 다른 실행 파일 (docks.yaml 표).
//
// 도킹 상태 (~/.ros/mobile_dock_state, 한 줄 "<docked|undocked|unknown> <자리>"):
//   도킹 시작·언도킹 시작 = unknown (칸에 반쯤 들어갔을 수 있음) → 성공하면 docked / undocked.
//   unknown 이면 움직이지 않고 FAILED (사람이 칸 밖으로 옮긴 뒤 파일을 지움). 예전(파이썬)은 실패해도 예전 값이 남아
//   칸 안에서 Nav2 로 출발할 수 있었음.
// 경유점: 방향 없는 자리(node…)는 Nav2 경로가 그 부근을 지나갈 때만 찍고 감 (route_core.py 그대로, D125).
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace mobile_robot_navigation::goarea
{

struct Area
{
  std::string name;
  double x = 0, y = 0, yaw = 0;
  bool has_yaw = false;            // 방향 없음 = 경유점
  bool ready = false;              // 좌표가 정해졌는지 (새 맵에서 save_area 전이면 false)
  std::string dock;                // 도킹 이름 (docks.yaml), "" = 도킹 없음
};

struct Dock
{
  std::string name, package, exec;
  std::string params_file;         // 패키지 share 안 상대 경로 ("" = 없음), 예 config/motion.yaml
  std::vector<std::string> args, undock_args;   // "이름:=값"
};

struct Areas
{
  std::vector<Area> nodes;
  std::vector<Dock> docks;
  const Area * find(const std::string & n) const;
  const Dock * dock(const std::string & n) const;
};

// areas.yaml (nodes:) + docks.yaml (docks:) 글 → Areas. 틀리면 예외 (무엇이 틀렸는지)
Areas parse_areas(const std::string & areas_yaml, const std::string & docks_yaml);

// 도킹 상태
struct DockState
{
  enum Kind { UNDOCKED, DOCKED, UNKNOWN } kind = UNDOCKED;
  std::string area;                // DOCKED·UNKNOWN 일 때 어느 자리
};
DockState parse_state(const std::string & text);      // 빈 글 = UNDOCKED. 예전 형식(자리 이름만) = DOCKED
std::string state_text(const DockState & s);

// 할 단계
struct Step
{
  enum Kind { UNDOCK, NAV, DOCK } kind;
  std::string area;                // UNDOCK: 빠질 자리, NAV·DOCK: 목적지
  std::string dock;                // UNDOCK·DOCK: 도킹 이름
};
struct Plan
{
  bool ok = false;
  bool already = false;            // 이미 그 자리에 도킹해 있음 → 바로 성공
  std::string why;                 // ok=false 일 때 이유 (사람 말)
  std::vector<Step> steps;
};
// use_dock=false: 도킹 자리라도 Nav2 도착까지만 (시험용, 예전 -p dock:=false)
Plan plan(const Areas & a, const DockState & s, const std::string & target, bool use_dock = true);

// 자식 실행 인자: [실행 파일 경로, --ros-args, (--params-file 경로), -p a:=b …]
std::vector<std::string> dock_argv(const Dock & d, bool undock, const std::string & pkg_prefix,
  const std::string & pkg_share);

// 경유점 (route_core.py 와 같음)
struct XY { double x, y; };
// 경로가 radius 안으로 지나가는 경유점 이름을 경로 순서대로 (출발점·목적지가 그 점 skip 안이면 뺌)
std::vector<std::string> pick_vias(const std::vector<XY> & path, const Areas & a, XY start,
  double radius, double skip, std::optional<XY> goal);
struct Pose2 { double x, y, yaw; };
// 경유점들 + 목적지 → 자세들. 경유점 방향 = 다음 점을 향함
std::vector<Pose2> through_poses(const std::vector<std::string> & names, const Areas & a, const Area & goal);

// Nav2 기본 navigate_through_poses BT 의 RemovePassedGoals radius 만 바꿈 (1곳이 아니면 예외)
std::string bt_with_pass_radius(const std::string & xml, double radius);

// save_area: [(x, y, yaw)] 평균 (각은 원 평균), 뒤로 back m 옮김
Pose2 mean_pose(const std::vector<Pose2> & p);
Pose2 back_off(const Pose2 & p, double back);
// 재는 동안 움직인 양: 평균(뒤로 옮기기 전)에서 가장 먼 점까지 m. (예전 파이썬은 뒤로 옮긴 뒤 재서 back>5 cm 면 늘 거절)
double max_spread(const std::vector<Pose2> & p, const Pose2 & mean);
// areas.yaml 글에서 name 줄만 새 자리로 (dock 등 다른 값·주석은 그대로). 없으면 nodes: 끝에 추가
std::string set_area(const std::string & text, const std::string & name, const Pose2 & p, const std::string & note = "");

// 맵 (map_server 의 pgm + yaml): 자리 검사용. 막힌 칸 = 0, 빈 칸 = 254
struct Grid
{
  int w = 0, h = 0;
  double res = 0.05, ox = 0, oy = 0;
  std::vector<uint8_t> px;          // 위 줄부터 (pgm 순서)
  uint8_t at_xy(double x, double y) const;   // 지도 좌표 → 칸 값 (밖이면 205)
};
Grid load_grid(const std::string & map_yaml_text, const std::string & pgm_bytes);
// 몸 직사각형(반 길이 hl·반 폭 hw) 테두리 ~ 가장 가까운 막힌 칸 m (안에 걸치면 음수)
double body_clearance(const Grid & g, double x, double y, double yaw, double hl, double hw);
// 점 ~ 가장 가까운 막힌 칸 m
double point_clearance(const Grid & g, double x, double y);

// localize: amcl 공분산 → 흔들림 (x·y cm, 방향 °), 모였나 (x·y ±xy_ok_cm 안, 방향 ±yaw_ok_deg 안)
struct Spread { double x_cm, y_cm, yaw_deg; };
Spread spread_from_cov(double cxx, double cyy, double cyawyaw);
bool converged(const Spread & s, double xy_ok_cm, double yaw_ok_deg);

}  // namespace mobile_robot_navigation::goarea
