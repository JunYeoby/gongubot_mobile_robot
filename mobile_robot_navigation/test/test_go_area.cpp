// go_area 판단 시험 (ROS 없음). route_core.py 의 pytest(test_navigation_route·areas) 를 옮기고, 도킹 상태·단계를 더함.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <sstream>

#include "mobile_robot_navigation/go_area.hpp"

using namespace mobile_robot_navigation::goarea;

namespace
{
const char * kAreas = R"(map: test
nodes:
  assembly: {x: -3.809, y: 4.007, yaw: -1.097, dock: assembly}   # 대기 자리
  openarm: {x: 1.0, y: 2.0, yaw: 0.5, dock: openarm}
  workspace: {x: -0.716, y: -4.005, yaw: -1.201}
  node5: {x: -5.082, y: 0.485}
  node6: {x: -3.389, y: -3.311}
  later: {dock: openarm}
)";
const char * kDocks = R"(docks:
  assembly: {package: mobile_robot_docking, exec: dock_assembly, args: ["need_arm:=false"],
             undock_args: ["need_arm:=false", "stop_at_start:=true"]}
  openarm: {package: mobile_robot_navigation, exec: openarm_dock, params_file: config/motion.yaml,
            undock_args: ["undock:=true"]}
)";
Areas A() {return parse_areas(kAreas, kDocks);}
std::string slurp(const std::string & p)
{
  std::ifstream f(p);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}
}  // namespace

TEST(GoArea, ParseGoalsViasDocks) {
  const Areas a = A();
  ASSERT_EQ(a.nodes.size(), 6u);
  EXPECT_TRUE(a.find("assembly")->has_yaw);
  EXPECT_EQ(a.find("assembly")->dock, "assembly");
  EXPECT_FALSE(a.find("node5")->has_yaw);
  EXPECT_TRUE(a.find("node5")->ready);
  EXPECT_FALSE(a.find("later")->ready);
  EXPECT_EQ(a.dock("openarm")->params_file, "config/motion.yaml");
  EXPECT_TRUE(a.dock("openarm")->args.empty());
}

TEST(GoArea, ParseRejectsUnknownDock) {
  EXPECT_THROW(parse_areas("nodes:\n  a: {x: 1, y: 2, yaw: 0, dock: nope}\n", kDocks), std::runtime_error);
  EXPECT_THROW(parse_areas("nodes:\n  a: {x: 1, yaw: 0}\n", kDocks), std::runtime_error);
  EXPECT_THROW(parse_areas("other: 1\n", kDocks), std::runtime_error);
}

TEST(GoArea, RepoFilesParse) {      // 저장소의 areas.yaml·docks.yaml 이 읽히는지 (자리 이름·도킹 연결)
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  ASSERT_NE(a.find("assembly"), nullptr);
  ASSERT_NE(a.find("openarm"), nullptr);
  ASSERT_NE(a.find("workspace"), nullptr);
  EXPECT_EQ(a.find("openarm")->dock, "openarm");
  EXPECT_EQ(a.dock("openarm")->exec, "openarm_dock");
  EXPECT_EQ(a.dock("openarm")->undock_args, std::vector<std::string>{"undock:=true"});
}

TEST(GoArea, StateText) {
  EXPECT_EQ(parse_state("").kind, DockState::UNDOCKED);
  EXPECT_EQ(parse_state("undocked\n").kind, DockState::UNDOCKED);
  auto d = parse_state("docked openarm\n");
  EXPECT_EQ(d.kind, DockState::DOCKED);
  EXPECT_EQ(d.area, "openarm");
  auto old = parse_state("assembly\n");                  // 예전 파이썬 파일 = 자리 이름만
  EXPECT_EQ(old.kind, DockState::DOCKED);
  EXPECT_EQ(old.area, "assembly");
  auto u = parse_state(state_text(DockState{DockState::UNKNOWN, "openarm"}));
  EXPECT_EQ(u.kind, DockState::UNKNOWN);
  EXPECT_EQ(u.area, "openarm");
}

TEST(GoArea, PlanFromUndocked) {
  auto p = plan(A(), DockState{}, "openarm");
  ASSERT_TRUE(p.ok);
  ASSERT_EQ(p.steps.size(), 2u);
  EXPECT_EQ(p.steps[0].kind, Step::NAV);
  EXPECT_EQ(p.steps[1].kind, Step::DOCK);
  EXPECT_EQ(p.steps[1].dock, "openarm");
  auto w = plan(A(), DockState{}, "workspace");           // 도킹 없는 자리 = Nav2 만
  ASSERT_TRUE(w.ok);
  ASSERT_EQ(w.steps.size(), 1u);
  auto nd = plan(A(), DockState{}, "assembly", false);   // dock:=false 시험
  ASSERT_EQ(nd.steps.size(), 1u);
}

TEST(GoArea, PlanUndocksFirst) {
  auto p = plan(A(), DockState{DockState::DOCKED, "openarm"}, "assembly");
  ASSERT_TRUE(p.ok);
  ASSERT_EQ(p.steps.size(), 3u);
  EXPECT_EQ(p.steps[0].kind, Step::UNDOCK);
  EXPECT_EQ(p.steps[0].dock, "openarm");
  EXPECT_EQ(p.steps[1].kind, Step::NAV);
  EXPECT_EQ(p.steps[2].dock, "assembly");
  auto w = plan(A(), DockState{DockState::DOCKED, "openarm"}, "workspace");   // 오픈암(home) → 작업장
  ASSERT_EQ(w.steps.size(), 2u);
  EXPECT_EQ(w.steps[0].kind, Step::UNDOCK);
}

TEST(GoArea, PlanAlreadyDocked) {
  auto p = plan(A(), DockState{DockState::DOCKED, "openarm"}, "openarm");
  EXPECT_TRUE(p.ok);
  EXPECT_TRUE(p.already);
  EXPECT_TRUE(p.steps.empty());
}

TEST(GoArea, PlanRefuses) {
  EXPECT_FALSE(plan(A(), DockState{}, "nowhere").ok);
  EXPECT_FALSE(plan(A(), DockState{}, "node5").ok);           // 경유점은 목적지 아님
  auto l = plan(A(), DockState{}, "later");                   // 좌표 전
  EXPECT_FALSE(l.ok);
  EXPECT_NE(l.why.find("save_area"), std::string::npos);
  auto u = plan(A(), DockState{DockState::UNKNOWN, "openarm"}, "workspace");   // 반쯤 들어갔을 수 있음 → 안 움직임
  EXPECT_FALSE(u.ok);
  EXPECT_NE(u.why.find("mobile_dock_state"), std::string::npos);
  EXPECT_FALSE(plan(A(), DockState{DockState::DOCKED, "workspace"}, "assembly").ok);   // 도킹 정보 없는 자리
}

TEST(GoArea, DockArgv) {
  const Areas a = A();
  auto v = dock_argv(*a.dock("openarm"), false, "/opt/x", "/opt/x/share/mobile_robot_navigation");
  std::vector<std::string> want{"/opt/x/lib/mobile_robot_navigation/openarm_dock", "--ros-args", "--params-file",
    "/opt/x/share/mobile_robot_navigation/config/motion.yaml"};
  EXPECT_EQ(v, want);
  auto u = dock_argv(*a.dock("openarm"), true, "/opt/x", "/s");
  EXPECT_EQ(u.back(), "undock:=true");
  auto s = dock_argv(*a.dock("assembly"), true, "/p", "/s");
  std::vector<std::string> want2{"/p/lib/mobile_robot_docking/dock_assembly", "--ros-args", "-p", "need_arm:=false",
    "-p", "stop_at_start:=true"};
  EXPECT_EQ(s, want2);
}

// route_core.py pytest 와 같은 경우
TEST(GoArea, PickViasInPathOrder) {
  const Areas a = A();
  std::vector<XY> path;
  for (int i = 0; i <= 100; ++i) {                // (-4, 4) → (-5, 0.5) → (-3.4, -3.3) 꺾인 길
    const double t = i / 100.0;
    if (t < 0.5) {
      path.push_back({-4 + (-1) * t * 2, 4 + (-3.5) * t * 2});
    } else {
      path.push_back({-5 + 1.6 * (t - 0.5) * 2, 0.5 + (-3.8) * (t - 0.5) * 2});
    }
  }
  auto n = pick_vias(path, a, path.front(), 1.5, 0.6, XY{-3.389, -3.311});
  ASSERT_EQ(n.size(), 1u);                        // node6 은 목적지 바로 옆이라 뺌
  EXPECT_EQ(n[0], "node5");
  auto n2 = pick_vias(path, a, path.front(), 1.5, 0.6, std::nullopt);
  ASSERT_EQ(n2.size(), 2u);
  EXPECT_EQ(n2[0], "node5");
  EXPECT_EQ(n2[1], "node6");
  EXPECT_TRUE(pick_vias({{10, 10}, {11, 10}}, a, {10, 10}, 1.5, 0.6, std::nullopt).empty());   // 멀리
  EXPECT_TRUE(pick_vias(path, a, {-5.0, 0.5}, 1.5, 0.6, std::nullopt).size() == 1);           // 출발이 node5 옆
}

TEST(GoArea, ThroughPosesFaceNext) {
  const Areas a = A();
  auto p = through_poses({"node5"}, a, *a.find("workspace"));
  ASSERT_EQ(p.size(), 2u);
  EXPECT_NEAR(p[0].yaw, std::atan2(-4.005 - 0.485, -0.716 + 5.082), 1e-9);
  EXPECT_NEAR(p[1].yaw, -1.201, 1e-12);
}

TEST(GoArea, BtPassRadius) {
  const std::string xml = R"(<BehaviorTree><RemovePassedGoals input_goals="{goals}" output_goals="{goals}" radius="0.7"/></BehaviorTree>)";
  auto o = bt_with_pass_radius(xml, 0.3);
  EXPECT_NE(o.find("radius=\"0.3\""), std::string::npos);
  EXPECT_EQ(o.find("0.7"), std::string::npos);
  EXPECT_THROW(bt_with_pass_radius("<a/>", 0.3), std::runtime_error);
  EXPECT_THROW(bt_with_pass_radius(xml + xml, 0.3), std::runtime_error);
}

TEST(GoArea, MeanPoseWrapsAngle) {
  auto m = mean_pose({{0, 0, M_PI - 0.01}, {2, 0, -M_PI + 0.01}});
  EXPECT_NEAR(m.x, 1.0, 1e-12);
  EXPECT_NEAR(std::fabs(m.yaw), M_PI, 1e-9);
  auto b = back_off({1, 1, M_PI / 2}, 0.15);
  EXPECT_NEAR(b.x, 1.0, 1e-12);
  EXPECT_NEAR(b.y, 0.85, 1e-12);
  std::vector<Pose2> still{{1, 1, 0}, {1.01, 1, 0}, {0.99, 1, 0}};
  const Pose2 c = mean_pose(still);
  EXPECT_NEAR(max_spread(still, c), 0.01, 1e-9);           // 뒤로 옮기기 전 평균으로 잼 (back 15 cm 여도 1 cm)
}

TEST(GoArea, SetAreaKeepsDockAndComments) {
  const std::string t = "# 머리\nnodes:\n  assembly: {dock: assembly}\n  workspace: {}   # 옛 주석\n";
  auto o = set_area(t, "assembly", {1.23456, -2, 0.5}, "12-17 저장");
  EXPECT_NE(o.find("  assembly: {x: 1.235, y: -2.000, yaw: 0.500, dock: assembly}   # 12-17 저장\n"), std::string::npos);
  EXPECT_NE(o.find("# 머리\n"), std::string::npos);
  auto w = set_area(o, "workspace", {0, 0, 0});
  EXPECT_NE(w.find("  workspace: {x: 0.000, y: 0.000, yaw: 0.000}\n"), std::string::npos);
  auto n = set_area(w, "node7", {3, 4, 0});
  EXPECT_NE(n.find("  node7: {x: 3.000"), std::string::npos);
  const Areas a = parse_areas(n, kDocks);           // 고친 글이 다시 읽힘
  EXPECT_TRUE(a.find("assembly")->ready);
  EXPECT_EQ(a.find("assembly")->dock, "assembly");
}

TEST(GoArea, LocalizeConverged) {
  auto s = spread_from_cov(0.0025, 0.0004, std::pow(2.0 * M_PI / 180, 2));
  EXPECT_NEAR(s.x_cm, 5.0, 1e-9);
  EXPECT_NEAR(s.y_cm, 2.0, 1e-9);
  EXPECT_NEAR(s.yaw_deg, 2.0, 1e-9);
  EXPECT_TRUE(converged(s, 8, 3));
  EXPECT_FALSE(converged(s, 4, 3));
  EXPECT_FALSE(converged(s, 8, 1.5));
  EXPECT_EQ(spread_from_cov(-1, 0, 0).x_cm, 0.0);         // 음수 공분산(수치 잡음)은 0
}

// 예전 pytest test_navigation_map·areas (D125): 맵 파일 모양, 저장한 자리는 빈 칸이고 몸(70×60 cm) 테두리가 막힌 칸에서 20 cm 이상
namespace
{
constexpr double HALF_L = 0.35, HALF_W = 0.30, MARGIN = 0.20;
Grid repo_grid()
{
  const std::string y = slurp(MAPS_DIR "/map_1217_clean.yaml");
  return load_grid(y, slurp(MAPS_DIR "/map_1217_clean.pgm"));
}
}  // namespace

TEST(GoArea, RepoMapLoads) {
  const Grid g = repo_grid();
  EXPECT_EQ(g.w, 236);
  EXPECT_EQ(g.h, 325);
  EXPECT_DOUBLE_EQ(g.res, 0.05);
  size_t occ = 0, freec = 0;
  for (auto v : g.px) {
    occ += v == 0;
    freec += v == 254;
  }
  EXPECT_GT(occ, 1000u);
  EXPECT_GT(freec, 10000u);
}

TEST(GoArea, ClearanceMath) {           // 가운데 빈 4×4 m 방, 벽 두께 1칸
  Grid g;
  g.w = g.h = 82;
  g.res = 0.05;
  g.ox = g.oy = 0;
  g.px.assign(82 * 82, 254);
  for (int i = 0; i < 82; ++i) {
    g.px[i] = g.px[81 * 82 + i] = g.px[i * 82] = g.px[i * 82 + 81] = 0;
  }
  EXPECT_NEAR(point_clearance(g, 2.05, 2.05), 2.0, 0.01);   // 벽 칸 가운데 0.025 m · 반 칸 뺌
  EXPECT_NEAR(body_clearance(g, 2.05, 2.05, 0, HALF_L, HALF_W), 2.0 - HALF_L, 0.01);
  EXPECT_LT(body_clearance(g, 0.3, 2.05, 0, HALF_L, HALF_W), 0.0);   // 벽에 걸침
  EXPECT_EQ(g.at_xy(2.0, 2.0), 254);
  EXPECT_EQ(g.at_xy(-1, 2), 205);
}

TEST(GoArea, RepoAreasOnFreeCellsAndClear) {   // save_area 로 저장한 자리마다 (좌표 없는 줄은 건너뜀)
  const Grid g = repo_grid();
  const Areas a = parse_areas(slurp(CONFIG_DIR "/areas.yaml"), slurp(CONFIG_DIR "/docks.yaml"));
  for (const auto & n : a.nodes) {
    if (!n.ready) {continue;}
    EXPECT_EQ(g.at_xy(n.x, n.y), 254) << n.name << " 빈 칸 아님";
    if (n.has_yaw) {
      EXPECT_GE(body_clearance(g, n.x, n.y, n.yaw, HALF_L, HALF_W), MARGIN) << n.name;
    } else {                            // 경유점: 어느 방향으로 지나가도 (가운데 ~ 모서리 0.46 m)
      EXPECT_GE(point_clearance(g, n.x, n.y), std::hypot(HALF_L, HALF_W)) << n.name;
    }
  }
}
