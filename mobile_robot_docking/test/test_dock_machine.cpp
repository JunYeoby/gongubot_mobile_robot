// 가르치기·도킹 상태 머신을 가짜 로봇으로 처음부터 끝까지 (12-15 D107). 파이썬 시뮬(tests/… run_sim) 과 같은 세상:
// 바퀴 = 차동 (회전 1% 미끄럼), odom 33 Hz, 카메라 1280x720 시야 안의 마커만 14 Hz + 잡음, 상태 머신 50 Hz.
// 마커: 최종 (0,0,0) 에서 data/dock_pose_assembly_final.json 처럼 보이는 id10, (-0.6,0,0) 에서 start.json 처럼 보이는 천장.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "mobile_robot_docking/dock_machine.hpp"

namespace md = mobile_robot_docking;

#ifndef DATA_DIR
#define DATA_DIR "data"
#endif

namespace
{
constexpr double kPi = 3.14159265358979323846;
const md::Vec3 kCam{0.13, 0.0, 0.61};

md::Rec load(const std::string & name)
{
  const YAML::Node n = YAML::LoadFile(std::string(DATA_DIR) + "/" + name);
  md::Rec r;
  r.x = n["x"].as<double>();
  r.y = n["y"].as<double>();
  r.z = n["z"].as<double>();
  r.roll = n["roll"].as<double>();
  r.pitch = n["pitch"].as<double>();
  r.yaw = n["yaw"].as<double>();
  return r;
}

struct World
{
  md::SE2 pose;
  double v{0}, w{0};
  md::Quat cq = md::camera_quat(36.0);
  md::Pose3 mk[2];          // 0 = table, 1 = ceiling (세상 기준)
  std::mt19937 rng{1};
  bool hide_table_after{false};
  double angle_noise{0.005};            // 12-15 실기: 중간점(40 cm) 마커 각도 흔들림 0.28° ≈ 0.005 rad
  double hide_s{0};

  explicit World(md::SE2 p) : pose(p)
  {
    mk[0] = world_marker({0, 0, 0}, load("dock_pose_assembly_final.json"));
    mk[1] = world_marker({-0.6, 0, 0}, load("dock_pose_assembly_start.json"));
  }

  md::Pose3 world_marker(md::SE2 at, const md::Rec & rec) const
  {
    const auto b = md::marker_in_base(rec, kCam, cq);
    const md::Quat qw = md::q_axis('z', at.th);
    const auto p = md::q_rot(qw, b.p);
    return {{p[0] + at.x, p[1] + at.y, p[2]}, md::q_mul(qw, b.q)};
  }

  double ceil_angle_noise{0.015};       // 12-15 실기: 3.7 m 천장 마커 각도 ±0.7~1°
  std::optional<md::Rec> seen(int which, double noise)
  {
    if (which == 0 && hide_table_after && std::hypot(pose.x, pose.y) > hide_s) {return std::nullopt;}
    const md::Quat qi = md::q_axis('z', -pose.th);
    const auto pb = md::q_rot(qi, {mk[which].p[0] - pose.x, mk[which].p[1] - pose.y, mk[which].p[2]});
    const md::Quat qb = md::q_mul(qi, mk[which].q);
    const auto pc = md::q_rot(md::q_inv(cq), {pb[0] - kCam[0], pb[1] - kCam[1], pb[2] - kCam[2]});
    if (pc[2] <= 0.05 || std::fabs(pc[0] / pc[2]) * 748 > 600 || std::fabs(pc[1] / pc[2]) * 746 > 340) {
      return std::nullopt;
    }
    std::normal_distribution<double> np(0, noise * pc[2]), na(0, which == 0 ? angle_noise : ceil_angle_noise);
    const auto r = md::quat_to_rpy(md::q_mul(md::q_inv(cq), qb));
    md::Rec out;
    out.x = pc[0] + np(rng);
    out.y = pc[1] + np(rng);
    out.z = pc[2] + np(rng);
    // 파이썬 시뮬처럼 rpy 에 잡음을 넣고 다시 쿼터니언 → rpy (같은 회전의 표준 표기로)
    const auto rr = md::quat_to_rpy(md::q_rpy(r[0] + na(rng), r[1] + na(rng), r[2] + na(rng)));
    out.roll = rr[0];
    out.pitch = rr[1];
    out.yaw = rr[2];
    return out;
  }
};

// 방: 벽 3개 + 테이블 다리 4개 (세상 좌표, 최종 자리 = 원점). 라이다는 로봇 가운데, 0.5° 마다, 잡음 5 mm
std::vector<std::array<md::Pt, 2>> room()
{
  std::vector<std::array<md::Pt, 2>> s = {{{{-2.5, 1.1}, {1.5, 1.1}}}, {{{1.5, 1.1}, {1.5, -1.2}}}, {{{-2.5, -1.2}, {1.5, -1.2}}}};
  for (auto c : std::vector<md::Pt>{{0.35, 0.45}, {0.35, -0.45}, {1.15, 0.45}, {1.15, -0.45}}) {
    const double h = 0.02;
    s.push_back({{{c[0] - h, c[1] - h}, {c[0] + h, c[1] - h}}});
    s.push_back({{{c[0] + h, c[1] - h}, {c[0] + h, c[1] + h}}});
    s.push_back({{{c[0] + h, c[1] + h}, {c[0] - h, c[1] + h}}});
    s.push_back({{{c[0] - h, c[1] + h}, {c[0] - h, c[1] - h}}});
  }
  return s;
}

md::Pts lidar_scan(const md::SE2 & pose, std::mt19937 & rng, double r_min = 0.30)
{
  static const auto segs = room();
  std::normal_distribution<double> nz(0, 0.005);
  md::Pts out;
  for (int k = 0; k < 720; ++k) {
    const double a = k * 0.5 * kPi / 180, dx = std::cos(pose.th + a), dy = std::sin(pose.th + a);
    double best = 1e9;
    for (const auto & sg : segs) {
      const double ex = sg[1][0] - sg[0][0], ey = sg[1][1] - sg[0][1], den = dx * ey - dy * ex;
      if (std::fabs(den) < 1e-12) {continue;}
      const double t = ((sg[0][0] - pose.x) * ey - (sg[0][1] - pose.y) * ex) / den;
      const double u = ((sg[0][0] - pose.x) * dy - (sg[0][1] - pose.y) * dx) / den;
      if (t > 0.05 && u >= 0 && u <= 1 && t < best) {best = t;}
    }
    if (best < 1e8) {
      const double rr = best + nz(rng);
      if (rr >= r_min) {out.push_back({rr * std::cos(a), rr * std::sin(a)});}   // 노드가 너무 가까운 점(로봇 몸)을 빼는 것과 같게
    }
  }
  return out;
}

struct Sim
{
  World world;
  bool lidar_on{true};
  std::mt19937 lrng{5};
  std::vector<std::string> logs;
  bool odom_on{true};
  double odom_delay{0.15};              // 실기처럼 /odom 이 늦게 옴 (와이파이 0.1~0.2초, 12-15 실기 최대 0.17초)
  double motor_tau{0.10};               // 바퀴가 명령을 따라가는 늦음 (1차 지연)
  double cmd_v{0}, cmd_w{0};
  std::vector<std::pair<double, md::SE2>> odom_hist;
  double odom_off_after_s{-1};          // 이 거리만큼 후진하면 odom 끊김 (시험용)
  std::optional<std::string> arm{"idle"};
  // 천장 정렬 흉내: 시작점 근처로 (앞뒤 ±3 cm, 옆 ±2 cm, ±2°)
  double s_start_for_align{0.6};
  std::mt19937 arng{3};
  // 테이블 아래(x > under_x)에서 줄 방향(under_th)에서 가장 많이 튼 각
  double under_x{1e9}, under_th{0}, worst_under{0};

  explicit Sim(md::SE2 p) : world(p) {}

  md::LogFn logger()
  {
    return [this](const std::string & i, const std::string & t) {logs.push_back(i + " " + t);};
  }

  // 끝날 때까지 (최대 max_t 초). machine 은 MachineBase 파생
  void run(md::MachineBase & m, double max_t = 400.0)
  {
    md::Input in;
    double t = 0;
    std::optional<double> align_done;
    int k = 0;
    while (!m.finished() && t < max_t) {
      t = k * 0.01;
      // 바퀴 (명령을 motor_tau 로 늦게 따라감)
      const double a = motor_tau > 0 ? 0.01 / motor_tau : 1.0;
      world.v += a * (cmd_v - world.v);
      world.w += a * (cmd_w - world.w);
      world.pose = md::se2(world.pose.x + world.v * std::cos(world.pose.th) * 0.01,
          world.pose.y + world.v * std::sin(world.pose.th) * 0.01, world.pose.th + world.w * 0.01 * 1.01);
      if (world.pose.x > under_x) {
        worst_under = std::max(worst_under, std::fabs(md::wrap(world.pose.th - under_th)));
      }
      const bool odom_alive = odom_on && !(odom_off_after_s > 0 && std::hypot(world.pose.x, world.pose.y) > odom_off_after_s);
      odom_hist.push_back({t, world.pose});
      if (k % 3 == 0 && odom_alive) {
        md::SE2 seen = world.pose;           // odom_delay 초 전의 자세가 지금 도착
        for (auto it = odom_hist.rbegin(); it != odom_hist.rend(); ++it) {
          if (it->first <= t - odom_delay + 1e-9) {seen = it->second; break;}
        }
        in.odom = seen;
        in.odom_rx = t;
      }
      if (k % 10 == 0 && lidar_on) {in.scans.push_back(lidar_scan(world.pose, lrng));}
      if (k % 7 == 0) {
        if (auto r = world.seen(0, 0.0005)) {in.table.push_back({*r, t});}
        if (auto r = world.seen(1, 0.015)) {in.ceiling.push_back({*r, t});}   // 12-15 실기: 3.7 m 에서 거리 방향 57 mm
      }
      if (align_done && t >= *align_done) {
        in.align_result = std::make_pair(true, 0);
        align_done.reset();
      }
      if (k % 2 == 0) {
        in.now = t;
        in.arm = arm;
        const md::Output o = m.step(in);
        in.table.clear();
        in.ceiling.clear();
        in.scans.clear();
        in.align_result.reset();
        if (o.send) {
          cmd_v = o.v;
          cmd_w = o.w;
        } else {
          cmd_v = cmd_w = 0;               // twist_mux 0.5초 뒤 끊김 ≈ 바로 0 (시험에선 차이 없음)
        }
        if (!o.align_request.empty()) {
          std::uniform_real_distribution<double> u(-1, 1);
          world.pose = md::se2(-s_start_for_align + 0.03 * u(arng), 0.02 * u(arng), 2.0 * kPi / 180 * u(arng));
          align_done = t + 0.3;
        }
      }
      ++k;
    }
  }

  bool logged(const std::string & s) const
  {
    for (const auto & l : logs) {if (l.find(s) != std::string::npos) {return true;}}
    return false;
  }
  void dump() const {for (const auto & l : logs) {std::printf("    %s\n", l.c_str());}}
};

md::Common common(double speed = 0.06, bool need_arm = true)
{
  md::Common c;
  c.speed = speed;
  c.need_arm = need_arm;
  return c;
}

// 가르치기 한 번 → 결과
md::TeachParams teach_params()
{
  md::TeachParams p;
  p.scan.r = 2.0;
  return p;
}

md::TeachResult teach(md::SE2 at = md::se2(0.002, -0.001, 0.2 * kPi / 180))
{
  Sim sim(at);
  md::TeachMachine m(common(), teach_params(), sim.logger());
  sim.run(m);
  EXPECT_TRUE(m.ok()) << m.why();
  if (!m.ok()) {sim.dump();}
  return m.result();
}

md::DockParams dock_params(const md::TeachResult & t, int repeat = 1, bool skip_align = true)
{
  md::DockParams p;
  p.final_rec = t.final_rec;
  p.mid_rec = t.mid;
  p.s_mid = t.s_mid;
  p.s_start = t.s_start;
  p.repeat = repeat;
  p.skip_align = skip_align;
  p.lidar_ref = t.lidar_final;
  p.scan.r = 2.0;
  p.start_ceiling = t.start_ceiling;
  p.has_start_ceiling = true;
  return p;
}
}  // namespace

TEST(TeachSim, BacksOutAndFindsMidAndStart)
{
  Sim sim(md::se2(0.002, -0.001, 0.2 * kPi / 180));
  md::TeachMachine m(common(), {}, sim.logger());
  sim.run(m);
  ASSERT_TRUE(m.ok()) << m.why();
  const auto & r = m.result();
  // 파이썬 시뮬: id10 34.7 cm 까지 → 중간점 24.7 cm·시작점 54.7 cm
  EXPECT_NEAR(r.s_lost, 0.34, 0.02);          // odom 이 늦게 와서 '놓친 순간' 거리는 1 cm 쯤 짧게 잡힘 (계획에만 씀)
  EXPECT_NEAR(r.s_mid, r.s_lost - 0.10, 0.006);
  EXPECT_NEAR(r.s_start, r.s_lost + 0.20, 0.006);
  EXPECT_LT(std::fabs(r.mid_lat), 0.002);
  EXPECT_LT(std::fabs(r.start_lat), 0.002);
  EXPECT_TRUE(m.path_ready());
  EXPECT_EQ(m.path_result(), "lost");
  EXPECT_GT(m.path().size(), 100u);
  EXPECT_NEAR(sim.world.pose.x, -r.s_start + 0.002, 0.01);     // 끝나면 시작점에 서 있음
  EXPECT_TRUE(sim.logged("💾") == false);                      // 파일 쓰기는 노드 몫
  EXPECT_TRUE(sim.logged("📍 id10 은"));
}

TEST(DockSim, FromRoughStartToTaughtSpot)
{
  const auto t = teach();
  // 천장 정렬이 대충 끝난 자리: 시작점에서 앞뒤 +3 cm, 옆 2.5 cm, 2° (파이썬 시뮬과 같은 시작)
  Sim sim(md::se2(-t.s_start + 0.03, 0.025, 2.0 * kPi / 180));
  md::DockMachine m(common(), dock_params(t), sim.logger());
  sim.run(m);
  if (!m.ok()) {sim.dump();}
  ASSERT_TRUE(m.ok()) << m.why();
  // 실제 자세 = 가르칠 때 로봇 자리 (0.002, -0.001, 0.2°) 근처 (파이썬 시뮬: 실제 오차 2 mm·0.1°)
  EXPECT_NEAR(sim.world.pose.x, 0.002, 0.004);
  EXPECT_NEAR(sim.world.pose.y, -0.001, 0.004);
  EXPECT_NEAR(sim.world.pose.th, 0.2 * kPi / 180, 0.4 * kPi / 180);
  ASSERT_EQ(m.all_results().size(), 1u);
  const auto & r = m.all_results()[0];
  EXPECT_TRUE(r.has_mid_first && r.has_final);
  EXPECT_GE(r.mid_fixes, 1);                                     // 옆 3.7 cm 로 왔으니 중간점에서 고침
  EXPECT_LT(std::fabs(r.lat_mm), 3.0);
  EXPECT_TRUE(sim.logged("4/5 줄 따라 거의 직진"));
}

TEST(DockSim, EnteringUnderTableNeverTwistsMuch)
{
  // 테이블 아래(중간점보다 2 cm 안쪽부터 최종까지)에서 몸이 튼 최대 각 (D103 실패: 끝에서 옆을 고치려 크게 틂)
  const auto t = teach();
  for (double lat0 : {0.03, -0.04}) {
    Sim sim(md::se2(-t.s_start, lat0, 0.0));
    sim.under_x = -t.s_mid + 0.02;
    sim.under_th = 0.2 * kPi / 180;
    md::DockMachine m(common(), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    EXPECT_LT(sim.worst_under * 180 / kPi, 1.0) << "옆 " << lat0;   // 중간점에서 옆을 다 고쳐서 아래에선 1° 안
    EXPECT_FALSE(sim.logged("↩️"));                                    // 한 번에 들어감
  }
}

TEST(DockSim, RepeatThreeWithAlignAndUndock)
{
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.0, 0.0));
  sim.s_start_for_align = t.s_start;
  md::DockMachine m(common(0.08), dock_params(t, 3, false), sim.logger());
  sim.run(m);
  if (!m.ok()) {sim.dump();}
  ASSERT_TRUE(m.ok()) << m.why();
  ASSERT_EQ(m.all_results().size(), 3u);
  for (const auto & r : m.all_results()) {
    EXPECT_TRUE(r.ok);
    EXPECT_LT(std::fabs(r.lat_mm), 4.0);
    EXPECT_LT(std::fabs(r.along_mm), 5.0);
  }
  EXPECT_TRUE(sim.logged("📊 3판"));
  EXPECT_TRUE(sim.logged("🧭 1/5"));
  EXPECT_EQ(m.take_results().size(), 3u);
  EXPECT_EQ(m.take_results().size(), 0u);
}

TEST(Safety, NeedArm)
{
  {   // 팔 검사 켬 + 팔 상태 없음 → 거부, 바퀴 안 움직임
    Sim sim(md::se2(0, 0, 0));
    sim.arm.reset();
    md::TeachMachine m(common(0.06, true), {}, sim.logger());
    sim.run(m);
    EXPECT_FALSE(m.ok());
    EXPECT_TRUE(sim.logged("need_arm:=false"));
    EXPECT_NEAR(sim.world.pose.x, 0.0, 1e-9);
  }
  {   // 끔 + 상태 없음 → 진행
    Sim sim(md::se2(0, 0, 0));
    sim.arm.reset();
    md::TeachMachine m(common(0.06, false), {}, sim.logger());
    sim.run(m);
    EXPECT_TRUE(m.ok()) << m.why();
    EXPECT_TRUE(sim.logged("🦾"));
  }
  {   // 끔이어도 팔이 holding 이면 거부
    Sim sim(md::se2(0, 0, 0));
    sim.arm = "holding";
    md::TeachMachine m(common(0.06, false), {}, sim.logger());
    sim.run(m);
    EXPECT_FALSE(m.ok());
    EXPECT_NEAR(sim.world.pose.x, 0.0, 1e-9);
  }
}

TEST(Safety, OdomLostWhileBackingStopsAndKeepsPath)
{
  Sim sim(md::se2(0, 0, 0));
  sim.odom_off_after_s = 0.10;          // 10 cm 후진한 뒤 /odom 끊김
  md::TeachMachine m(common(), {}, sim.logger());
  sim.run(m);
  EXPECT_FALSE(m.ok());
  EXPECT_TRUE(sim.logged("/odom 이"));
  EXPECT_TRUE(m.path_ready());
  EXPECT_EQ(m.path_result().rfind("error:", 0), 0u);
  EXPECT_NEAR(sim.cmd_v, 0.0, 1e-9);    // 바퀴 명령 0
  EXPECT_LT(std::hypot(sim.world.pose.x, sim.world.pose.y), 0.10 + 0.5 * 0.06 + 0.01);   // 끊긴 뒤 0.5초 안에 멈춤
}

TEST(Safety, MarkerLostTooEarlyFails)
{
  Sim sim(md::se2(0, 0, 0));
  sim.world.hide_table_after = true;
  sim.world.hide_s = 0.08;              // 12-15 실기 첫 판처럼 8 cm 에서 안 보임
  md::TeachMachine m(common(), {}, sim.logger());
  sim.run(m);
  EXPECT_FALSE(m.ok());
  EXPECT_TRUE(sim.logged("중간점을 둘 곳이 없음"));
  EXPECT_TRUE(sim.logged("🗂️ 후진 기록"));
}

TEST(Safety, AbortStopsWheelsAndRecordsRun)
{
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0.0, 0.0));
  md::DockMachine m(common(), dock_params(t), sim.logger());
  sim.run(m, 4.0);                      // 4초 달리다가
  ASSERT_FALSE(m.finished());
  m.abort("멈춤 (Ctrl+C)");
  const md::Output o = m.step(md::Input{});
  EXPECT_TRUE(o.send);
  EXPECT_EQ(o.v, 0.0);
  EXPECT_EQ(o.w, 0.0);
  ASSERT_EQ(m.all_results().size(), 1u);
  EXPECT_FALSE(m.all_results()[0].ok);
  EXPECT_EQ(m.all_results()[0].why, "멈춤 (Ctrl+C)");
}

TEST(DockSim, MidPointDoesNotSeesawWithLateOdom)
{
  // 12-15 실기: 중간점에서 방향이 −1.14° → +0.72° → −0.87° → +1.22° 로 왔다 갔다 (재기 4번·20초 넘게).
  // 원인: 각도 허용 0.5° ≈ 마커 각도 흔들림, odom 0.15초 늦음 → 제자리 회전이 넘어감. (이 시뮬은 기본으로 늦음·바퀴 늦음·흔들림을 실기처럼)
  const auto t = teach();
  for (double yaw0 : {2.0, -3.0}) {
    Sim sim(md::se2(-t.s_start, 0.0, yaw0 * kPi / 180));
    md::DockMachine m(common(0.03), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    // 방향이 왔다 갔다 하지 않음: 재는 각도가 매번 작아지고, 제자리 '방향만' 고치기가 없음 (옆은 반씩 줄어 2~3번)
    std::vector<double> yaws;
    for (const auto & l : sim.logs) {
      const auto i = l.find("방향 ");
      if (l.find("3/5 중간점 재기") != std::string::npos && i != std::string::npos) {yaws.push_back(std::fabs(std::stod(l.substr(i + 7))));}
      EXPECT_EQ(l.find("방향만"), std::string::npos) << l;
    }
    ASSERT_FALSE(yaws.empty());
    EXPECT_LE(yaws.size(), 3u) << "yaw0 " << yaw0;
    for (size_t i = 1; i < yaws.size(); ++i) {EXPECT_LT(yaws[i], yaws[i - 1]) << "yaw0 " << yaw0;}
    EXPECT_LT(m.all_results()[0].sec, 65.0);    // 예전 61~63초에 3~4번 재고 왔다 갔다
    EXPECT_LT(std::fabs(m.all_results()[0].yaw_deg), 0.8);
    EXPECT_LT(std::fabs(sim.world.pose.th) * 180 / kPi, 0.8);
  }
}

TEST(DockSim, TurnStopsEarlyForLateOdom)
{
  // 제자리 회전만: odom 이 0.15초 늦어도 목표 각 ±0.4° 안에서 멈춤 (예전: 0.8° 넘게 넘어감)
  struct TurnOnly : md::MachineBase
  {
    using md::MachineBase::MachineBase;
    int step_{0};
    double target{0};
    void tick(const md::Input &) override
    {
      if (step_ == 0) {start_turn(target); step_ = 1;} else {finish(true);}
    }
  };
  for (double target_deg : {3.0, -1.2, 0.7}) {
    Sim sim(md::se2(0, 0, 0));
    TurnOnly m(common(), nullptr);
    m.target = target_deg * kPi / 180;
    sim.run(m, 30.0);
    for (int i = 0; i < 100; ++i) {          // 멈춘 뒤 바퀴가 완전히 설 때까지
      sim.world.w += 0.1 * (0.0 - sim.world.w);
      sim.world.pose.th += sim.world.w * 0.01;
    }
    EXPECT_NEAR(sim.world.pose.th * 180 / kPi, target_deg, 0.4) << target_deg;
  }
}

TEST(Lidar, TeachKeepsReferenceScan)
{
  const auto t = teach();
  EXPECT_GE(t.lidar_scans, 12);                 // 1.5초 × 10 Hz
  EXPECT_GT(t.lidar_final.size(), 300u);
  EXPECT_LE(t.lidar_final.size(), 900u);
  Sim sim(md::se2(0, 0, 0));                    // 라이다가 없어도 가르치기는 됨
  sim.lidar_on = false;
  md::TeachMachine m(common(), teach_params(), sim.logger());
  sim.run(m);
  EXPECT_TRUE(m.ok()) << m.why();
  EXPECT_TRUE(m.result().lidar_final.empty());
  EXPECT_TRUE(sim.logged("라이다 스캔이 안 옴"));
}

TEST(Lidar, OutsideMeasureMatchesWhereRobotReallyStopped)
{
  // 가르친 로봇 자리 = (2 mm, −1 mm, 0.2°). 도킹 뒤 '실제 자세 − 가르친 자세' 를 라이다가 몇 mm 안으로 맞히는지
  const auto t = teach();
  for (double lat0 : {0.025, -0.03}) {
    Sim sim(md::se2(-t.s_start + 0.02, lat0, 1.5 * kPi / 180));
    md::DockMachine m(common(), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_TRUE(m.ok()) << m.why();
    const auto & r = m.all_results().at(0);
    ASSERT_TRUE(r.has_lidar) << r.lidar_why;
    EXPECT_TRUE(r.lidar_ok) << r.lidar_why;
    const md::SE2 taught = md::se2(0.002, -0.001, 0.2 * kPi / 180);
    const md::SE2 rel = md::se2_compose(md::se2_inv(taught), sim.world.pose);   // 가르친 자리 기준 실제 로봇
    EXPECT_NEAR(r.lidar_along_mm, rel.x * 1000, 3.0);
    EXPECT_NEAR(r.lidar_lat_mm, rel.y * 1000, 3.0);
    EXPECT_NEAR(r.lidar_yaw_deg, rel.th * 180 / kPi, 0.3);
    EXPECT_NEAR(r.along_mm, r.lidar_along_mm, 4.0);                              // 카메라와 라이다가 서로 맞음
    EXPECT_NEAR(r.lat_mm, r.lidar_lat_mm, 4.0);
    EXPECT_TRUE(sim.logged("🛰️ 라이다(바깥 측정)"));
  }
}

TEST(Lidar, CameraMovedIsCaughtByLidar)
{
  // 가르친 뒤 카메라(쐐기)가 2° 움직였다고 치면: 카메라는 '가르친 그림' 에 맞춰 엉뚱한 곳에 서고 ✅ 를 띄움.
  // 라이다는 실제로 선 자리를 맞히고, 카메라와의 차이(위치 또는 각도)로 '카메라가 움직였다' 를 알려 줌.
  // 움직인 방향에 따라 앞뒤(위아래로 기움)·각도(옆으로 돎)·옆(굴림)으로 나타남.
  const auto t = teach();
  const md::SE2 taught = md::se2(0.002, -0.001, 0.2 * kPi / 180);
  for (char ax : {'x', 'y', 'z'}) {
    Sim sim(md::se2(-t.s_start, 0.0, 0.0));
    sim.world.cq = md::q_mul(sim.world.cq, md::q_axis(ax, 2.0 * kPi / 180));   // 시뮬의 실제 카메라만 돌림
    md::DockMachine m(common(), dock_params(t), sim.logger());
    sim.run(m);
    ASSERT_FALSE(m.all_results().empty());
    const auto & r = m.all_results().at(0);
    ASSERT_TRUE(r.has_lidar && r.lidar_ok) << r.lidar_why;
    const md::SE2 rel = md::se2_compose(md::se2_inv(taught), sim.world.pose);
    EXPECT_NEAR(r.lidar_along_mm, rel.x * 1000, 1.5) << ax;     // 라이다 = 실제
    EXPECT_NEAR(r.lidar_lat_mm, rel.y * 1000, 1.5) << ax;
    EXPECT_NEAR(r.lidar_yaw_deg, rel.th * 180 / kPi, 0.2) << ax;
    const double pos_gap = std::hypot(r.along_mm - r.lidar_along_mm, r.lat_mm - r.lidar_lat_mm);
    const double yaw_gap = std::fabs(r.yaw_deg - r.lidar_yaw_deg);
    EXPECT_TRUE(pos_gap > 3.0 || yaw_gap > 0.8) << ax << " 위치 차이 " << pos_gap << " mm, 각도 차이 " << yaw_gap;
  }
}

// ---------- 천장 정렬을 우리 상태 머신으로 (D109) ----------
namespace
{
struct Track
{
  double max_turn{0}, moved{0};
};
}  // namespace

TEST(Align, AtStartDoesNotMove)
{
  // 12-15 실기: 가르치기 끝 = 시작점 위에서 Nav2 도킹 서버를 부르니 좌우로 빠르게 흔들다 실패 → 우리 정렬은 가까우면 안 움직임
  const auto t = teach();
  Sim sim(md::se2(-t.s_start + 0.002, -0.001, 0.2 * kPi / 180));     // 가르치기가 끝난 자리
  md::DockMachine m(common(), dock_params(t, 1, false), sim.logger());
  sim.run(m);
  ASSERT_TRUE(m.ok()) << m.why();
  EXPECT_TRUE(sim.logged("→ 그대로 (가까움)"));
  int moves = 0;
  for (const auto & l : sim.logs) {if (l.find("1/5 시작점에서") != std::string::npos) {++moves;}}
  EXPECT_EQ(moves, 1);
}

TEST(Align, FromOffGetsToStartThenDocks)
{
  const auto t = teach();
  struct Case {double along, lat, yaw_deg;};
  for (const Case c : {Case{-0.10, 0.15, 10.0}, Case{0.05, -0.12, -8.0}, Case{0.12, 0.0, 3.0}, Case{-0.15, 0.04, 0.0}}) {
    // along > 0 = 시작점보다 테이블 쪽 (뒤로 가야 함)
    const md::SE2 start = md::se2(-t.s_start + 0.002, -0.001, 0.2 * kPi / 180);
    Sim sim(md::se2_compose(start, md::se2(c.along, c.lat, c.yaw_deg * kPi / 180)));
    md::DockMachine m(common(), dock_params(t, 1, false), sim.logger());
    double max_turn = 0, th0 = sim.world.pose.th;
    // 정렬 중 가장 많이 돈 각 (180° 돌지 않고 뒤로 가는지)
    sim.under_x = -1e9;
    sim.under_th = th0;
    sim.run(m);
    max_turn = sim.worst_under * 180 / kPi;
    ASSERT_TRUE(m.ok()) << m.why() << " along " << c.along << " lat " << c.lat;
    EXPECT_TRUE(sim.logged("1/5 시작점에서"));
    EXPECT_LT(max_turn, std::fabs(c.yaw_deg) + 8.0) << "along " << c.along;   // 처음 틀어진 만큼 + 줄 기울임(6°) 안 — 옆으로 가려고 크게 안 돎
    const auto & r = m.all_results().at(0);
    EXPECT_LT(std::fabs(r.lat_mm), 5.0);
    EXPECT_LT(std::fabs(r.along_mm), 5.0);
  }
}

TEST(Align, CeilingHiddenFailsSafely)
{
  const auto t = teach();
  Sim sim(md::se2(-t.s_start, 0, 0));
  sim.world.mk[1].p[2] = -10.0;                                    // 천장 마커가 안 보임 (카메라 뒤로)
  md::DockMachine m(common(), dock_params(t, 1, false), sim.logger());
  sim.run(m);
  EXPECT_FALSE(m.ok());
  EXPECT_TRUE(sim.logged("천장 마커가 안 보임"));
  EXPECT_NEAR(sim.world.pose.x, -t.s_start, 1e-6);                // 안 움직임
}
