// 가르치기·도킹 상태 머신 (ROS 없음) — 12-15 D107 C++ 전환. 파이썬 dock_teach.py·dock_assembly.py 와 같은 순서·숫자.
// 노드는 매 틱(50 Hz)마다 Input 을 채워 step() → Output(바퀴 명령·로그·도킹 서버 요청)을 내보내기만 함.
// 시간은 초(노드의 steady 시계). 시뮬레이션 시험: test/test_dock_machine.cpp
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mobile_robot_docking/dock_core.hpp"
#include "mobile_robot_docking/scan_match.hpp"

namespace mobile_robot_docking
{

struct Frame
{
  Rec rec;
  double t{0};      // 받은 시각
};

struct Input
{
  double now{0};
  std::optional<SE2> odom;            // 마지막 /odom (없으면 nullopt)
  double odom_rx{-1e9};               // 마지막 /odom 받은 시각
  std::optional<std::string> arm;     // /arm/state (없으면 nullopt)
  std::vector<Frame> table, ceiling;  // 지난 틱 뒤로 새로 받은 사진 전부
  std::vector<Pts> scans;             // 지난 틱 뒤로 새로 받은 라이다 스캔 (로봇 좌표, 노드가 거름)
  std::optional<std::pair<bool, int>> align_result;   // 도킹 서버 결과가 이번 틱에 왔으면
};

struct Output
{
  bool send{false};
  double v{0}, w{0};
  std::string align_request;          // 비어 있지 않으면 이 dock_id 로 도킹 서버를 부름
  bool cancel_align{false};
};

using LogFn = std::function<void(const std::string & icon, const std::string & text)>;

struct Common
{
  Vec3 cam{0.13, 0.0, 0.61};
  double cam_pitch{36.0};
  double speed{0.03};
  bool need_arm{true};
  double odom_stale{0.5};
  double rate{50.0};
  // 명령이 odom 에 보이기까지 늦음 = /odom 와이파이(0.1~0.2초) + 바퀴가 따라가는 늦음. 그만큼 미리 멈춤 (D108)
  // 12-15 실기: 최저 회전 0.05 rad/s 에서 0.72° 넘어감 → 약 0.25초
  double lead{0.25};
};

// 공통: 멈춰 재기·줄 따라 가기·제자리 돌기·odom 끊김 확인
class MachineBase
{
public:
  MachineBase(Common c, LogFn log);
  virtual ~MachineBase() = default;
  bool finished() const {return finished_;}
  bool ok() const {return ok_;}
  const std::string & stage() const {return stage_;}       // 'ceiling' 이면 노드가 천장 마커를 도킹 서버로 넘김
  const std::string & why() const {return why_;}
  double odom_gap() const {return odom_gap_;}
  int odom_n() const {return odom_n_;}
  Output step(const Input & in);
  void abort(const std::string & why);                      // Ctrl+C·에러: 바퀴 0 + 끝

protected:
  virtual void tick(const Input & in) = 0;
  virtual void on_abort(const std::string &) {}             // 에러·Ctrl+C 때 기록 남기기 (가르치기 경로·도킹 jsonl)
  std::optional<double> last_table_t_;                      // 테이블 마커가 마지막으로 잡힌 시각
  bool arm_ok_now_{false};                                  // 이번 틱의 팔 판단 (반복 사이 확인용)
  std::string arm_text_{"None"};
  void finish(bool ok, const std::string & why = "");
  void say(const std::string & icon, const std::string & text) {if (log_) {log_(icon, text);}}
  SE2 pose() const;                                         // 끊겼으면 예외 (std::runtime_error)
  bool arm_ok(const Input & in) const;
  bool ready_check(const Input & in);                       // 준비 (최대 3초). true = 계속 기다림/끝남 판단은 안에서

  // ---- 멈춰 재기 ----
  void start_measure(const std::string & which, int frames, double timeout, double settle = 0.3);
  bool measuring() const {return meas_.active;}
  std::optional<Rec> measure_result() const {return meas_.result;}

  // ---- 줄 따라 ----
  void start_lane(const SE2 & goal, bool forward, double stop_at, double max_dist = 1.3, double steer_deg = 6.0,
    std::optional<Rec> live = std::nullopt);
  bool driving() const {return lane_.active;}
  SE2 lane_goal() const {return lane_.goal;}

  // ---- 라이다 모으기 (멈춘 채 secs 초) ----
  void start_scans(double secs);
  bool scanning() const {return scan_.active;}
  const Pts & scan_points() const {return scan_.acc;}
  int scan_count() const {return scan_.n;}

  // ---- 제자리 ----
  void start_turn(double heading, double tol_deg = 0.15, double timeout = 8.0);   // 예측으로 넘어감을 없애서 0.3 → 0.15° (D108)
  bool turning() const {return turn_.active;}

  void stop_wheels() {stop_ticks_ = 5;}
  void drive(double v, double w) {out_.send = true; out_.v = v; out_.w = w;}
  // 지난 lead 초 동안 보낸 명령으로 간 거리·돈 각 (odom 이 아직 못 보여 준 만큼, D108)
  std::pair<double, double> unseen_motion() const;

  Common c_;
  Quat cam_q_;
  Output out_;
  std::string stage_;
  double now_{0};
  std::optional<SE2> odom_;
  double odom_rx_{-1e9};

private:
  void run_measure(const Input & in);
  void run_lane(const Input & in);
  void run_turn(const Input & in);
  void run_scans(const Input & in);

  struct Meas
  {
    bool active{false};
    std::string which;
    int frames{0};
    double t_collect{0}, t_end{0};
    std::vector<Rec> recs;
    std::optional<Rec> result;
  } meas_;
  struct Lane
  {
    bool active{false};
    SE2 goal, p0;
    bool forward{true};
    double stop_at{0}, max_dist{1.3}, steer{6.0};
    std::optional<Rec> live;
  } lane_;
  struct Scans
  {
    bool active{false};
    double t_end{0};
    Pts acc;
    int n{0};
  } scan_;
  struct Turn
  {
    bool active{false};
    double heading{0}, tol{0}, t_end{0};
  } turn_;
  LogFn log_;
  bool finished_{false}, ok_{false};
  std::string why_;
  int stop_ticks_{0};
  struct Cmd {double t, v, w;};
  std::vector<Cmd> cmd_hist_;                               // 보낸 명령 (늦음 보상)
  std::optional<double> ready_t0_;
  double odom_gap_{0};
  int odom_n_{0};
  double last_odom_rx_{-1e9};
};

// ---------------- 가르치기 ----------------
struct TeachParams
{
  double max_back{1.2}, mid_margin{0.10}, start_extra{0.20};
  ScanParams scan;                    // 라이다 정답 스캔 (r 반지름 안)
  double lidar_secs{1.5};
};

struct PathPoint
{
  double t, s, lat, dth;
  std::string m;
  double x, y, z, yaw;
};

struct TeachResult
{
  Rec final_rec, mid, start_ceiling;
  std::optional<Rec> final_ceiling, mid_ceiling;
  double s_lost{0}, s_mid{0}, s_start{0};
  double mid_lat{0}, mid_dth{0}, start_lat{0}, start_dth{0};
  Pts lidar_final;                    // 최종 자리 라이다 (정답 스캔, trim 한 것). 비면 라이다 없음
  int lidar_scans{0};
};

class TeachMachine : public MachineBase
{
public:
  TeachMachine(Common c, TeachParams p, LogFn log);
  const TeachResult & result() const {return res_;}
  const std::vector<PathPoint> & path() const {return path_;}
  // 후진이 끝났을 때 (성공·실패) 한 번 true → 노드가 _path.json 을 씀
  bool path_ready() const {return path_ready_;}
  const std::string & path_result() const {return path_result_;}
  int gate_n() const {return gate_.n();}
  double gate_last_s() const {return gate_.last_s();}

protected:
  void tick(const Input & in) override;

private:
  enum class S {Ready, Final, FinalCeil, FinalLidar, Back, ToMid, Mid, MidCeil, ToStart, Start, Done};
  void back_done(const std::string & st);
  TeachParams p_;
  S s_{S::Ready};
  TeachResult res_;
  SE2 p0_;
  void on_abort(const std::string & why) override;
  BackGate gate_;
  std::vector<PathPoint> path_;
  double t_back_{0};
  bool path_ready_{false};
  std::string path_result_;
  double t0_{0};
};

// ---------------- 도킹 ----------------
struct DockParams
{
  Rec final_rec, mid_rec;
  double s_mid{0.3}, s_start{0.6};
  double tol_xy{0.01}, tol_yaw_deg{1.0}, mid_tol_lat{0.005}, side_back{0.20}, entry_steer{3.0};
  // 중간점에서 방향은 느슨하게 (D108): 들어가는 줄(3° 한도 직진)이 방향을 맞춤. 0.5° 는 40 cm 마커 각도 흔들림(0.28°)과 비슷해 왔다 갔다 함
  double mid_tol_yaw_deg{1.5};
  bool skip_align{false};
  int repeat{1};
  // 천장 정렬 (D109): 우리 상태 머신이 천장 마커 15장으로 시작점까지 얼마나 벗어났나 → 가까우면 그대로, 멀면 돌기·곧게·돌기.
  // Nav2 도킹 서버는 목표가 바로 밑이면 좌우로 빠르게 흔듦(12-15 실기) → 지도로 멀리서 올 때만 (use_dock_server)
  Rec start_ceiling;
  bool has_start_ceiling{false};
  bool use_dock_server{false};
  // 천장(3.7 m)은 옆이 잡음으로 몇 cm 씩 흔들림 → 천장으로는 앞뒤·방향만 맞추고, 옆은 10 cm 넘을 때만 (빠졌다 다시).
  // 나머지 옆은 중간점까지 줄(최대 6°)과 중간점 옆 고치기가 맞춤. 90° 돌아 옆으로 가지 않음 (12-15 시뮬: 잡음 6.6 cm 를 쫓아 81° 돎)
  double align_tol_xy{0.05}, align_tol_lat{0.10}, align_tol_yaw_deg{3.0}, align_side_back{0.20};
  int align_tries{3};
  Pts lidar_ref;                      // 가르칠 때 최종 자리 라이다 (없으면 라이다 비교 안 함)
  ScanParams scan;
  double lidar_secs{1.0};
  std::string align_dock_id{"assembly_align"};
};

struct RunResult
{
  int run{0};
  bool ok{false};
  std::string why;
  bool has_mid_first{false};
  double mid_along_mm{0}, mid_lat_mm{0}, mid_yaw_deg{0};
  int mid_fixes{0}, entries{0};
  bool has_final{false};
  double along_mm{0}, lat_mm{0}, yaw_deg{0}, sec{0};
  // 라이다 바깥 측정 (D108): 가르친 자리 기준 지금 로봇 (카메라 값과 같은 방향: 앞 +, 왼쪽 +)
  bool has_lidar{false}, lidar_ok{false};
  double lidar_along_mm{0}, lidar_lat_mm{0}, lidar_yaw_deg{0}, lidar_inlier{0}, lidar_rms_mm{0};
  std::string lidar_why;
};

class DockMachine : public MachineBase
{
public:
  DockMachine(Common c, DockParams p, LogFn log);
  // 한 판이 끝날 때마다 하나씩 (노드가 jsonl 에 씀). take 하면 비움
  std::vector<RunResult> take_results();
  const std::vector<RunResult> & all_results() const {return all_;}

protected:
  void tick(const Input & in) override;

private:
  enum class S {Ready, Align, AlignMeasure, AlignMove, ToMid, Seek, MidMeasure, MidFix, Enter, FinMeasure, Retreat, FinishTurn, FinishAlong,
    Verify, VerifyLidar, Undock, Pause, Done};
  void on_abort(const std::string & why) override;
  void begin_run();
  void start_to_mid();
  void start_mid();
  void mid_next();
  void start_enter();
  void finish_along();
  void start_verify();
  void end_run(bool ok, const std::string & why);
  void summary();
  std::string fix_kind_;
  int fix_step_{0};
  double fx_{0};
  bool run_open_{false};
  DockParams p_;
  S s_{S::Ready};
  int run_{0}, k_{0}, entry_{0};
  RunResult cur_;
  std::vector<RunResult> pending_, all_;
  double t_run0_{0}, pause_until_{0};
  SE2 final_, fin_;
  ForwardGate seek_{5, 0.15};
  SE2 seek_p0_;
  bool align_wait_{false};
  bool verify_good_{false};
  std::optional<SE2> start_goal_;     // 천장으로 잰 시작점 (odom). 있으면 중간점까지 이 줄로
  int align_try_{0}, align_step_{0};
  bool align_turn_{false}, align_side_{false}, align_along_{false}, align_fwd_{true};
  ScanRef lidar_ref_;
  bool has_lidar_ref_{false};
};

}  // namespace mobile_robot_docking
