// 가르치기·도킹 상태 머신 (ROS 없음) — 파이썬 dock_base/dock_teach/dock_assembly 와 같은 순서·숫자·로그 (12-15 D107)
#include "mobile_robot_docking/dock_machine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <stdexcept>

namespace mobile_robot_docking
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
double deg(double r) {return r * 180.0 / kPi;}
double rad(double d) {return d * kPi / 180.0;}

std::string fmt(const char * f, ...)
{
  char buf[512];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof(buf), f, ap);
  va_end(ap);
  return buf;
}

double hyp(const SE2 & a, const SE2 & b) {return std::hypot(a.x - b.x, a.y - b.y);}
}  // namespace

// ================= 공통 =================
MachineBase::MachineBase(Common c, LogFn log)
: c_(c), cam_q_(camera_quat(c.cam_pitch)), log_(std::move(log)) {}

Output MachineBase::step(const Input & in)
{
  out_ = Output{};
  now_ = in.now;
  if (in.odom_rx != last_odom_rx_) {            // 받은 개수·가장 긴 간격 (끊겨 멈출 때 원인 보기)
    if (odom_n_ > 0) {odom_gap_ = std::max(odom_gap_, in.odom_rx - last_odom_rx_);}
    last_odom_rx_ = in.odom_rx;
    ++odom_n_;
  }
  odom_ = in.odom;
  odom_rx_ = in.odom_rx;
  if (!in.table.empty()) {last_table_t_ = in.table.back().t;}
  arm_ok_now_ = arm_ok(in);
  arm_text_ = in.arm ? *in.arm : "None";
  if (!finished_) {
    try {
      if (meas_.active) {
        run_measure(in);
      } else if (lane_.active) {
        run_lane(in);
      } else if (turn_.active) {
        run_turn(in);
      } else if (scan_.active) {
        run_scans(in);
      } else {
        tick(in);
      }
    } catch (const std::exception & e) {
      say("⛔", e.what());
      abort(e.what());
    }
  }
  if (!out_.send && stop_ticks_ > 0) {          // 멈출 때 0 을 5번 (0.1초)
    out_.send = true;
    out_.v = out_.w = 0.0;
    --stop_ticks_;
  }
  cmd_hist_.push_back({now_, out_.send ? out_.v : 0.0, out_.send ? out_.w : 0.0});
  while (!cmd_hist_.empty() && cmd_hist_.front().t < now_ - 2 * c_.lead - 0.1) {cmd_hist_.erase(cmd_hist_.begin());}
  return out_;
}

std::pair<double, double> MachineBase::unseen_motion() const
{
  // 명령 i 는 다음 명령까지 유지됨 → [t_i, t_{i+1}) 중 (now − lead, now] 와 겹치는 만큼
  double d = 0, a = 0;
  const double from = now_ - c_.lead;
  for (size_t i = 0; i < cmd_hist_.size(); ++i) {
    const double t0 = std::max(cmd_hist_[i].t, from);
    const double t1 = i + 1 < cmd_hist_.size() ? cmd_hist_[i + 1].t : now_;
    if (t1 > t0) {
      d += cmd_hist_[i].v * (t1 - t0);
      a += cmd_hist_[i].w * (t1 - t0);
    }
  }
  return {d, a};
}

void MachineBase::abort(const std::string & why)
{
  if (finished_) {return;}
  on_abort(why);
  if (stage_ == "ceiling") {out_.cancel_align = true;}
  stage_.clear();
  finish(false, why);
}

void MachineBase::finish(bool ok, const std::string & why)
{
  finished_ = true;
  ok_ = ok;
  why_ = why;
  meas_.active = lane_.active = turn_.active = scan_.active = false;
  stop_wheels();
}

// ---- 라이다 모으기: 멈춘 채 secs 초 동안 온 스캔을 전부 합침 (여러 장 → 점이 촘촘, trim 이 1 cm 칸 평균) ----
void MachineBase::start_scans(double secs)
{
  stop_wheels();
  scan_ = Scans{};
  scan_.active = true;
  scan_.t_end = now_ + secs;
}

void MachineBase::run_scans(const Input & in)
{
  for (const auto & sc : in.scans) {
    scan_.acc.insert(scan_.acc.end(), sc.begin(), sc.end());
    ++scan_.n;
  }
  if (now_ >= scan_.t_end) {scan_.active = false;}
}

SE2 MachineBase::pose() const
{
  if (!odom_) {throw std::runtime_error("/odom 이 안 옴 (빅핑키 bringup 확인)");}
  const double age = now_ - odom_rx_;
  if (age > c_.odom_stale) {
    throw std::runtime_error(fmt("/odom 이 %.2f초 끊김 (한도 %.1f초) → 멈춤. 지금까지 %d개 받음, 그 전 가장 긴 간격 %.2f초",
      age, c_.odom_stale, odom_n_, odom_gap_));
  }
  return *odom_;
}

bool MachineBase::arm_ok(const Input & in) const
{
  if (!in.arm) {return !c_.need_arm;}
  return *in.arm == "idle";
}

bool MachineBase::ready_check(const Input & in)
{
  if (!ready_t0_) {ready_t0_ = now_;}
  if ((!in.arm || !in.odom) && now_ - *ready_t0_ < 3.0) {return false;}    // 최대 3초 기다림
  if (!in.odom) {
    say("⛔", "/odom 이 안 옴 (빅핑키 bringup 확인)");
    finish(false, "/odom 없음");
    return false;
  }
  if (!arm_ok(in)) {
    say("⛔", fmt("팔이 idle 이 아님 (%s) → \"핑키야, 제자리로 가\" 뒤 다시%s", in.arm ? in.arm->c_str() : "None",
      in.arm ? "" : " (팔 없이 시험이면 -p need_arm:=false)"));
    finish(false, "팔이 idle 이 아님");
    return false;
  }
  if (!in.arm) {say("🦾", "팔 상태 없음 → 팔 없이 도킹 (need_arm:=false). 멈춤은 Ctrl+C");}
  return true;
}

// ---- 멈춰 재기: 멈추고 settle 초 뒤부터 새 사진 frames 장 → 중앙값 + 흔들림. 절반도 못 모으면 없음 ----
void MachineBase::start_measure(const std::string & which, int frames, double timeout, double settle)
{
  stop_wheels();
  meas_ = Meas{};
  meas_.active = true;
  meas_.which = which;
  meas_.frames = frames;
  meas_.t_collect = now_ + settle;
  meas_.t_end = now_ + settle + timeout;
}

void MachineBase::run_measure(const Input & in)
{
  for (const auto & f : (meas_.which == "table" ? in.table : in.ceiling)) {
    if (f.t >= meas_.t_collect && static_cast<int>(meas_.recs.size()) < meas_.frames) {meas_.recs.push_back(f.rec);}
  }
  const bool full = static_cast<int>(meas_.recs.size()) >= meas_.frames;
  if (!full && now_ < meas_.t_end) {return;}
  meas_.active = false;
  if (static_cast<int>(meas_.recs.size()) < std::max(3, meas_.frames / 2)) {
    meas_.result.reset();
  } else {
    meas_.result = rec_stats(meas_.recs);
  }
}

// ---- 줄 따라 곧게 (파이썬 drive_lane) ----
void MachineBase::start_lane(const SE2 & goal, bool forward, double stop_at, double max_dist, double steer_deg,
  std::optional<Rec> live)
{
  lane_ = Lane{};
  lane_.active = true;
  lane_.goal = goal;
  lane_.p0 = pose();
  lane_.forward = forward;
  lane_.stop_at = stop_at;
  lane_.max_dist = max_dist;
  lane_.steer = steer_deg;
  lane_.live = live;
}

void MachineBase::run_lane(const Input & in)
{
  const SE2 p = pose();
  if (hyp(p, lane_.p0) > lane_.max_dist) {
    lane_.active = false;
    stop_wheels();
    throw std::runtime_error(fmt("%.0f cm 넘게 감 → 멈춤", lane_.max_dist * 100));
  }
  if (lane_.live && lane_.forward && !in.table.empty() && now_ - in.table.back().t <= 0.15) {
    const SE2 g2 = goal_from_marker(p, in.table.back().rec, *lane_.live, c_.cam, cam_q_);   // 가까울수록 믿을 만함
    const SE2 & g = lane_.goal;
    lane_.goal = se2(g.x + 0.15 * (g2.x - g.x), g.y + 0.15 * (g2.y - g.y), g.th + 0.15 * wrap(g2.th - g.th));
  }
  const double remain = lane_offset(p, lane_.goal)[0];
  // odom 은 lead 초 전 자세 → 그동안 보낸 명령만큼 더 갔음 (앞으로면 남은 거리가 줄어듦)
  const double remain_now = remain - unseen_motion().first;
  if ((lane_.forward && remain_now <= lane_.stop_at) || (!lane_.forward && remain_now >= lane_.stop_at)) {
    lane_.active = false;
    stop_wheels();
    return;
  }
  double v = lane_.forward ? c_.speed : -c_.speed;
  const double left = std::fabs(remain - lane_.stop_at);
  if (left < 0.05) {v = std::copysign(std::max(0.012, c_.speed * left / 0.05), v);}     // 끝 5 cm 천천히
  const auto cmd = lane_cmd(p, lane_.goal, v, lane_.steer);
  drive(cmd[0], cmd[1]);
}

// ---- 제자리 돌기 ----
void MachineBase::start_turn(double heading, double tol_deg, double timeout)
{
  turn_ = Turn{true, heading, rad(tol_deg), now_ + timeout};
}

void MachineBase::run_turn(const Input &)
{
  // odom 은 lead 초 전 방향 → 그동안 보낸 명령만큼 더 돌았음. 예측한 남은 각으로 멈춤 (D108)
  const double e = wrap(turn_.heading - pose().th) - unseen_motion().second;
  if (std::fabs(e) < turn_.tol || now_ >= turn_.t_end) {
    turn_.active = false;
    stop_wheels();
    return;
  }
  double w = std::max(-0.2, std::min(0.2, 1.5 * e));
  if (std::fabs(w) < 0.05) {w = std::copysign(0.05, e);}
  drive(0.0, w);
}

// ================= 가르치기 =================
TeachMachine::TeachMachine(Common c, TeachParams p, LogFn log)
: MachineBase(c, std::move(log)), p_(p), gate_(p.max_back, 0.5) {}

void TeachMachine::on_abort(const std::string & why)
{
  if (s_ == S::Back && !path_ready_) {          // 후진 중 끊겨 멈춰도 기록은 남김
    path_ready_ = true;
    path_result_ = "error: " + why;
  }
}

void TeachMachine::back_done(const std::string & st)
{
  path_ready_ = true;
  path_result_ = st;
  std::vector<const PathPoint *> tab;
  for (const auto & x : path_) {if (x.m == "table") {tab.push_back(&x);}}
  if (!tab.empty()) {
    const PathPoint & last = *tab.back();
    double g = 0, gs = 0;
    for (size_t i = 1; i < tab.size(); ++i) {
      if (tab[i]->t - tab[i - 1]->t > g) {g = tab[i]->t - tab[i - 1]->t; gs = tab[i - 1]->s;}
    }
    say("🗂️", fmt("후진 기록: id10 %zu장 (%.1f/s), 가장 긴 끊김 %.2f초 (%.1f cm 에서), 마지막 %.1f cm·%.1f초에 "
      "카메라 기준 x %+.1f·y %+.1f·z %.1f cm (odom 최대 간격 %.2f초)", tab.size(),
      static_cast<double>(tab.size()) / std::max(last.t, 0.1), g, gs * 100, last.s * 100, last.t, last.x * 100,
      last.y * 100, last.z * 100, odom_gap()));
  }
}

void TeachMachine::tick(const Input & in)
{
  switch (s_) {
    case S::Ready:
      if (!ready_check(in)) {return;}
      t0_ = now_;
      say("📏", "1/4 최종 자리: 테이블 아래 id10 30장 (로봇·마커 건드리지 않기)");
      start_measure("table", 30, 5.0);
      s_ = S::Final;
      return;
    case S::Final:
      if (!measure_result()) {
        say("⛔", "최종 자리에서 id10 이 안 보임 → 카메라·마커 확인 (docking.launch 켰는지)");
        finish(false, "최종 자리에서 id10 이 안 보임");
        return;
      }
      res_.final_rec = *measure_result();
      start_measure("ceiling", 30, 4.0, 0.0);
      s_ = S::FinalCeil;
      return;
    case S::FinalCeil: {
      res_.final_ceiling = measure_result();
      const Rec & f = res_.final_rec;
      say("✅", fmt("최종 id10: 거리 %.1f cm, 흔들림 %.2f mm·%.2f°%s", f.z * 100, f.z_std * 1000,
        deg(std::max({f.roll_std, f.pitch_std, f.yaw_std})), res_.final_ceiling ? "" : " (천장은 여기서 안 보임)"));
      start_scans(p_.lidar_secs);                 // 최종 자리 라이다 = 바깥 측정의 정답 (D108)
      s_ = S::FinalLidar;
      return;
    }
    case S::FinalLidar: {
      if (scan_count() == 0) {
        say("🛰️", "라이다 스캔이 안 옴 → 라이다 비교 없이 계속 (/scan·빅핑키 bringup 확인)");
      } else {
        res_.lidar_final = trim(scan_points(), p_.scan.r, p_.scan.max_ref, p_.scan.cell);
        res_.lidar_scans = scan_count();
        say("🛰️", fmt("최종 자리 라이다: 스캔 %d장 → 점 %zu개 (반지름 %.1f m)%s", scan_count(), res_.lidar_final.size(),
          p_.scan.r, res_.lidar_final.size() < 30 ? " — 점이 너무 적어 비교 못 할 수 있음" : ""));
      }
      p0_ = pose();                               // 줄 = 최종 자리의 방향
      say("⬅️", fmt("2/4 곧게 천천히 후진 (%.0f cm/s, 최대 %.0f cm) — id10 이 안 보일 때까지 기록", c_.speed * 100,
        p_.max_back * 100));
      gate_ = BackGate(p_.max_back, 0.5);
      t_back_ = now_;
      s_ = S::Back;
      return;
    }
    case S::Back: {
      const SE2 p = pose();
      const auto o = lane_offset(p, p0_);         // o[0] = 최종에서 뒤로 간 거리
      for (int k = 0; k < 2; ++k) {
        for (const auto & f : (k == 0 ? in.table : in.ceiling)) {
          path_.push_back({f.t - t_back_, o[0], o[1], o[2], k == 0 ? "table" : "ceiling", f.rec.x, f.rec.y, f.rec.z,
              f.rec.yaw});
        }
      }
      const std::string st = gate_.update(now_, last_table_t_, o[0]);
      if (st != "go") {
        stop_wheels();
        back_done(st);
        if (st == "no_marker") {
          say("⛔", "후진을 시작하자마자 id10 이 안 보임 → 멈춤");
          finish(false, "no_marker");
          return;
        }
        if (st == "too_far") {
          say("⛔", fmt("%.0f cm 빠져도 id10 이 계속 보임 → 멈춤 (max_back 을 늘려 다시)", p_.max_back * 100));
          finish(false, "too_far");
          return;
        }
        res_.s_lost = gate_.last_s();
        std::array<double, 2> plan{};
        try {
          plan = plan_teach(res_.s_lost, p_.mid_margin, p_.start_extra);
        } catch (const std::exception & e) {
          say("⛔", e.what());
          finish(false, e.what());
          return;
        }
        int n_t = 0, n_c = 0;
        for (const auto & x : path_) {(x.m == "table" ? n_t : n_c)++;}
        say("📍", fmt("id10 은 %.1f cm 까지 보임 (사진 %d장, 천장 %d장) → 중간점 %.1f cm, 시작점 %.1f cm", res_.s_lost * 100,
          n_t, n_c, plan[0] * 100, plan[1] * 100));
        res_.s_mid = plan[0];
        res_.s_start = plan[1];
        say("➡️", fmt("3/4 중간점으로 곧게 앞으로 (%.1f cm)", plan[0] * 100));
        start_lane(p0_, true, plan[0]);
        s_ = S::ToMid;
        return;
      }
      const auto cmd = lane_cmd(p, p0_, -c_.speed);
      drive(cmd[0], cmd[1]);
      return;
    }
    case S::ToMid:
      start_measure("table", 30, 5.0);
      s_ = S::Mid;
      return;
    case S::Mid:
      if (!measure_result()) {
        say("⛔", "중간점에서 id10 이 안 보임 → mid_margin 을 늘려 다시 (예: -p mid_margin:=0.15)");
        finish(false, "중간점에서 id10 이 안 보임");
        return;
      }
      res_.mid = *measure_result();
      start_measure("ceiling", 30, 4.0, 0.0);
      s_ = S::MidCeil;
      return;
    case S::MidCeil: {
      res_.mid_ceiling = measure_result();
      const auto o = lane_offset(pose(), p0_);
      res_.s_mid = o[0];
      res_.mid_lat = o[1];
      res_.mid_dth = o[2];
      const Rec & m = res_.mid;
      say("✅", fmt("중간점 id10: 거리 %.1f cm, 흔들림 %.2f·%.2f mm, %.2f° (최종에서 %.1f cm, 줄에서 옆 %+.1f mm)",
        m.z * 100, m.x_std * 1000, m.y_std * 1000, deg(m.yaw_std), o[0] * 100, o[1] * 1000));
      say("⬅️", fmt("4/4 시작점으로 곧게 후진 (%.1f cm)", res_.s_start * 100));
      start_lane(p0_, false, res_.s_start);
      s_ = S::ToStart;
      return;
    }
    case S::ToStart:
      start_measure("ceiling", 30, 5.0);
      s_ = S::Start;
      return;
    case S::Start: {
      if (!measure_result()) {
        say("⛔", "시작점에서 천장 id0 이 안 보임 → 천장 마커·조명 확인");
        finish(false, "시작점에서 천장 id0 이 안 보임");
        return;
      }
      res_.start_ceiling = *measure_result();
      const auto o = lane_offset(pose(), p0_);
      res_.s_start = o[0];
      res_.start_lat = o[1];
      res_.start_dth = o[2];
      say("✅", fmt("시작점 천장 id0: 거리 %.0f cm, 흔들림 거리 방향 %.1f mm (최종에서 %.1f cm, 줄에서 옆 %+.1f mm, 방향 %+.2f°)",
        res_.start_ceiling.z * 100, res_.start_ceiling.z_std * 1000, o[0] * 100, o[1] * 1000, deg(o[2])));
      s_ = S::Done;
      finish(true);
      return;
    }
    case S::Done:
      return;
  }
}

// ================= 도킹 =================
DockMachine::DockMachine(Common c, DockParams p, LogFn log)
: MachineBase(c, std::move(log)), p_(std::move(p))
{
  if (p_.lidar_ref.size() >= 30) {
    lidar_ref_ = prep(p_.lidar_ref, p_.scan);
    has_lidar_ref_ = lidar_ref_.B.size() >= 30;
  }
}

std::vector<RunResult> DockMachine::take_results()
{
  auto out = std::move(pending_);
  pending_.clear();
  return out;
}

void DockMachine::on_abort(const std::string & why)
{
  if (run_open_) {                               // 판 도중 에러·Ctrl+C 도 한 줄 남김
    run_open_ = false;
    cur_.ok = false;
    cur_.why = why;
    pending_.push_back(cur_);
    all_.push_back(cur_);
  }
}

void DockMachine::begin_run()
{
  ++run_;
  cur_ = RunResult{};
  cur_.run = run_;
  run_open_ = true;
  entry_ = 0;
  t_run0_ = now_;
  if (p_.repeat > 1) {say("🔁", fmt("%d/%d번째", run_, p_.repeat));}
  start_goal_.reset();
  if (!p_.skip_align || run_ > 1) {
    if (p_.use_dock_server || !p_.has_start_ceiling) {
      say("🧭", "1/5 천장 마커로 시작점 정렬 (Nav2 도킹 서버)");
      out_.align_request = p_.align_dock_id;
      stage_ = "ceiling";
      s_ = S::Align;
      return;
    }
    say("🧭", "1/5 천장 마커로 시작점 확인 (멈춘 채 15장)");
    align_try_ = 0;
    start_measure("ceiling", 15, 3.0);
    s_ = S::AlignMeasure;
    return;
  }
  start_to_mid();
}

void DockMachine::start_to_mid()
{
  const double d = p_.s_start - p_.s_mid;
  say("➡️", fmt("2/5 곧게 중간점까지 %.0f cm", d * 100));
  // 천장으로 잰 시작점이 있으면 그 줄(가르칠 때 곧게 빠진 줄)을 따라, 없으면 지금 방향으로 곧게
  start_lane(se2_compose(start_goal_ ? *start_goal_ : pose(), se2(d, 0, 0)), true, 0.0);
  s_ = S::ToMid;
}

void DockMachine::start_mid()
{
  ++entry_;
  cur_.entries = entry_;
  k_ = 0;
  mid_next();
}

void DockMachine::mid_next()
{
  ++k_;
  if (k_ <= 4) {
    start_measure("table", 15, 3.0);
    s_ = S::MidMeasure;
    return;
  }
  // 4번 고쳐도 딱 안 맞음: 옆이 한도 두 배 안이면 그대로 들어감 (파이썬 settle_mid 와 같음)
  const auto m = mid_check(pose(), final_from_mid(final_, -p_.s_mid));
  if (std::fabs(m.lat) <= 2 * p_.mid_tol_lat) {
    say("⚠️", fmt("중간점이 4번에도 딱 안 맞음 (옆 %+.1f mm) → 그대로 들어감", m.lat * 1000));
    start_enter();
    return;
  }
  say("⚠️", "중간점에서 줄을 못 맞춤");
  end_run(false, "중간점에서 줄을 못 맞춤");
}

void DockMachine::start_enter()
{
  say("🎯", fmt("4/5 줄 따라 거의 직진으로 %.0f cm (최대 %.0f° 기울임)", p_.s_mid * 100, p_.entry_steer));
  start_lane(final_, true, 0.0, 1.3, p_.entry_steer, p_.final_rec);
  s_ = S::Enter;
}

void DockMachine::finish_along()
{
  if (std::fabs(fx_) > 0.004) {
    start_lane(fin_, fx_ > 0, 0.0, 1.3, p_.entry_steer);
    s_ = S::FinishAlong;
    return;
  }
  start_verify();
}

void DockMachine::start_verify()
{
  start_measure("table", 15, 3.0);
  s_ = S::Verify;
}

void DockMachine::end_run(bool ok, const std::string & why)
{
  run_open_ = false;
  cur_.ok = ok;
  cur_.why = why;
  pending_.push_back(cur_);
  all_.push_back(cur_);
  if (!ok) {
    summary();
    finish(false, why.empty() ? "목표 밖" : why);
    return;
  }
  if (run_ < p_.repeat) {
    if (!arm_ok_now_) {
      say("⛔", fmt("팔이 idle 이 아님 (%s) → 반복 멈춤", arm_text_.c_str()));
      summary();
      finish(false, "팔이 idle 이 아님");
      return;
    }
    s_ = S::Undock;
    say("⬅️", fmt("시작점으로 곧게 빠짐 (%.0f cm)", p_.s_start * 100));
    start_lane(fin_, false, p_.s_start);
    return;
  }
  summary();
  s_ = S::Done;
  finish(true);
}

void DockMachine::summary()
{
  std::vector<const RunResult *> f;
  for (const auto & r : all_) {if (r.has_final) {f.push_back(&r);}}
  if (f.size() < 2) {return;}
  auto stat = [&](auto get) {
      double m = 0, mx = 0;
      for (auto * r : f) {m += get(*r); mx = std::max(mx, std::fabs(get(*r)));}
      m /= static_cast<double>(f.size());
      double s = 0;
      for (auto * r : f) {s += (get(*r) - m) * (get(*r) - m);}
      s = std::sqrt(s / static_cast<double>(f.size() - 1));
      return fmt("평균 %+.1f·퍼짐(표준편차) %.1f·최대 %.1f", m, s, mx);
    };
  say("📊", fmt("%zu판 — 앞뒤 mm %s / 옆 mm %s / 각도° %s", f.size(),
    stat([](const RunResult & r) {return r.along_mm;}).c_str(), stat([](const RunResult & r) {return r.lat_mm;}).c_str(),
    stat([](const RunResult & r) {return r.yaw_deg;}).c_str()));
  std::vector<const RunResult *> l;
  for (auto * r : f) {if (r->has_lidar && r->lidar_ok) {l.push_back(r);}}
  if (l.size() >= 2) {
    f = l;
    say("🛰️", fmt("라이다 %zu판 — 앞뒤 mm %s / 옆 mm %s / 각도° %s", l.size(),
      stat([](const RunResult & r) {return r.lidar_along_mm;}).c_str(),
      stat([](const RunResult & r) {return r.lidar_lat_mm;}).c_str(),
      stat([](const RunResult & r) {return r.lidar_yaw_deg;}).c_str()));
    say("🔍", fmt("카메라 − 라이다 — 앞뒤 mm %s / 옆 mm %s / 각도° %s",
      stat([](const RunResult & r) {return r.along_mm - r.lidar_along_mm;}).c_str(),
      stat([](const RunResult & r) {return r.lat_mm - r.lidar_lat_mm;}).c_str(),
      stat([](const RunResult & r) {return r.yaw_deg - r.lidar_yaw_deg;}).c_str()));
  }
}

void DockMachine::tick(const Input & in)
{
  switch (s_) {
    case S::Ready:
      if (!ready_check(in)) {return;}
      begin_run();
      return;
    case S::Align:
      if (!in.align_result) {return;}
      stage_.clear();
      if (!in.align_result->first) {
        const std::string why = fmt("천장 정렬 실패 (error %d)", in.align_result->second);
        say("⚠️", why + ": 천장 마커가 보이는지");
        end_run(false, why);
        return;
      }
      start_to_mid();
      return;
    case S::AlignMeasure: {
      if (!measure_result()) {
        say("⚠️", "천장 마커가 안 보임 (시작점 근처에서 천장 id0 이 보이게)");
        end_run(false, "천장 마커가 안 보임");
        return;
      }
      const SE2 p = pose();
      const SE2 goal = goal_from_marker(p, *measure_result(), p_.start_ceiling, c_.cam, cam_q_);
      start_goal_ = goal;
      const auto o = lane_offset(p, goal);
      const bool near = std::fabs(o[0]) <= p_.align_tol_xy && std::fabs(o[1]) <= p_.align_tol_lat &&
        std::fabs(o[2]) <= rad(p_.align_tol_yaw_deg);
      say("📏", fmt("1/5 시작점에서: 앞뒤 %+.1f cm, 옆 %+.1f cm, 방향 %+.1f°%s", -o[0] * 100, o[1] * 100, deg(o[2]),
        near ? " → 그대로 (가까움)" : ""));
      if (near) {
        start_to_mid();
        return;
      }
      if (align_try_ >= p_.align_tries) {
        if (std::fabs(o[0]) <= 2 * p_.align_tol_xy && std::fabs(o[1]) <= 2 * p_.align_tol_lat &&
          std::fabs(o[2]) <= rad(2 * p_.align_tol_yaw_deg))
        {
          say("⚠️", "천장 정렬이 딱 안 맞음 → 그대로 (중간점에서 다시 맞춤)");
          start_to_mid();
          return;
        }
        end_run(false, fmt("천장 정렬 실패 (%d번)", p_.align_tries));
        return;
      }
      ++align_try_;
      // 할 일: 방향(제자리) → 옆이 크면 줄 따라 빠졌다 다시, 아니면 앞뒤만 줄 따라 (줄 따라 = 최대 6° 기울임, 크게 안 돎)
      align_turn_ = std::fabs(o[2]) > rad(p_.align_tol_yaw_deg);
      align_side_ = std::fabs(o[1]) > p_.align_tol_lat;
      align_along_ = !align_side_ && std::fabs(o[0]) > p_.align_tol_xy;
      align_fwd_ = o[0] > 0;
      align_step_ = 0;
      s_ = S::AlignMove;
      return;
    }
    case S::AlignMove: {
      const SE2 & g = *start_goal_;
      if (align_step_ == 0) {
        align_step_ = 1;
        if (align_turn_) {
          start_turn(g.th);
          return;
        }
      }
      if (align_step_ == 1) {
        align_step_ = 2;
        if (align_side_) {
          const double remain = lane_offset(pose(), g)[0];
          if (remain < p_.align_side_back) {
            start_lane(g, false, p_.align_side_back);
            return;
          }
        } else if (align_along_) {
          start_lane(g, align_fwd_, 0.0);
          return;
        }
      }
      if (align_step_ == 2) {
        align_step_ = 3;
        if (align_side_) {
          start_lane(g, true, 0.0);
          return;
        }
      }
      start_measure("ceiling", 15, 3.0);
      s_ = S::AlignMeasure;
      return;
    }
    case S::ToMid:
      if (last_table_t_ && now_ - *last_table_t_ <= 0.5) {
        start_mid();
        return;
      }
      say("🔎", "id10 이 아직 안 보임 → 15 cm 까지 천천히 더");
      seek_ = ForwardGate(5, 0.15);
      seek_p0_ = pose();
      s_ = S::Seek;
      return;
    case S::Seek: {
      const std::string st = seek_.update(now_, last_table_t_, hyp(pose(), seek_p0_));
      if (st == "go") {
        drive(0.02, 0.0);
        return;
      }
      stop_wheels();
      if (st != "found") {
        say("⚠️", "중간점 근처에서 id10 이 안 잡힘");
        end_run(false, "중간점 근처에서 id10 이 안 잡힘");
        return;
      }
      start_mid();
      return;
    }
    case S::MidMeasure: {
      if (!measure_result()) {
        say("⚠️", "중간점에서 id10 이 안 보임");
        say("⚠️", "중간점에서 줄을 못 맞춤");
        end_run(false, "중간점에서 줄을 못 맞춤");
        return;
      }
      const SE2 p = pose();
      const SE2 mid_goal = goal_from_marker(p, *measure_result(), p_.mid_rec, c_.cam, cam_q_);
      final_ = final_from_mid(mid_goal, p_.s_mid);
      const auto mc = mid_check(p, mid_goal, p_.mid_tol_lat, 0.01, p_.mid_tol_yaw_deg);
      if (!cur_.has_mid_first) {
        cur_.has_mid_first = true;
        cur_.mid_along_mm = -mc.remain * 1000;
        cur_.mid_lat_mm = mc.lat * 1000;
        cur_.mid_yaw_deg = deg(mc.dth);
      }
      const char * what = mc.kind == "side" ? " → 옆: 줄 따라 빠졌다 다시" : mc.kind == "turn" ? " → 방향만" :
        mc.kind == "along" ? " → 앞뒤만" : "";
      say("📏", fmt("3/5 중간점 재기 (%d): 앞뒤 %+.1f cm, 옆 %+.1f mm, 방향 %+.2f°%s", k_, -mc.remain * 100, mc.lat * 1000,
        deg(mc.dth), what));
      if (mc.kind == "ok") {
        start_enter();
        return;
      }
      ++cur_.mid_fixes;
      fix_kind_ = mc.kind;
      fix_step_ = 0;
      s_ = S::MidFix;
      if (mc.kind == "side") {
        start_lane(final_, false, p_.s_mid + p_.side_back);
      } else if (mc.kind == "turn") {
        start_turn(final_.th);
      } else {
        const double remain = lane_offset(p, final_)[0];
        if (std::fabs(remain - p_.s_mid) > 0.002) {start_lane(final_, remain > p_.s_mid, p_.s_mid);}
      }
      return;
    }
    case S::MidFix:
      if (fix_kind_ == "side" && fix_step_ == 0) {
        fix_step_ = 1;
        start_lane(final_, true, p_.s_mid);
        return;
      }
      mid_next();
      return;
    case S::Enter:
      final_ = lane_goal();
      start_measure("table", 15, 3.0);
      s_ = S::FinMeasure;
      return;
    case S::FinMeasure: {
      if (!measure_result()) {
        say("⚠️", "최종에서 id10 이 안 보임");
        end_run(false, "최종에서 id10 이 안 보임");
        return;
      }
      const SE2 p = pose();
      fin_ = goal_from_marker(p, *measure_result(), p_.final_rec, c_.cam, cam_q_);
      const auto o = lane_offset(p, fin_);
      fx_ = o[0];
      if ((std::fabs(o[1]) <= p_.tol_xy && std::fabs(o[2]) <= rad(3.0)) || entry_ == 3) {
        if (std::fabs(o[2]) > rad(0.5)) {         // 작은 각만 (3° 넘으면 위에서 빠졌다 다시)
          start_turn(fin_.th);
          s_ = S::FinishTurn;
          return;
        }
        finish_along();
        return;
      }
      say("↩️", fmt("최종 옆 %+.1f cm·%+.1f° → 중간점으로 곧게 빠졌다 다시", o[1] * 100, deg(o[2])));
      start_lane(fin_, false, p_.s_mid);
      s_ = S::Retreat;
      return;
    }
    case S::Retreat:
      start_mid();
      return;
    case S::FinishTurn:
      finish_along();
      return;
    case S::FinishAlong:
      start_verify();
      return;
    case S::Verify: {
      if (!measure_result()) {
        say("⚠️", "확인 실패: id10 이 안 보임");
        end_run(false, "확인 실패: id10 이 안 보임");
        return;
      }
      const SE2 p = pose();
      fin_ = goal_from_marker(p, *measure_result(), p_.final_rec, c_.cam, cam_q_);
      const auto o = lane_offset(p, fin_);
      const bool good = std::fabs(o[0]) <= p_.tol_xy && std::fabs(o[1]) <= p_.tol_xy &&
        std::fabs(o[2]) <= rad(p_.tol_yaw_deg);
      cur_.has_final = true;
      cur_.along_mm = -o[0] * 1000;
      cur_.lat_mm = o[1] * 1000;
      cur_.yaw_deg = deg(o[2]);
      cur_.sec = now_ - t_run0_;
      say(good ? "✅" : "⚠️", fmt("5/5 도킹 끝 %.0f초 · 가르친 자리에서: 앞뒤 %+.1f mm, 옆 %+.1f mm, 각도 %+.2f° "
        "(목표 ±%.0f mm·±%.0f°, 다시 들어감 %d번)", cur_.sec, cur_.along_mm, cur_.lat_mm, cur_.yaw_deg, p_.tol_xy * 1000,
        p_.tol_yaw_deg, cur_.entries - 1));
      if (!has_lidar_ref_) {
        end_run(good, "");
        return;
      }
      verify_good_ = good;                        // 라이다는 재기만 (도킹 판단은 카메라 그대로)
      start_scans(p_.lidar_secs);
      s_ = S::VerifyLidar;
      return;
    }
    case S::VerifyLidar: {
      const IcpResult r = icp(scan_points(), lidar_ref_, p_.scan);
      cur_.has_lidar = r.has_pose;
      cur_.lidar_ok = r.ok;
      cur_.lidar_why = r.why;
      if (!r.has_pose) {
        say("🛰️", "라이다 비교 못 함: " + r.why);
      } else {
        cur_.lidar_along_mm = r.x * 1000;
        cur_.lidar_lat_mm = r.y * 1000;
        cur_.lidar_yaw_deg = deg(r.th);
        cur_.lidar_inlier = r.inlier;
        cur_.lidar_rms_mm = r.rms * 1000;
        say("🛰️", fmt("라이다(바깥 측정): 앞뒤 %+.1f mm, 옆 %+.1f mm, 각도 %+.2f° (겹침 %.0f%%, 오차 %.1f mm) · "
          "카메라와 차이 앞뒤 %+.1f·옆 %+.1f mm·%+.2f°%s", cur_.lidar_along_mm, cur_.lidar_lat_mm, cur_.lidar_yaw_deg,
          r.inlier * 100, r.rms * 1000, cur_.along_mm - cur_.lidar_along_mm, cur_.lat_mm - cur_.lidar_lat_mm,
          cur_.yaw_deg - cur_.lidar_yaw_deg, r.ok ? "" : (" → 못 믿음: " + r.why).c_str()));
      }
      end_run(verify_good_, "");
      return;
    }
    case S::Undock:
      pause_until_ = now_ + 1.0;
      s_ = S::Pause;
      return;
    case S::Pause:
      if (now_ >= pause_until_) {begin_run();}
      return;
    case S::Done:
      return;
  }
}

}  // namespace mobile_robot_docking
