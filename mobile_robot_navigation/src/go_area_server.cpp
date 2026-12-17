// go_area_server: 자리로 가기 액션 서버 (12-17 C++ 전환, 예전 파이썬 go_area 스크립트를 대신함).
//   액션 /go_area (mobile_robot_interfaces/action/GoArea): [빠지기] → Nav2 → [도킹]. 판단은 go_area_core (ROS 없음, gtest).
//   Nav2 opennav_docking 의 DockRobot (대기 자리까지 이동 → 도킹) 과 같은 구조. 도킹 노드는 자리마다 다른 실행 파일 → 자식으로 돌림.
//   켜기: navigation.launch.xml 이 같이 켬 (go_area:=true 기본). 시험:
//     ros2 action send_goal /go_area mobile_robot_interfaces/action/GoArea "{area: openarm}" --feedback
// 안전:
//   - 취소 = Nav2 목표 취소 + 도킹 자식에 SIGINT (도킹 노드가 바퀴 0 을 보내고 끝남) → 둘 다 선 뒤에만 CANCELED.
//   - 이 서버가 죽어도 도킹 자식은 SIGINT 를 받음 (PR_SET_PDEATHSIG). Nav2 목표는 Ctrl+C 때 취소하고 끝냄.
//   - 도킹·언도킹 중에는 상태 파일을 unknown 으로 (중간에 끝나면 다음 go_area 가 움직이지 않음).
#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mobile_robot_interfaces/action/go_area.hpp"
#include "mobile_robot_navigation/go_area.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace ga = mobile_robot_navigation::goarea;
using GoArea = mobile_robot_interfaces::action::GoArea;
using GoalHandle = rclcpp_action::ServerGoalHandle<GoArea>;
using ComputePath = nav2_msgs::action::ComputePathToPose;
using NavTo = nav2_msgs::action::NavigateToPose;
using NavThru = nav2_msgs::action::NavigateThroughPoses;
using namespace std::chrono_literals;

namespace
{
std::atomic<bool> g_sigint{false};
void on_sigint(int) {g_sigint = true;}

void say(const std::string & icon, const std::string & text)
{
  char b[16];
  std::time_t t = std::time(nullptr);
  std::strftime(b, sizeof(b), "%H:%M:%S", std::localtime(&t));
  std::printf("%s %s %s\n", b, icon.c_str(), text.c_str());
  std::fflush(stdout);
}

std::string home(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * h = std::getenv("HOME");
    return std::string(h ? h : "") + p.substr(1);
  }
  return p;
}

std::string slurp(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("파일을 못 읽음: " + path);}
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

geometry_msgs::msg::PoseStamped pose(double x, double y, double yaw, const rclcpp::Time & now)
{
  geometry_msgs::msg::PoseStamped p;
  p.header.frame_id = "map";
  p.header.stamp = now;
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2.0);
  p.pose.orientation.w = std::cos(yaw / 2.0);
  return p;
}
}  // namespace

class GoAreaServer : public rclcpp::Node
{
public:
  GoAreaServer()
  : Node("go_area_server")
  {
    const std::string share = ament_index_cpp::get_package_share_directory("mobile_robot_navigation");
    areas_file_ = declare_parameter<std::string>("areas_file", share + "/config/areas.yaml");
    docks_file_ = declare_parameter<std::string>("docks_file", share + "/config/docks.yaml");
    via_radius_ = declare_parameter("via_radius", 1.5);   // 경로가 이 안으로 지나가면 경유점을 넣음
    pass_radius_ = declare_parameter("pass_radius", 0.3); // 경유점에 이만큼 다가가야 '지남' (Nav2 기본 0.7)
    via_skip_ = declare_parameter("via_skip", 0.6);
    state_file_ = home(declare_parameter<std::string>("state_file", "~/.ros/mobile_dock_state"));
    stop_wait_ = declare_parameter("stop_wait", 10.0);    // 도킹 자식이 SIGINT 뒤 이만큼 안에 안 끝나면 SIGKILL

    plan_ac_ = rclcpp_action::create_client<ComputePath>(this, "compute_path_to_pose");
    to_ac_ = rclcpp_action::create_client<NavTo>(this, "navigate_to_pose");
    thru_ac_ = rclcpp_action::create_client<NavThru>(this, "navigate_through_poses");
    make_bt();

    server_ = rclcpp_action::create_server<GoArea>(
      this, "go_area",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const GoArea::Goal> g) {
        if (busy_.exchange(true)) {
          say("⛔", "go_area(" + g->area + ") 거절: 이미 하는 중");
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<GoalHandle>) {
        say("🛑", "취소 요청");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> gh) {
        if (worker_.joinable()) {worker_.join();}
        worker_ = std::thread([this, gh]() {execute(gh);});
      });
    say("🗺️", "go_area 서버 준비 (" + areas_file_ + ")");
  }

  ~GoAreaServer() override {stop_all();}

  // Ctrl+C: 하던 일 멈춤 (Nav2 목표 취소, 도킹 자식 SIGINT) 뒤 끝
  void stop_all()
  {
    stopping_ = true;
    if (worker_.joinable()) {worker_.join();}
  }

private:
  std::string areas_file_, docks_file_, state_file_, bt_file_;
  double via_radius_, pass_radius_, via_skip_, stop_wait_;
  rclcpp_action::Client<ComputePath>::SharedPtr plan_ac_;
  rclcpp_action::Client<NavTo>::SharedPtr to_ac_;
  rclcpp_action::Client<NavThru>::SharedPtr thru_ac_;
  rclcpp_action::Server<GoArea>::SharedPtr server_;
  std::thread worker_;
  std::atomic<bool> busy_{false}, stopping_{false};

  struct Abort
  {
    uint8_t code;
    std::string why;
  };

  bool cancelled(const std::shared_ptr<GoalHandle> & gh) const {return stopping_ || gh->is_canceling();}

  void feedback(const std::shared_ptr<GoalHandle> & gh, const std::string & stage, const std::string & msg,
    float dist = -1.0f)
  {
    auto f = std::make_shared<GoArea::Feedback>();
    f->stage = stage;
    f->message = msg;
    f->distance_remaining = dist;
    gh->publish_feedback(f);
  }

  void make_bt()
  {
    try {
      const std::string src = ament_index_cpp::get_package_share_directory("nav2_bt_navigator") +
        "/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml";
      const std::string dst = home("~/.ros/go_area_through_poses.xml");
      std::filesystem::create_directories(std::filesystem::path(dst).parent_path());
      std::ofstream(dst) << ga::bt_with_pass_radius(slurp(src), pass_radius_);
      bt_file_ = dst;
    } catch (const std::exception & e) {
      say("⚠️", std::string("경유점 BT 를 못 만듦 → Nav2 기본 BT (지남 반경 0.7 m): ") + e.what());
    }
  }

  ga::DockState read_state() const
  {
    std::ifstream f(state_file_);
    std::stringstream s;
    if (f) {s << f.rdbuf();}
    return ga::parse_state(s.str());
  }

  void write_state(const ga::DockState & st) const
  {
    std::filesystem::create_directories(std::filesystem::path(state_file_).parent_path());
    const std::string tmp = state_file_ + ".tmp";
    {
      std::ofstream f(tmp, std::ios::trunc);
      f << ga::state_text(st);
    }
    std::filesystem::rename(tmp, state_file_);              // 바꿔 쓰기는 한 번에 (중간에 꺼져도 반쪽 파일 없음)
  }

  void finish(const std::shared_ptr<GoalHandle> & gh, uint8_t code, bool docked, const std::string & msg)
  {
    auto r = std::make_shared<GoArea::Result>();
    r->code = code;
    r->docked = docked;
    r->message = msg;
    static const char * N[] = {"SUCCEEDED", "FAILED", "CANCELED", "REJECTED"};
    say(code == GoArea::Result::SUCCEEDED ? "✅" : code == GoArea::Result::CANCELED ? "🛑" : "⛔",
      std::string("go_area ") + N[code] + (msg.empty() ? "" : ": " + msg));
    if (code == GoArea::Result::SUCCEEDED) {
      gh->succeed(r);
    } else if (code == GoArea::Result::CANCELED && gh->is_canceling()) {
      gh->canceled(r);
    } else {
      gh->abort(r);
    }
    busy_ = false;
  }

  void execute(const std::shared_ptr<GoalHandle> gh)
  {
    const auto goal = gh->get_goal();
    const auto t0 = std::chrono::steady_clock::now();
    bool docked = false;
    try {
      const ga::Areas A = ga::parse_areas(slurp(areas_file_), slurp(docks_file_));
      const ga::Plan P = ga::plan(A, read_state(), goal->area, !goal->skip_dock);
      if (!P.ok) {throw Abort{GoArea::Result::REJECTED, P.why};}
      if (P.already) {
        finish(gh, GoArea::Result::SUCCEEDED, true, "이미 " + goal->area + " 에 도킹해 있음");
        return;
      }
      for (const auto & s : P.steps) {
        if (cancelled(gh)) {throw Abort{GoArea::Result::CANCELED, "취소됨"};}
        if (s.kind == ga::Step::UNDOCK) {
          feedback(gh, "빠지기", s.area + " 도킹 자리에서 빠짐");
          say("↩️", s.area + " 도킹 자리에서 먼저 빠짐");
          write_state({ga::DockState::UNKNOWN, s.area});
          run_dock(gh, *A.dock(s.dock), true);
          write_state({ga::DockState::UNDOCKED, ""});
        } else if (s.kind == ga::Step::NAV) {
          navigate(gh, A, *A.find(s.area));
        } else {
          feedback(gh, "도킹", s.area + " 도킹");
          write_state({ga::DockState::UNKNOWN, s.area});
          run_dock(gh, *A.dock(s.dock), false);
          write_state({ga::DockState::DOCKED, s.area});
          docked = true;
        }
      }
      const double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      finish(gh, GoArea::Result::SUCCEEDED, docked,
        goal->area + (docked ? " 도착·도킹 완료 (" : " 도착 (") + std::to_string(static_cast<int>(sec)) + "초)");
    } catch (const Abort & a) {
      finish(gh, cancelled(gh) && a.code != GoArea::Result::REJECTED ? GoArea::Result::CANCELED : a.code, false, a.why);
    } catch (const std::exception & e) {
      finish(gh, GoArea::Result::FAILED, false, e.what());
    }
  }

  // 자식 도킹 노드 (종료 코드 0 = 성공). 실패·취소면 Abort
  void run_dock(const std::shared_ptr<GoalHandle> & gh, const ga::Dock & d, bool undock)
  {
    std::string prefix, share;
    try {
      prefix = ament_index_cpp::get_package_prefix(d.package);
      share = ament_index_cpp::get_package_share_directory(d.package);
    } catch (const std::exception &) {
      throw Abort{GoArea::Result::FAILED, "도킹 패키지 없음: " + d.package};
    }
    const auto argv_s = ga::dock_argv(d, undock, prefix, share);
    std::string line;
    for (const auto & a : argv_s) {line += (line.empty() ? "" : " ") + a;}
    say("🔌", std::string(undock ? "언도킹" : "도킹") + " 시작: " + line);
    std::vector<char *> argv;
    for (const auto & a : argv_s) {argv.push_back(const_cast<char *>(a.c_str()));}
    argv.push_back(nullptr);
    const pid_t parent = getpid();
    const pid_t pid = fork();
    if (pid < 0) {throw Abort{GoArea::Result::FAILED, "도킹 노드를 못 켬 (fork)"};}
    if (pid == 0) {
      prctl(PR_SET_PDEATHSIG, SIGINT);                     // 서버가 죽으면 도킹 노드도 Ctrl+C 처럼 (바퀴 0 뒤 끝)
      if (getppid() != parent) {_exit(130);}
      signal(SIGINT, SIG_DFL);
      execv(argv[0], argv.data());
      std::perror("execv");
      _exit(127);
    }
    bool sent = false;
    auto t_sent = std::chrono::steady_clock::now();
    int status = 0;
    while (true) {
      const pid_t r = waitpid(pid, &status, WNOHANG);
      if (r == pid) {break;}
      if (r < 0) {throw Abort{GoArea::Result::FAILED, "도킹 노드 기다리기 실패"};}
      if (cancelled(gh) && !sent) {
        say("🛑", "도킹 노드에 Ctrl+C");
        kill(pid, SIGINT);
        sent = true;
        t_sent = std::chrono::steady_clock::now();
      }
      if (sent && std::chrono::steady_clock::now() - t_sent > std::chrono::duration<double>(stop_wait_)) {
        say("⚠️", "도킹 노드가 안 끝나서 강제로 끔 (바퀴는 twist_mux 0.5 초 뒤 멈춤)");
        kill(pid, SIGKILL);
        waitpid(pid, &status, 0);
        break;
      }
      std::this_thread::sleep_for(50ms);
    }
    const int code = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + (WIFSIGNALED(status) ? WTERMSIG(status) : 0);
    if (sent) {throw Abort{GoArea::Result::CANCELED, "취소됨 (도킹 노드 멈춤, 종료 코드 " + std::to_string(code) + ")"};}
    if (code != 0) {
      throw Abort{GoArea::Result::FAILED,
              std::string(undock ? "언도킹" : "도킹") + " 실패 (종료 코드 " + std::to_string(code) + ")"};
    }
  }

  template<class ActionT>
  typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr send(
    typename rclcpp_action::Client<ActionT>::SharedPtr ac, const typename ActionT::Goal & g,
    typename rclcpp_action::Client<ActionT>::SendGoalOptions opt, const std::string & what)
  {
    auto fut = ac->async_send_goal(g, opt);
    if (fut.wait_for(10s) != std::future_status::ready) {throw Abort{GoArea::Result::FAILED, what + " 요청 응답 없음"};}
    auto h = fut.get();
    if (!h) {throw Abort{GoArea::Result::FAILED, what + " 요청이 거절됨"};}
    return h;
  }

  // 결과를 기다림. 취소면 Nav2 목표를 취소하고 끝날 때까지 기다린 뒤 Abort
  template<class ActionT>
  typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult wait(
    const std::shared_ptr<GoalHandle> & gh, typename rclcpp_action::Client<ActionT>::SharedPtr ac,
    typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr h, double timeout_s, const std::string & what)
  {
    auto fut = ac->async_get_result(h);
    const auto t0 = std::chrono::steady_clock::now();
    while (fut.wait_for(50ms) != std::future_status::ready) {
      const bool late = timeout_s > 0 &&
        std::chrono::steady_clock::now() - t0 > std::chrono::duration<double>(timeout_s);
      if (cancelled(gh) || late) {
        say("🛑", "Nav2 목표 취소 (" + what + ")");
        auto c = ac->async_cancel_goal(h);
        c.wait_for(3s);
        fut.wait_for(5s);                                   // Nav2 가 바퀴를 세우고 결과를 낼 때까지
        if (late && !cancelled(gh)) {throw Abort{GoArea::Result::FAILED, what + " 시간 넘김"};}
        throw Abort{GoArea::Result::CANCELED, "취소됨 (Nav2 멈춤)"};
      }
    }
    return fut.get();
  }

  void navigate(const std::shared_ptr<GoalHandle> & gh, const ga::Areas & A, const ga::Area & g)
  {
    for (auto * ready : {static_cast<rclcpp_action::ClientBase *>(plan_ac_.get()),
        static_cast<rclcpp_action::ClientBase *>(to_ac_.get()), static_cast<rclcpp_action::ClientBase *>(thru_ac_.get())})
    {
      if (!ready->wait_for_action_server(10s)) {
        throw Abort{GoArea::Result::FAILED, "Nav2 서버 없음: navigation.launch 를 켰는지"};
      }
    }
    // 1) 지금 자리에서 경로 한 번 → 경유점 고르기
    feedback(gh, "경로", g.name + " 경로 계획");
    ComputePath::Goal req;
    req.goal = pose(g.x, g.y, g.yaw, now());
    req.use_start = false;
    auto ph = send<ComputePath>(plan_ac_, req, {}, "경로 계획");
    auto pr = wait<ComputePath>(gh, plan_ac_, ph, 15.0, "경로 계획");
    if (pr.code != rclcpp_action::ResultCode::SUCCEEDED || pr.result->path.poses.empty()) {
      throw Abort{GoArea::Result::FAILED, "경로를 못 찾음 (" + g.name + ") — RViz 에서 위치(2D Pose Estimate)를 찍었는지"};
    }
    std::vector<ga::XY> path;
    for (const auto & p : pr.result->path.poses) {path.push_back({p.pose.position.x, p.pose.position.y});}
    const auto names = ga::pick_vias(path, A, path.front(), via_radius_, via_skip_, ga::XY{g.x, g.y});
    std::string route = "지금";
    for (const auto & n : names) {route += " → " + n;}
    say("🧭", route + " → " + g.name + "  (경로 " + std::to_string(path.size()) + "점)");

    // 2) 가기 (경유점이 있으면 서지 않고 지나감)
    feedback(gh, "이동", route + " → " + g.name);
    auto last = std::make_shared<std::chrono::steady_clock::time_point>();
    const auto t0 = std::chrono::steady_clock::now();
    auto fb = [this, gh, last](float dist) {
        feedback(gh, "이동", "", dist);
        if (std::chrono::steady_clock::now() - *last > 3s) {
          *last = std::chrono::steady_clock::now();
          char b[48];
          std::snprintf(b, sizeof(b), "남은 %.1f m", dist);
          say("🚗", b);
        }
      };
    bool ok = false;
    if (!names.empty()) {
      NavThru::Goal ng;
      for (const auto & p : ga::through_poses(names, A, g)) {ng.poses.push_back(pose(p.x, p.y, p.yaw, now()));}
      ng.behavior_tree = bt_file_;
      rclcpp_action::Client<NavThru>::SendGoalOptions o;
      o.feedback_callback = [fb](auto, auto f) {fb(f->distance_remaining);};
      auto h = send<NavThru>(thru_ac_, ng, o, "navigate_through_poses");
      ok = wait<NavThru>(gh, thru_ac_, h, 0, "이동").code == rclcpp_action::ResultCode::SUCCEEDED;
    } else {
      NavTo::Goal ng;
      ng.pose = pose(g.x, g.y, g.yaw, now());
      rclcpp_action::Client<NavTo>::SendGoalOptions o;
      o.feedback_callback = [fb](auto, auto f) {fb(f->distance_remaining);};
      auto h = send<NavTo>(to_ac_, ng, o, "navigate_to_pose");
      ok = wait<NavTo>(gh, to_ac_, h, 0, "이동").code == rclcpp_action::ResultCode::SUCCEEDED;
    }
    if (!ok) {throw Abort{GoArea::Result::FAILED, "Nav2 실패 — 터미널의 Nav2 경고 확인"};}
    const int sec = static_cast<int>(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    say("✅", g.name + " 도착 (" + std::to_string(sec) + "초)");
    feedback(gh, "도착", g.name + " 도착", 0.0f);
  }
};

int main(int argc, char ** argv)
{
  // Ctrl+C 는 우리가 받아 Nav2 목표 취소·도킹 자식 정리 뒤 끝냄
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_sigint);
  std::signal(SIGTERM, on_sigint);
  auto node = std::make_shared<GoAreaServer>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  std::thread spin([&ex]() {ex.spin();});
  while (!g_sigint) {std::this_thread::sleep_for(100ms);}
  say("🛑", "끄는 중 (하던 일 멈춤)");
  node->stop_all();                                        // executor 가 돌 때 (Nav2 취소 응답을 받아야 함)
  ex.cancel();
  spin.join();
  rclcpp::shutdown();
  return 0;
}
