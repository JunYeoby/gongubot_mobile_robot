#include "mobile_robot_navigation/go_area.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iterator>
#include <cstdio>
#include <limits>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace mobile_robot_navigation::goarea
{

const Area * Areas::find(const std::string & n) const
{
  for (const auto & a : nodes) {
    if (a.name == n) {return &a;}
  }
  return nullptr;
}

const Dock * Areas::dock(const std::string & n) const
{
  for (const auto & d : docks) {
    if (d.name == n) {return &d;}
  }
  return nullptr;
}

namespace
{
std::vector<std::string> str_list(const YAML::Node & n, const std::string & what)
{
  std::vector<std::string> out;
  if (!n) {return out;}
  if (!n.IsSequence()) {throw std::runtime_error(what + " 는 목록이어야 함");}
  for (const auto & v : n) {out.push_back(v.as<std::string>());}
  return out;
}
}  // namespace

Areas parse_areas(const std::string & areas_yaml, const std::string & docks_yaml)
{
  Areas A;
  const YAML::Node r = YAML::Load(areas_yaml);
  const YAML::Node nodes = r["nodes"];
  if (!nodes || !nodes.IsMap()) {throw std::runtime_error("areas.yaml 에 nodes: 가 없음");}
  for (const auto & kv : nodes) {
    Area a;
    a.name = kv.first.as<std::string>();
    const YAML::Node v = kv.second;
    if (!v.IsMap()) {throw std::runtime_error("자리 " + a.name + " 는 {x, y, yaw, dock} 꼴이어야 함");}
    const bool hx = static_cast<bool>(v["x"]), hy = static_cast<bool>(v["y"]);
    if (hx != hy) {throw std::runtime_error("자리 " + a.name + ": x·y 는 같이 있어야 함");}
    a.ready = hx;
    if (hx) {
      a.x = v["x"].as<double>();
      a.y = v["y"].as<double>();
    }
    if (v["yaw"]) {
      a.yaw = v["yaw"].as<double>();
      a.has_yaw = true;
    }
    if (!hx && !v["yaw"]) {a.has_yaw = true;}            // 좌표 전(새 맵): 목적지로 취급, ready=false
    if (v["dock"]) {a.dock = v["dock"].as<std::string>();}
    A.nodes.push_back(a);
  }
  if (!docks_yaml.empty()) {
    const YAML::Node d = YAML::Load(docks_yaml)["docks"];
    if (d && d.IsMap()) {
      for (const auto & kv : d) {
        Dock k;
        k.name = kv.first.as<std::string>();
        const YAML::Node v = kv.second;
        if (!v["package"] || !v["exec"]) {throw std::runtime_error("도킹 " + k.name + ": package·exec 필요");}
        k.package = v["package"].as<std::string>();
        k.exec = v["exec"].as<std::string>();
        if (v["params_file"]) {k.params_file = v["params_file"].as<std::string>();}
        k.args = str_list(v["args"], "도킹 " + k.name + " args");
        k.undock_args = str_list(v["undock_args"], "도킹 " + k.name + " undock_args");
        A.docks.push_back(k);
      }
    }
  }
  for (const auto & a : A.nodes) {
    if (!a.dock.empty() && !A.dock(a.dock)) {
      throw std::runtime_error("자리 " + a.name + " 의 dock '" + a.dock + "' 가 docks.yaml 에 없음");
    }
  }
  return A;
}

DockState parse_state(const std::string & text)
{
  std::istringstream in(text);
  std::string k, area;
  in >> k >> area;
  DockState s;
  if (k.empty() || k == "undocked") {return s;}
  if (k == "docked") {
    s.kind = DockState::DOCKED;
    s.area = area;
  } else if (k == "unknown") {
    s.kind = DockState::UNKNOWN;
    s.area = area;
  } else {                                                 // 예전 형식: 파일에 자리 이름만 = 그 자리에 도킹
    s.kind = DockState::DOCKED;
    s.area = k;
  }
  return s;
}

std::string state_text(const DockState & s)
{
  if (s.kind == DockState::DOCKED) {return "docked " + s.area + "\n";}
  if (s.kind == DockState::UNKNOWN) {return "unknown " + s.area + "\n";}
  return "undocked\n";
}

Plan plan(const Areas & a, const DockState & s, const std::string & target, bool use_dock)
{
  Plan p;
  const Area * g = a.find(target);
  if (!g || !g->has_yaw) {
    std::string have;
    for (const auto & n : a.nodes) {
      if (n.has_yaw) {have += (have.empty() ? "" : ", ") + n.name;}
    }
    p.why = "모르는 자리 '" + target + "' (있는 것: " + have + ")";
    return p;
  }
  if (!g->ready) {
    p.why = "자리 " + target + " 좌표가 아직 없음 (새 맵에서 save_area 로 저장)";
    return p;
  }
  if (s.kind == DockState::UNKNOWN) {
    p.why = "도킹 상태를 모름 (" + s.area + " 도킹·언도킹이 중간에 끝남) → 로봇을 칸 밖으로 옮긴 뒤 "
      "rm ~/.ros/mobile_dock_state";
    return p;
  }
  const bool dock_here = use_dock && !g->dock.empty();
  if (s.kind == DockState::DOCKED && s.area == target && dock_here) {
    p.ok = p.already = true;
    return p;
  }
  if (s.kind == DockState::DOCKED) {
    const Area * from = a.find(s.area);
    if (!from || from->dock.empty()) {
      p.why = "도킹해 있는 자리 '" + s.area + "' 의 도킹 정보가 없음 (areas.yaml)";
      return p;
    }
    p.steps.push_back(Step{Step::UNDOCK, s.area, from->dock});
  }
  p.steps.push_back(Step{Step::NAV, target, ""});
  if (dock_here) {p.steps.push_back(Step{Step::DOCK, target, g->dock});}
  p.ok = true;
  return p;
}

std::vector<std::string> dock_argv(const Dock & d, bool undock, const std::string & pkg_prefix,
  const std::string & pkg_share)
{
  std::vector<std::string> v{pkg_prefix + "/lib/" + d.package + "/" + d.exec, "--ros-args"};
  if (!d.params_file.empty()) {
    v.push_back("--params-file");
    v.push_back(pkg_share + "/" + d.params_file);
  }
  for (const auto & s : undock ? d.undock_args : d.args) {
    v.push_back("-p");
    v.push_back(s);
  }
  return v;
}

std::vector<std::string> pick_vias(const std::vector<XY> & path, const Areas & a, XY start,
  double radius, double skip, std::optional<XY> goal)
{
  std::vector<std::pair<size_t, std::string>> hits;
  if (path.empty()) {return {};}
  for (const auto & v : a.nodes) {
    if (v.has_yaw || !v.ready) {continue;}
    size_t bi = 0;
    double bd = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.size(); ++i) {
      const double d = std::hypot(path[i].x - v.x, path[i].y - v.y);
      if (d < bd) {
        bd = d;
        bi = i;
      }
    }
    if (bd > radius) {continue;}
    if (std::hypot(start.x - v.x, start.y - v.y) < skip) {continue;}
    if (goal && std::hypot(goal->x - v.x, goal->y - v.y) < skip) {continue;}
    hits.emplace_back(bi, v.name);
  }
  std::stable_sort(hits.begin(), hits.end(), [](const auto & l, const auto & r) {return l.first < r.first;});
  std::vector<std::string> out;
  for (const auto & h : hits) {out.push_back(h.second);}
  return out;
}

std::vector<Pose2> through_poses(const std::vector<std::string> & names, const Areas & a, const Area & goal)
{
  std::vector<XY> pts;
  for (const auto & n : names) {
    const Area * v = a.find(n);
    if (!v) {throw std::runtime_error("경유점 없음: " + n);}
    pts.push_back({v->x, v->y});
  }
  pts.push_back({goal.x, goal.y});
  std::vector<Pose2> out;
  for (size_t k = 0; k + 1 < pts.size(); ++k) {
    out.push_back({pts[k].x, pts[k].y, std::atan2(pts[k + 1].y - pts[k].y, pts[k + 1].x - pts[k].x)});
  }
  out.push_back({goal.x, goal.y, goal.yaw});
  return out;
}

std::string bt_with_pass_radius(const std::string & xml, double radius)
{
  const std::regex pat(R"((<RemovePassedGoals\b[^>]*\bradius=")([^"]*)("))");
  const auto n = std::distance(std::sregex_iterator(xml.begin(), xml.end(), pat), std::sregex_iterator());
  if (n != 1) {
    throw std::runtime_error("RemovePassedGoals radius 를 " + std::to_string(n) + "곳에서 찾음 (1곳이어야 함)");
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%g", radius);
  std::smatch m;
  std::regex_search(xml, m, pat);                          // "$1" + 숫자는 $10 으로 읽혀서 직접 붙임
  return m.prefix().str() + m[1].str() + buf + m[3].str() + m.suffix().str();
}

Pose2 mean_pose(const std::vector<Pose2> & p)
{
  if (p.empty()) {throw std::runtime_error("자세가 하나도 없음");}
  double x = 0, y = 0, s = 0, c = 0;
  for (const auto & q : p) {
    x += q.x;
    y += q.y;
    s += std::sin(q.yaw);
    c += std::cos(q.yaw);
  }
  const double n = static_cast<double>(p.size());
  return {x / n, y / n, std::atan2(s, c)};
}

Pose2 back_off(const Pose2 & p, double back)
{
  return {p.x - back * std::cos(p.yaw), p.y - back * std::sin(p.yaw), p.yaw};
}

double max_spread(const std::vector<Pose2> & p, const Pose2 & mean)
{
  double m = 0;
  for (const auto & q : p) {m = std::max(m, std::hypot(q.x - mean.x, q.y - mean.y));}
  return m;
}

uint8_t Grid::at_xy(double x, double y) const
{
  const int col = static_cast<int>(std::floor((x - ox) / res));
  const int row = h - 1 - static_cast<int>(std::floor((y - oy) / res));
  if (col < 0 || row < 0 || col >= w || row >= h) {return 205;}
  return px[static_cast<size_t>(row) * w + col];
}

Grid load_grid(const std::string & map_yaml_text, const std::string & pgm)
{
  Grid g;
  const YAML::Node m = YAML::Load(map_yaml_text);
  g.res = m["resolution"].as<double>();
  g.ox = m["origin"][0].as<double>();
  g.oy = m["origin"][1].as<double>();
  // P5 머리: P5 w h max (주석 줄 가능) 한 칸 띄고 바이트
  size_t i = 0;
  auto token = [&]() {
      std::string t;
      while (i < pgm.size()) {
        if (pgm[i] == '#') {
          while (i < pgm.size() && pgm[i] != '\n') {++i;}
        } else if (std::isspace(static_cast<unsigned char>(pgm[i]))) {
          if (!t.empty()) {break;}
          ++i;
        } else {
          t += pgm[i++];
        }
      }
      return t;
    };
  if (token() != "P5") {throw std::runtime_error("pgm 이 P5 가 아님");}
  g.w = std::stoi(token());
  g.h = std::stoi(token());
  if (std::stoi(token()) != 255) {throw std::runtime_error("pgm 최대값이 255 가 아님");}
  ++i;                                                     // 머리 끝 한 칸
  if (pgm.size() < i + static_cast<size_t>(g.w) * g.h) {throw std::runtime_error("pgm 크기가 모자람");}
  g.px.assign(pgm.begin() + static_cast<long>(i), pgm.begin() + static_cast<long>(i) + g.w * g.h);
  return g;
}

double body_clearance(const Grid & g, double x, double y, double yaw, double hl, double hw)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  double best = std::numeric_limits<double>::infinity();
  for (int row = 0; row < g.h; ++row) {
    for (int col = 0; col < g.w; ++col) {
      if (g.px[static_cast<size_t>(row) * g.w + col] != 0) {continue;}
      const double X = g.ox + (col + 0.5) * g.res, Y = g.oy + (g.h - 1 - row + 0.5) * g.res;
      const double dx = X - x, dy = Y - y;
      const double qx = std::fabs(c * dx + s * dy) - hl, qy = std::fabs(-s * dx + c * dy) - hw;
      const double d = std::hypot(std::max(qx, 0.0), std::max(qy, 0.0)) + std::min(std::max(qx, qy), 0.0);
      best = std::min(best, d);
    }
  }
  return best - g.res / 2;
}

double point_clearance(const Grid & g, double x, double y)
{
  double best = std::numeric_limits<double>::infinity();
  for (int row = 0; row < g.h; ++row) {
    for (int col = 0; col < g.w; ++col) {
      if (g.px[static_cast<size_t>(row) * g.w + col] != 0) {continue;}
      best = std::min(best, std::hypot(g.ox + (col + 0.5) * g.res - x, g.oy + (g.h - 1 - row + 0.5) * g.res - y));
    }
  }
  return best - g.res / 2;
}

Spread spread_from_cov(double cxx, double cyy, double cyawyaw)
{
  return {std::sqrt(std::max(cxx, 0.0)) * 100, std::sqrt(std::max(cyy, 0.0)) * 100,
    std::sqrt(std::max(cyawyaw, 0.0)) * 180 / M_PI};
}

bool converged(const Spread & s, double xy_ok_cm, double yaw_ok_deg)
{
  return std::max(s.x_cm, s.y_cm) <= xy_ok_cm && s.yaw_deg <= yaw_ok_deg;
}

namespace
{
std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t");
  if (b == std::string::npos) {return "";}
  const auto e = s.find_last_not_of(" \t");
  return s.substr(b, e - b + 1);
}

std::string esc(const std::string & s)
{
  static const std::regex special(R"([.^$|()\[\]{}*+?\\])");
  return std::regex_replace(s, special, R"(\$&)");
}
}  // namespace

std::string set_area(const std::string & text, const std::string & name, const Pose2 & p, const std::string & note)
{
  char vals[96];
  std::snprintf(vals, sizeof(vals), "x: %.3f, y: %.3f, yaw: %.3f", p.x, p.y, p.yaw);
  const std::regex pat("^(\\s+)" + esc(name) + ":\\s*\\{([^}]*)\\}");
  std::vector<std::string> lines;
  {
    std::istringstream in(text);
    std::string l;
    while (std::getline(in, l)) {lines.push_back(l);}
  }
  const std::string tail = note.empty() ? "" : "   # " + note;
  for (auto & line : lines) {
    std::smatch m;
    if (std::regex_search(line, m, pat)) {
      std::string keep;
      std::istringstream kv(m[2].str());
      std::string item;
      while (std::getline(kv, item, ',')) {
        const std::string t = trim(item);
        if (t.empty()) {continue;}
        const std::string key = trim(t.substr(0, t.find(':')));
        if (key == "x" || key == "y" || key == "yaw") {continue;}
        keep += ", " + t;
      }
      line = m[1].str() + name + ": {" + vals + keep + "}" + tail;
      std::string out;
      for (const auto & l : lines) {out += l + "\n";}
      return out;
    }
  }
  std::string out;
  for (const auto & l : lines) {out += l + "\n";}
  return out + "  " + name + ": {" + vals + "}" + tail + "\n";
}

}  // namespace mobile_robot_navigation::goarea
