// 판을 쥐고 들고 내려놓는 도구 (두 팔). 실제 로봇 명령이라 C++로 둔다 (CONVENTIONS.md 7절).
//
//   plate_ctl status                      # 움직이지 않는다: 두 팔의 높이·그리퍼·오류를 읽는다
//   plate_ctl grip [--force 20]           # 그리퍼가 비활성이면 활성화한 뒤 닫고, 쥠이 확인되지 않으면 실패로 끝낸다. force는 쥐는 힘 [%] (20~60)
//   plate_ctl move --dz-mm 30 [--sec 6]   # 판을 쥔 채 두 팔을 동시에 올린다 (음수면 내린다)
//   plate_ctl release                     # 두 팔이 받침 높이에 있을 때만 그리퍼를 연다
//   plate_ctl pose                        # 움직이지 않는다: 두 팔의 현재 관절·TCP를 saved_poses.yaml 형식으로 출력한다
//   plate_ctl start --arm l|r [--vel 5] [--go 1]   # 출발 자세(saved_poses start)로 팔 하나를 관절 이동한다. --go 없이는 움직이지 않고 계획만 출력
//   plate_ctl knots --dz-mm 30 --out k.csv  # 움직이지 않는다: dz 이동의 역기구학 구간점을 파일로 저장 (ROS 2 시험 클라이언트가 읽는다)
//
// 두 팔의 IP는 configs/real.yaml에서 읽는다 (PC별 값은 configs/local/real.yaml, --real-config로 다른 파일).
// 받침 높이는 configs/local/saved_poses.yaml의 start TCP z다 (--poses로 다른 파일, --seat-z-l/--seat-z-r로 값을 직접 준다).
//   plate_ctl session                     # 연결을 유지한 채 표준 입력에서 명령을 한 줄씩 받는다: status, start, grip, move, release, quit
//                                         # 명령 사이에도 라이브 트윈 신호가 끊기지 않는다 (예: "grip --force 20")
//                                         # 카메라 화면을 보내는 live_camera도 함께 켜고 끈다 (--device /dev/video4, --live-camera 0이면 켜지 않는다)
// 연결된 동안 두 팔의 상태를 대시보드의 라이브 트윈으로도 보낸다 (--live-port 8766, 0이면 보내지 않는다. 다른 PC의 대시보드로 보내려면 --live-host <그 PC의 IP>).
// release는 두 팔 TCP 높이가 받침 높이에서 --tol-mm(기본 1.0) 안일 때만 연다. 이 조건을 끄는 인자는 없다:
// 판을 내려놓은 것을 확인하기 전에 열면 판이 떨어진다 (12.19에 50 mm 떨어짐).
// 비상정지는 사람이 잡는다. 이 도구는 이상이 보이면 StopMotion을 보내지만 비상정지를 대신하지 않는다.
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <iterator>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "arm.hpp"
#include "live_arms.hpp"
#include "live_camera_process.hpp"
#include "seat.hpp"
#include "twintilt/clock.hpp"
#include "twintilt/io/real_config.hpp"

using tilt_speed::Arm;

namespace {

constexpr double kPeriodSec = 0.008;                           // ServoJ 주기 (cmdT)
std::array<std::string, 2> g_ip;  // 두 팔의 IP (arm_l, arm_r). 소스에 쓰지 않고 configs/real.yaml에서 읽는다 (CONVENTIONS.md 6.2절)
const char* const kArmNames[2] = {"arm_l", "arm_r"};
constexpr int kSegments = 10;             // 역기구학을 미리 풀어 두는 구간 수
constexpr double kMaxStepDeg = 1.0;       // 구간 하나에서 관절이 바뀌어도 되는 최대 각도
constexpr double kMaxHeightGapMm = 1.0;   // 두 팔 높이 변화의 허용 차이 (판이 뒤틀리지 않게)
constexpr double kMaxMoveMm = 40.0;

using Args = std::map<std::string, std::string>;

std::string Get(const Args& a, const std::string& key, const std::string& fallback) {
  const auto it = a.find(key);
  return it == a.end() ? fallback : it->second;
}
double GetNumber(const Args& a, const std::string& key, const std::string& fallback) { return std::stod(Get(a, key, fallback)); }

Args ParseArgs(int argc, char** argv) {
  Args args;
  for (int i = 2; i < argc; ++i) {
    std::string k = argv[i];
    if (k.rfind("--", 0) != 0) throw std::invalid_argument("인자 형식 오류: " + k);
    if (i + 1 >= argc) throw std::invalid_argument(k + " 값이 없습니다");
    args[k.substr(2)] = argv[++i];
  }
  return args;
}

void Sleep(double sec) { std::this_thread::sleep_for(std::chrono::duration<double>(sec)); }

// 두 팔을 연결하고 상태를 한 번 읽는다
void Connect(Arm (&arm)[2]) {
  for (int a = 0; a < 2; ++a) {
    if (!arm[a].Connect(g_ip[a].c_str())) throw std::runtime_error(std::string("연결 실패: ") + g_ip[a].c_str());
  }
  Sleep(2.0);
  for (int a = 0; a < 2; ++a) {
    if (!arm[a].Read()) throw std::runtime_error("상태를 읽지 못했습니다");
  }
}

bool Refresh(Arm (&arm)[2]) {
  for (int a = 0; a < 2; ++a) {
    if (!arm[a].Read()) return false;
  }
  return true;
}

// 받침 높이 (TCP z [mm]). 인자로 주면 그 값, 아니면 saved_poses.yaml의 start
std::array<double, 2> SeatHeights(const Args& args) {
  const bool explicit_l = args.count("seat-z-l"), explicit_r = args.count("seat-z-r");
  if (explicit_l != explicit_r) throw std::invalid_argument("--seat-z-l과 --seat-z-r은 함께 줘야 합니다");
  if (explicit_l) return {GetNumber(args, "seat-z-l", "0"), GetNumber(args, "seat-z-r", "0")};
  return tilt_speed::LoadSeatHeights(Get(args, "poses", "configs/local/saved_poses.yaml"), g_ip[0].c_str(), g_ip[1].c_str());
}

void PrintStatus(const Arm (&arm)[2], const std::array<double, 2>* seat) {
  for (int a = 0; a < 2; ++a) {
    const auto& s = arm[a].state;
    std::printf("%s %s tool %d TCP [%.2f %.2f %.2f] 그리퍼 활성 %d 위치 %d motiondone %d 고장 %d | 오류 main %d sub %d 비상정지 %d 충돌 %d", kArmNames[a], g_ip[a].c_str(),
                static_cast<int>(s.tool), s.tl_cur_pos[0], s.tl_cur_pos[1], s.tl_cur_pos[2], static_cast<int>(s.gripper_active),
                static_cast<int>(s.gripper_position), static_cast<int>(s.gripper_motiondone), static_cast<int>(s.gripper_fault), s.main_code,
                s.sub_code, static_cast<int>(s.EmergencyStop), static_cast<int>(s.collisionState));
    if (seat) std::printf(" | 받침 대비 높이 %+.2f mm", s.tl_cur_pos[2] - (*seat)[a]);
    std::printf("\n");
  }
}

// ---------------------------------------------------------------- grip
bool WaitFor(Arm& arm, double timeout_sec, const std::function<bool(const Arm&)>& done) {
  const double t0 = twintilt::MonotonicSec();
  while (twintilt::MonotonicSec() - t0 < timeout_sec) {
    if (arm.Read() && done(arm)) return true;
    Sleep(0.1);
  }
  return false;
}

// 비활성이면 여닫는 명령이 먹지 않는다 (12.19, 12.20)
void ActivateGripper(Arm& arm, const char* name) {
  if (arm.state.gripper_active) return;
  std::printf("%s 그리퍼 활성화\n", name);
  if (arm.robot.ActGripper(1, 1) != 0) throw std::runtime_error("ActGripper 실패");
  if (!WaitFor(arm, 6.0, [](const Arm& r) { return r.state.gripper_active != 0; })) throw std::runtime_error("활성화되지 않았습니다");
}

int Grip(Arm (&arm)[2], const Args& args) {
  // 판이 그리퍼 안에서 roll로 밀려 (12.21~12.23) 힘을 바꿔 볼 수 있게 했다. 손잡이가 상하지 않는 힘은 재지 않아 60%까지만 받는다
  const double force = GetNumber(args, "force", "20");
  if (!(force >= 20.0 && force <= 60.0)) throw std::invalid_argument("--force는 20~60 (%)");
  std::printf("쥐는 힘 %d%%\n", static_cast<int>(force));
  for (int a = 0; a < 2; ++a) {
    if (arm[a].Bad()) throw std::runtime_error(std::string("로봇 오류: ") + g_ip[a].c_str());
    ActivateGripper(arm[a], kArmNames[a]);
  }
  for (int a = 0; a < 2; ++a) {
    if (arm[a].robot.MoveGripper(1, 0, 30, static_cast<int>(force), 10000, 1, 0, 0.0, 0, 0) != 0) throw std::runtime_error("MoveGripper(닫기) 실패");
    if (!WaitFor(arm[a], 10.0, [](const Arm& r) { return r.HoldingPlate(); })) {
      std::fprintf(stderr, "%s 쥠이 확인되지 않았습니다 (motiondone %d, 위치 %d)\n", kArmNames[a],
                   static_cast<int>(arm[a].state.gripper_motiondone), static_cast<int>(arm[a].state.gripper_position));
      return 1;
    }
  }
  Refresh(arm);
  PrintStatus(arm, nullptr);
  std::printf("grip 끝: 두 팔 모두 쥠 확인\n");
  return 0;
}

// ---------------------------------------------------------------- move
struct Knots {
  std::array<std::array<double, 6>, kSegments + 1> joints_deg;
};

// 현재 TCP에서 z만 dz[mm] 바꾼 자세들의 역기구학을 미리 모두 푼다. 풀리지 않거나 관절이 크게 바뀌면 예외
Knots SolveKnots(Arm& arm, double dz_mm) {
  Knots k;
  for (int j = 0; j < 6; ++j) k.joints_deg[0][j] = arm.state.jt_cur_pos[j];
  const auto& p = arm.state.tl_cur_pos;
  for (int i = 1; i <= kSegments; ++i) {
    DescPose pose(p[0], p[1], p[2] + dz_mm * i / kSegments, p[3], p[4], p[5]);
    const auto& prev = k.joints_deg[i - 1];
    JointPos ref(prev[0], prev[1], prev[2], prev[3], prev[4], prev[5]);
    JointPos out(0, 0, 0, 0, 0, 0);
    if (arm.robot.GetInverseKinRef(0, &pose, &ref, &out) != 0) throw std::runtime_error("역기구학이 풀리지 않았습니다");
    double worst = 0.0;
    for (int j = 0; j < 6; ++j) {
      k.joints_deg[i][j] = out.jPos[j];
      worst = std::max(worst, std::fabs(out.jPos[j] - prev[j]));
    }
    if (worst > kMaxStepDeg) throw std::runtime_error("역기구학 해가 구간 사이에서 " + std::to_string(worst) + "° 넘게 바뀝니다");
  }
  return k;
}

std::array<double, 6> At(const Knots& k, double s) {
  const double x = std::clamp(s, 0.0, 1.0) * kSegments;
  const int i = std::min(static_cast<int>(x), kSegments - 1);
  const double u = x - i;
  std::array<double, 6> r{};
  for (int j = 0; j < 6; ++j) r[j] = k.joints_deg[i][j] + (k.joints_deg[i + 1][j] - k.joints_deg[i][j]) * u;
  return r;
}

int Move(Arm (&arm)[2], const Args& args) {
  const double dz = GetNumber(args, "dz-mm", "nan");
  const double sec = GetNumber(args, "sec", "6");
  if (!std::isfinite(dz) || std::fabs(dz) < 0.5 || std::fabs(dz) > kMaxMoveMm) throw std::invalid_argument("--dz-mm은 0.5~40 mm (부호는 방향)");
  if (sec < 2.0 || sec > 30.0) throw std::invalid_argument("--sec은 2~30");
  for (int a = 0; a < 2; ++a) {
    if (arm[a].Bad()) throw std::runtime_error(std::string("로봇 오류: ") + g_ip[a].c_str());
    if (!arm[a].HoldingPlate()) throw std::runtime_error(std::string("판을 쥐고 있지 않습니다: ") + g_ip[a].c_str());
  }
  const Knots knots[2] = {SolveKnots(arm[0], dz), SolveKnots(arm[1], dz)};
  const double z0[2] = {arm[0].state.tl_cur_pos[2], arm[1].state.tl_cur_pos[2]};
  std::printf("이동 %+.1f mm, %.1f초: 시작 z arm_l %.2f arm_r %.2f\n", dz, sec, z0[0], z0[1]);

  std::string why;
  int late = 0;
  double worst_gap = 0.0;
  std::vector<double> servoj_ms[2], period_ms;  // ServoJ 호출 한 번의 시간, 주기 간격 (ROS 2 경로와 같은 형식으로 비교하려는 기록)
  auto prev_tick = std::chrono::steady_clock::now();
  for (int a = 0; a < 2 && why.empty(); ++a) {
    if (arm[a].robot.ServoMoveStart(0) != 0) why = "ServoMoveStart 실패";
  }
  const int n = static_cast<int>(sec / kPeriodSec);
  const double t0 = twintilt::MonotonicSec();
  auto next = std::chrono::steady_clock::now();
  for (int k = 1; k <= n + 60 && why.empty(); ++k) {  // 끝난 뒤 0.5초 더 목표를 유지해 도착을 기다린다
    const double u = std::min(static_cast<double>(k) / n, 1.0);
    const double s = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u);
    for (int a = 0; a < 2 && why.empty(); ++a) {
      if (!arm[a].Read()) why = "상태 읽기 실패";
      else if (arm[a].Bad()) why = std::string("로봇 오류 ") + g_ip[a].c_str();
      else if (!arm[a].HoldingPlate()) why = std::string("파지 풀림 ") + g_ip[a].c_str();
    }
    if (why.empty()) {
      const double gap = std::fabs((arm[0].state.tl_cur_pos[2] - z0[0]) - (arm[1].state.tl_cur_pos[2] - z0[1]));
      worst_gap = std::max(worst_gap, gap);
      if (gap > kMaxHeightGapMm) why = "두 팔 높이 변화 차이 " + std::to_string(gap) + " mm";
    }
    for (int a = 0; a < 2 && why.empty(); ++a) {
      const auto j = At(knots[a], s);
      JointPos jp(j[0], j[1], j[2], j[3], j[4], j[5]);
      ExaxisPos ext(0, 0, 0, 0);
      const auto c0 = std::chrono::steady_clock::now();
      if (arm[a].robot.ServoJ(&jp, &ext, 0, 0, static_cast<float>(kPeriodSec), 0, 0, 0, 0) != 0) why = "ServoJ 오류";
      servoj_ms[a].push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count());
    }
    if (twintilt::MonotonicSec() - t0 > sec * 3.0 + 3.0) why = "시간 초과";
    {
      const auto now = std::chrono::steady_clock::now();
      period_ms.push_back(std::chrono::duration<double, std::milli>(now - prev_tick).count());
      prev_tick = now;
    }
    next += std::chrono::microseconds(8000);
    if (next > std::chrono::steady_clock::now()) std::this_thread::sleep_until(next);
    else { ++late; next = std::chrono::steady_clock::now(); }
  }
  for (int a = 0; a < 2; ++a) arm[a].robot.ServoMoveEnd(0);
  if (!why.empty()) for (int a = 0; a < 2; ++a) arm[a].robot.StopMotion();
  Sleep(1.0);
  Refresh(arm);
  std::printf("중단 사유: %s | 늦은 주기 %d | 높이 변화 차이 최대 %.3f mm\n", why.empty() ? "None" : why.c_str(), late, worst_gap);
  const auto pct = [](std::vector<double> v, double q) { if (v.empty()) return 0.0; std::sort(v.begin(), v.end()); return v[std::min(v.size() - 1, static_cast<size_t>(v.size() * q))]; };
  for (int a = 0; a < 2; ++a) std::printf("  %s ServoJ 호출 중앙 %.2f p95 %.2f p99 %.2f 최대 %.2f ms\n", kArmNames[a], pct(servoj_ms[a], 0.5), pct(servoj_ms[a], 0.95), pct(servoj_ms[a], 0.99), pct(servoj_ms[a], 1.0));
  if (period_ms.size() > 1) { period_ms.erase(period_ms.begin()); std::printf("  주기 간격 중앙 %.2f p99 %.2f 최대 %.2f ms\n", pct(period_ms, 0.5), pct(period_ms, 0.99), pct(period_ms, 1.0)); }
  for (int a = 0; a < 2; ++a) std::printf("  %s 이동 %+.2f mm (목표 %+.1f)\n", kArmNames[a], arm[a].state.tl_cur_pos[2] - z0[a], dz);
  return why.empty() ? 0 : 1;
}

// 구간점 저장. 열: arm,ip,i,j1..j6 (i = 0..kSegments). 움직이지 않는다
int WriteKnots(Arm (&arm)[2], const Args& args) {
  const double dz = GetNumber(args, "dz-mm", "nan");
  if (!std::isfinite(dz) || std::fabs(dz) < 0.5 || std::fabs(dz) > kMaxMoveMm) throw std::invalid_argument("--dz-mm은 0.5~40 mm (부호는 방향)");
  const std::string path = Get(args, "out", "");
  if (path.empty()) throw std::invalid_argument("--out 파일이 필요합니다");
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (!f) throw std::runtime_error("파일을 열 수 없습니다: " + path);
  std::fprintf(f, "arm,ip,i,j1,j2,j3,j4,j5,j6,tcp_z\n");
  for (int a = 0; a < 2; ++a) {
    const Knots k = SolveKnots(arm[a], dz);
    for (int i = 0; i <= kSegments; ++i) {
      std::fprintf(f, "%s,%s,%d", kArmNames[a], g_ip[a].c_str(), i);
      for (int j = 0; j < 6; ++j) std::fprintf(f, ",%.6f", k.joints_deg[i][j]);
      std::fprintf(f, ",%.3f\n", arm[a].state.tl_cur_pos[2] + dz * i / kSegments);
    }
  }
  std::fclose(f);
  std::printf("구간점 저장: %s (dz %+.1f mm, 구간 %d, 로봇은 움직이지 않았습니다)\n", path.c_str(), dz, kSegments);
  return 0;
}

// ---------------------------------------------------------------- start
// 출발 자세(saved_poses.yaml의 start)로 팔 하나를 MoveJ로 보낸다. 관절 보간이라 중간 경로를 미리 알 수 없어서
// 팔 하나씩, 낮은 속도로만 하고 --go 1을 줘야 움직인다 (주지 않으면 계획만 출력한다).
// 판을 쥐고 있으면 거부한다. 도착은 관절 오차 0.2°와 TCP 위치(시작 자세와 2 mm)로 확인한다.
int GoStart(Arm (&arm)[2], const Args& args) {
  const std::string which = Get(args, "arm", "");
  if (which != "l" && which != "r") throw std::invalid_argument("--arm l 또는 --arm r이 필요합니다 (한 번에 팔 하나)");
  const int a = which == "l" ? 0 : 1;
  const double vel = GetNumber(args, "vel", "5");
  if (vel < 1.0 || vel > 20.0) throw std::invalid_argument("--vel은 1~20 (%)");
  const bool go = Get(args, "go", "0") == "1";

  const YAML::Node node = YAML::LoadFile(Get(args, "poses", "configs/local/saved_poses.yaml"))["start"][g_ip[a].c_str()];
  if (!node || !node["joint_deg"] || node["joint_deg"].size() != 6 || !node["tcp"] || node["tcp"].size() < 3) {
    throw std::runtime_error(std::string("start에 joint_deg·tcp가 없습니다: ") + g_ip[a].c_str());
  }
  double target[6];
  for (int j = 0; j < 6; ++j) target[j] = node["joint_deg"][j].as<double>();
  const double tcp_target[3] = {node["tcp"][0].as<double>(), node["tcp"][1].as<double>(), node["tcp"][2].as<double>()};
  JointPos jp(target[0], target[1], target[2], target[3], target[4], target[5]);

  // 저장된 관절과 TCP가 서로 맞는지 (오래되었거나 잘못된 자세인지) 순기구학으로 확인한다
  DescPose fk;
  if (arm[a].robot.GetForwardKin(&jp, &fk) != 0) throw std::runtime_error("순기구학 계산 실패");
  const double fk_err = std::sqrt(std::pow(fk.tran.x - tcp_target[0], 2) + std::pow(fk.tran.y - tcp_target[1], 2) + std::pow(fk.tran.z - tcp_target[2], 2));
  std::printf("%s: 목표 관절 [%.2f %.2f %.2f %.2f %.2f %.2f], 목표 TCP [%.1f %.1f %.1f] (관절과 TCP 일치 오차 %.2f mm)\n", kArmNames[a], target[0], target[1], target[2],
              target[3], target[4], target[5], tcp_target[0], tcp_target[1], tcp_target[2], fk_err);
  double worst = 0.0;
  std::printf("  현재 관절 [");
  for (int j = 0; j < 6; ++j) {
    std::printf("%s%.2f", j ? " " : "", arm[a].state.jt_cur_pos[j]);
    worst = std::max(worst, std::fabs(arm[a].state.jt_cur_pos[j] - target[j]));
  }
  std::printf("], 현재 TCP [%.1f %.1f %.1f], 가장 큰 관절 차이 %.1f°\n", arm[a].state.tl_cur_pos[0], arm[a].state.tl_cur_pos[1], arm[a].state.tl_cur_pos[2], worst);

  if (arm[a].Bad()) throw std::runtime_error(std::string("로봇 오류: ") + g_ip[a].c_str());
  if (fk_err > 2.0) throw std::runtime_error("저장된 관절과 TCP가 맞지 않습니다. 이 자세는 쓰지 않습니다");
  for (int b = 0; b < 2; ++b) {
    if (arm[b].HoldingPlate()) throw std::runtime_error(std::string("판을 쥐고 있습니다 (") + g_ip[b].c_str() + "). 쥔 채로는 출발 자세로 보내지 않습니다");
  }
  if (!go) {
    std::printf("계획만 출력했습니다 (속도 %.0f%%). 움직이려면 --go 1을 주세요. 로봇은 움직이지 않았습니다\n", vel);
    return 0;
  }
  std::printf("이동 시작: %s MoveJ 속도 %.0f%%\n", kArmNames[a], vel);
  std::fflush(stdout);
  ExaxisPos ext(0, 0, 0, 0);
  DescPose off(0, 0, 0, 0, 0, 0);
  const errno_t rc = arm[a].robot.MoveJ(&jp, arm[a].state.tool, 0, static_cast<float>(vel), 100.0f, 100.0f, &ext, -1.0f, 0, &off);
  if (rc != 0) {
    arm[a].robot.StopMotion();
    throw std::runtime_error("MoveJ 실패, 오류 코드 " + std::to_string(rc));
  }
  Sleep(0.5);
  if (!arm[a].Read()) throw std::runtime_error("상태 읽기 실패");
  double err = 0.0;
  for (int j = 0; j < 6; ++j) err = std::max(err, std::fabs(arm[a].state.jt_cur_pos[j] - target[j]));
  const double pos_err = std::sqrt(std::pow(arm[a].state.tl_cur_pos[0] - tcp_target[0], 2) + std::pow(arm[a].state.tl_cur_pos[1] - tcp_target[1], 2) +
                                   std::pow(arm[a].state.tl_cur_pos[2] - tcp_target[2], 2));
  std::printf("도착: 가장 큰 관절 오차 %.3f°, TCP [%.2f %.2f %.2f] (시작 자세와 %.2f mm), 오류 main %d sub %d\n", err, arm[a].state.tl_cur_pos[0],
              arm[a].state.tl_cur_pos[1], arm[a].state.tl_cur_pos[2], pos_err, static_cast<int>(arm[a].state.main_code), static_cast<int>(arm[a].state.sub_code));
  return (err <= 0.2 && pos_err <= 2.0 && !arm[a].Bad()) ? 0 : 1;
}

// ---------------------------------------------------------------- release
// 현재 관절·TCP를 saved_poses.yaml의 start 형식으로 출력한다 (읽기만 한다).
// --samples N(기본 20)번을 --interval 초(기본 0.5) 간격으로 읽어 평균을 내고, 흩어짐(최대-최소)을 함께 출력한다.
// 흩어짐이 TCP 0.05 mm, 관절 0.01°를 넘으면 팔이 아직 움직이는 중이라 값을 저장하면 안 된다 (종료 코드 3)
int PrintPose(Arm (&arm)[2], const Args& args) {
  const int n = static_cast<int>(GetNumber(args, "samples", "20"));
  const double interval = GetNumber(args, "interval", "0.5");
  if (n < 2 || n > 200) throw std::invalid_argument("--samples는 2~200");
  if (interval < 0.05 || interval > 5.0) throw std::invalid_argument("--interval은 0.05~5 초");
  double lo[2][12], hi[2][12], sum[2][12] = {};
  for (int k = 0; k < n; ++k) {
    if (k > 0) Sleep(interval);
    if (!Refresh(arm)) throw std::runtime_error("상태 읽기 실패");
    for (int a = 0; a < 2; ++a) {
      double v[12];
      for (int j = 0; j < 6; ++j) { v[j] = arm[a].state.jt_cur_pos[j]; v[6 + j] = arm[a].state.tl_cur_pos[j]; }
      for (int j = 0; j < 12; ++j) {
        if (k == 0) lo[a][j] = hi[a][j] = v[j];
        lo[a][j] = std::min(lo[a][j], v[j]);
        hi[a][j] = std::max(hi[a][j], v[j]);
        sum[a][j] += v[j];
      }
    }
  }
  bool still = true;
  for (int a = 1; a >= 0; --a) {  // 파일 순서(.2, .3)
    double mean[12], spread_joint = 0.0, spread_tcp = 0.0;
    for (int j = 0; j < 12; ++j) mean[j] = sum[a][j] / n;
    for (int j = 0; j < 6; ++j) spread_joint = std::max(spread_joint, hi[a][j] - lo[a][j]);
    for (int j = 6; j < 9; ++j) spread_tcp = std::max(spread_tcp, hi[a][j] - lo[a][j]);
    still = still && spread_joint <= 0.01 && spread_tcp <= 0.05;
    const auto& st = arm[a].state;
    std::printf("\"%s\":\n  joint_deg: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n  tcp: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]\n  tool: %d\n  gripper_pos: %d  # motiondone %d, 오류 %d/%d\n", g_ip[a].c_str(),
                mean[0], mean[1], mean[2], mean[3], mean[4], mean[5], mean[6], mean[7], mean[8], mean[9], mean[10], mean[11], static_cast<int>(st.tool),
                static_cast<int>(st.gripper_position), static_cast<int>(st.gripper_motiondone), static_cast<int>(st.main_code), static_cast<int>(st.sub_code));
    std::printf("  # %d번 평균, 흩어짐: 관절 최대 %.3f°, TCP xyz 최대 %.3f mm, z %.3f mm\n", n, spread_joint, spread_tcp, hi[a][8] - lo[a][8]);
  }
  if (!still) std::fprintf(stderr, "팔이 아직 움직이는 중입니다 (흩어짐이 관절 0.01° 또는 TCP 0.05 mm를 넘음). 이 값은 저장하지 마세요\n");
  return still ? 0 : 3;
}

int Release(Arm (&arm)[2], const Args& args) {
  const auto seat = SeatHeights(args);
  const double tol = GetNumber(args, "tol-mm", "1.0");
  if (tol <= 0.0 || tol > 3.0) throw std::invalid_argument("--tol-mm은 0 초과 3 이하");
  for (int a = 0; a < 2; ++a) {
    if (arm[a].Bad()) throw std::runtime_error(std::string("로봇 오류: ") + g_ip[a].c_str());
    const double off = arm[a].state.tl_cur_pos[2] - seat[a];
    if (std::fabs(off) > tol) {
      std::fprintf(stderr, "열지 않습니다: %s 높이가 받침 높이에서 %+.2f mm 떨어져 있습니다 (허용 ±%.1f mm). 판을 먼저 내려놓으세요\n", kArmNames[a], off, tol);
      return 2;
    }
  }
  for (int a = 0; a < 2; ++a) {
    ActivateGripper(arm[a], kArmNames[a]);
    if (arm[a].robot.MoveGripper(1, 100, 30, 30, 10000, 1, 0, 0.0, 0, 0) != 0) throw std::runtime_error("MoveGripper(열기) 실패");
    if (!WaitFor(arm[a], 10.0, [](const Arm& r) { return r.state.gripper_position >= 98 && !r.HoldingPlate(); })) {
      std::fprintf(stderr, "%s 열림이 확인되지 않았습니다 (위치 %d)\n", kArmNames[a], static_cast<int>(arm[a].state.gripper_position));
      return 1;
    }
  }
  Refresh(arm);
  PrintStatus(arm, &seat);
  std::printf("release 끝: 두 그리퍼 열림\n");
  return 0;
}

// ---------------------------------------------------------------- session
// 상태가 지금도 들어오는지 확인한다. SDK는 통신이 조용히 멈추면 마지막 값을 계속 돌려주는데, 오래 연결해 두면
// 그 옛 높이를 보고 그리퍼를 열 수 있다. 멈춰 있는 팔도 관절값은 0.12초 안에 조금씩 바뀐다 (12.26 실측)
bool Fresh(Arm (&arm)[2]) {
  for (int a = 0; a < 2; ++a) {
    if (!arm[a].Read()) return false;
    std::array<double, 6> first{};
    std::copy(std::begin(arm[a].state.jt_cur_pos), std::end(arm[a].state.jt_cur_pos), first.begin());
    if (!WaitFor(arm[a], 1.0, [&](const Arm& r) { return !std::equal(first.begin(), first.end(), std::begin(r.state.jt_cur_pos)); })) return false;
  }
  return Refresh(arm);
}

// 명령 하나가 실패해도 연결은 유지한다. 입력이 끝나거나 quit이면 끝난다. 팔의 상태를 확인하지 못하면 명령하지 않는다.
// base는 session을 켤 때 준 인자(--poses 등)이고, 줄마다 준 인자가 우선한다
int Session(Arm (&arm)[2], const Args& base) {
  std::printf("연결됨. 명령: status, start --arm l|r --go 1, grip, move --dz-mm N, release, quit\n");
  std::fflush(stdout);
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream words(line);
    std::vector<std::string> parts{"plate_ctl"};
    for (std::string word; words >> word;) parts.push_back(word);
    if (parts.size() < 2) continue;
    const std::string mode = parts[1];
    if (mode == "quit") break;
    int rc = 2;
    try {
      std::vector<char*> argv;
      for (std::string& part : parts) argv.push_back(part.data());
      Args args = ParseArgs(static_cast<int>(argv.size()), argv.data());
      args.insert(base.begin(), base.end());
      if (mode != "status" && mode != "start" && mode != "grip" && mode != "move" && mode != "release") throw std::invalid_argument("명령은 status, start, grip, move, release, quit");
      if (!Fresh(arm)) throw std::runtime_error("팔의 상태가 새로 들어오지 않습니다. 명령하지 않았습니다. 다시 연결하세요");
      if (mode == "status") {
        PrintStatus(arm, nullptr);
        rc = 0;
      } else {
        rc = mode == "start" ? GoStart(arm, args) : mode == "grip" ? Grip(arm, args) : mode == "move" ? Move(arm, args) : Release(arm, args);
      }
    } catch (const std::exception& e) {
      std::fprintf(stderr, "오류: %s\n", e.what());
    }
    std::fflush(stderr);
    std::printf("[%s 종료 코드 %d]\n", mode.c_str(), rc);
    std::fflush(stdout);
  }
  std::printf("연결을 끊습니다\n");
  return 0;
}

int Run(int argc, char** argv) {
  if (argc < 2) throw std::invalid_argument("사용법: plate_ctl status|grip|move|release|session [--인자 값]");
  const std::string mode = argv[1];
  const Args args = ParseArgs(argc, argv);
  g_ip = twintilt::io::LoadFr5Network(Get(args, "real-config", twintilt::io::DefaultRealConfigPath())).ip;
  if (mode != "status" && mode != "grip" && mode != "move" && mode != "release" && mode != "knots" && mode != "start" && mode != "pose" && mode != "session") throw std::invalid_argument("모드는 status, grip, move, release, knots, start, pose, session");
  const int live_port = std::stoi(Get(args, "live-port", std::to_string(twintilt::real::LiveSender::kDefaultPort)));
  const std::string live_host = Get(args, "live-host", twintilt::real::LiveSender::kDefaultHost);
  // 연결을 유지하는 session에서만 켠다. run_real을 켜기 전에 quit으로 끝내면 카메라도 놓는다
  std::optional<plate_ctl::LiveCameraProcess> live_camera;
  if (mode == "session" && live_port != 0 && Get(args, "live-camera", "1") != "0") {
    live_camera.emplace(std::vector<std::string>{"--host", live_host, "--port", std::to_string(live_port), "--device", Get(args, "device", "/dev/video4"), "--vision", Get(args, "vision", "configs/vision.yaml")});
  }
  // FRRobot 소멸자는 RPC가 띄운 상태 수신 스레드를 멈추지 않고 메모리만 해제한다. 스레드가 해제된 메모리를 계속 써서 비정상 종료하거나 출력이 깨진다 (12.26, TS-CONTROL-02).
  // 정적 저장소에 두어 소멸자를 부르지 않는다 (main이 _Exit로 끝낸다. run_real과 같음)
  static Arm arm[2];
  Connect(arm);
  const tilt_speed::LivePublisher live(arm, "plate_ctl " + mode, live_port, live_host);
  if (mode == "status") {
    std::array<double, 2> seat{};
    bool has_seat = true;
    try { seat = SeatHeights(args); } catch (const std::exception&) { has_seat = false; }
    PrintStatus(arm, has_seat ? &seat : nullptr);
    return 0;
  }
  if (mode == "grip") return Grip(arm, args);
  if (mode == "move") return Move(arm, args);
  if (mode == "knots") return WriteKnots(arm, args);
  if (mode == "start") return GoStart(arm, args);
  if (mode == "pose") return PrintPose(arm, args);
  if (mode == "session") return Session(arm, args);
  return Release(arm, args);
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const int rc = Run(argc, argv);
    std::fflush(stdout);  // _Exit는 버퍼를 비우지 않아, 출력이 파이프·파일로 가면 사라진다
    std::fflush(stderr);
    std::_Exit(rc);  // FRRobot의 CloseRPC가 종료 때 가끔 비정상 종료해서 _Exit로 끝낸다
  } catch (const std::exception& e) {
    std::fprintf(stderr, "오류: %s\n", e.what());
    std::fflush(stderr);
    std::_Exit(2);
  }
}
