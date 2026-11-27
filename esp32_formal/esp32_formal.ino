// 板球系统主程序（ESP32-S3 N16R8）：视觉 + PID 闭环定点保持
//
// 数据流：
//   OpenMV --UART1 115200 (P4 TX -> GPIO18)--> Camera::poll() -> CameraFrame
//   CameraFrame + Trajectory::sample() -> BallPIDController::update() -> ServoPulseCommand
//   ServoPulseCommand -> Servos::writeMicroseconds() -> 两个舵机
//
// 调试口是 USB 串口（115200）：可以改目标点、做 A->B 平滑移动、绕圆、改 PID 增益、手动写脉宽。
// 命令见 printHelp()，直接发 ? 也能看到。A x y [ms] 用 trajectory.h 的五次多项式
// 从当前参考点滑到目标点；O cx cy r v [cw|ccw] 先滑到圆周入口点，再按给定线速度绕圆。
//
// 首次上电建议顺序：
//   1) 先 M0 回平，确认平台水平、球不自己滚动；
//   2) 手动 X/Y 加几十微秒，看球往哪边滚，确认 DIR_X / DIR_Y 的符号；
//   3) M1 闭环，从 kp 小一点开始（G 命令），逐步加 kd 抑制来回振荡。
//
// 关于“水平脉宽”：平台水平时两路脉宽并不相等。本机实测 X=1520 us、Y=1560 us，
// 写进下面的 LEVEL_X_US / LEVEL_Y_US。这两个值是 PID 的零点：
// 以前用 1540/1540 时，X 轴会多出 +20 us、Y 轴少 20 us 的恒定倾角，
// 闭环只能靠约 20/1.5 ≈ 13 mm 的稳态误差去抵消它，看起来就是“球停在离目标一截的地方”。
// 重新调平后只改这两个常量即可，其余参数不用动。

#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "camera.h"
#include "PID_controller.h"
#include "servos.h"
#include "trajectory.h"

// ------------------------------- 硬件接线 -------------------------------
constexpr int PIN_SERVO_X = 12;
constexpr int PIN_SERVO_Y = 13;
constexpr int PIN_CAM_RX = 18;  // OpenMV P4 (UART3 TX) -> ESP32 RX
constexpr int PIN_CAM_TX = 17;  // 可选：ESP32 TX -> OpenMV P5

// ----------------------------- 舵机标定参数 -----------------------------
constexpr int LEVEL_X_US = 1520;  // 实机测得的平台水平脉宽（X 轴）
constexpr int LEVEL_Y_US = 1560;  // 实机测得的平台水平脉宽（Y 轴）
constexpr int PULSE_RADIUS_US = 300;  // PID 输出相对调平位置的最大偏移
constexpr int DIR_X = 1;              // 闭环方向反了就改成 -1
constexpr int DIR_Y = 1;

// ------------------------------- 控制参数 -------------------------------
constexpr float DEFAULT_TARGET_X_MM = 0.0f;  // 平台中心
constexpr float DEFAULT_TARGET_Y_MM = 0.0f;
constexpr float DEFAULT_KP = 1.5f;  // us / mm
constexpr float DEFAULT_KI = 0.0f;  // us / (mm*s)
constexpr float DEFAULT_KD = 0.6f;  // us / (mm/s)
// 积分死区：球停在目标附近（位置误差半径 <= 6 mm）且基本静止（速度误差半径 <= 0.1）时，
// 不再往积分里累加误差，防止静止后积分缓慢爬升把平台越倾越歪。
// 注意单位：本程序的坐标是 mm、速度是 mm/s；若你要的是 0.1 m/s，请写 100。
constexpr float INTEGRAL_DEADBAND_POS_MM = 6.0f;
constexpr float INTEGRAL_DEADBAND_VEL_MM_S = 0.1f;
// A -> B 平滑移动的默认时长与允许范围（ms）。
constexpr uint32_t DEFAULT_MOVE_MS = 1500;
constexpr uint32_t MIN_MOVE_MS = 50;
constexpr uint32_t MAX_MOVE_MS = 60000;
// 绕圆运动：入圆引导时长，以及周期的允许范围（ms）。周期由 2*pi*r/v 算得。
constexpr uint32_t ORBIT_ENTRY_MS = 1000;
constexpr uint32_t MIN_CIRCLE_PERIOD_MS = 500;
constexpr uint32_t MAX_CIRCLE_PERIOD_MS = 60000;
constexpr uint32_t FRAME_TIMEOUT_MS = 200;  // 超过该时间没有新帧 -> 回平
constexpr uint32_t TELEMETRY_MS = 200;      // 遥测打印周期
constexpr uint32_t LOOP_DELAY_MS = 2;

Camera camera;
Servos servos;
BallPIDController pid;
Trajectory trajectory;

bool closedLoop = true;
bool frameAlive = false;  // 上一帧是否有效（用于掉帧只回平一次）
bool telemetryOn = true;
float targetX = DEFAULT_TARGET_X_MM;
float targetY = DEFAULT_TARGET_Y_MM;
float kp = DEFAULT_KP;
float ki = DEFAULT_KI;
float kd = DEFAULT_KD;
float deadbandPosMm = INTEGRAL_DEADBAND_POS_MM;
float deadbandVelMmS = INTEGRAL_DEADBAND_VEL_MM_S;
uint32_t lastPidUs = 0;
uint32_t lastTelemetryMs = 0;
ServoPulseCommand lastCommand;  // 最近一次真正写下去的脉宽
TrajectorySample lastReference; // 最近一次采样的参考点（移动中就是插值点）

// 当前运动模式：保持 / A->B 移动 / 入圆引导 / 绕圆。
enum class Motion { Hold, Move, Entry, Orbit };
Motion motion = Motion::Hold;

// 绕圆参数（Entry 阶段先存下来，移动到入口点后再真正启动 startCircle）。
float orbitCx = 0.0f;
float orbitCy = 0.0f;
float orbitR = 0.0f;
float orbitSpeed = 0.0f;      // mm/s，线性速度
float orbitStartAngle = 0.0f; // rad
float orbitEntryX = 0.0f;
float orbitEntryY = 0.0f;
bool orbitClockwise = false;

constexpr size_t kLineMax = 64;
char lineBuf[kLineMax];
size_t lineLen = 0;

// ---------------------------------------------------------------------------
// 小工具
// ---------------------------------------------------------------------------

static bool equalsIgnoreCase(const char* text, const char* expected) {
  while (*text != '\0' && *expected != '\0') {
    if (toupper(static_cast<unsigned char>(*text)) !=
        toupper(static_cast<unsigned char>(*expected))) {
      return false;
    }
    ++text;
    ++expected;
  }
  return *text == '\0' && *expected == '\0';
}

static char* trim(char* text) {
  while (*text == ' ' || *text == '\t') ++text;
  char* end = text + strlen(text);
  while (end > text && (end[-1] == ' ' || end[-1] == '\t')) --end;
  *end = '\0';
  return text;
}

// 按空格、逗号、分号、冒号、等号切分参数。
static size_t splitArgs(char* text, char** items, size_t maxItems) {
  size_t count = 0;
  char* p = text;
  while (*p != '\0') {
    while (*p == ' ' || *p == '\t' || *p == ',' || *p == ';' || *p == ':' || *p == '=') ++p;
    if (*p == '\0') break;
    if (count < maxItems) items[count] = p;
    ++count;
    while (*p != '\0' && *p != ' ' && *p != '\t' && *p != ',' && *p != ';' &&
           *p != ':' && *p != '=') {
      ++p;
    }
    if (*p != '\0') *p++ = '\0';
  }
  return count;
}

// 以 + / - 开头表示相对当前脉宽，否则是绝对值。
static bool resolvePulse(const char* token, long base, long& out) {
  if (token == nullptr || *token == '\0') return false;
  char* end = nullptr;
  long value = strtol(token, &end, 10);
  if (end == token || *end != '\0') return false;
  if (token[0] == '+' || token[0] == '-') value += base;
  out = value;
  return true;
}

static bool parseFloatArg(const char* token, float& out) {
  if (token == nullptr || *token == '\0') return false;
  char* end = nullptr;
  const float value = strtof(token, &end);
  if (end == token || *end != '\0' || !isfinite(value)) return false;
  out = value;
  return true;
}

static int clampPulse(long value, bool& clamped, bool& outOfRecommended) {
  long pulse = value;
  clamped = false;
  if (pulse < 500) {
    pulse = 500;
    clamped = true;
  } else if (pulse > 2500) {
    pulse = 2500;
    clamped = true;
  }
  outOfRecommended = (pulse < 1040 || pulse > 2040);
  return static_cast<int>(pulse);
}

static int pulseOffset(int pulseUs, int levelUs) {
  return pulseUs - levelUs;
}

// ---------------------------------------------------------------------------
// 串口输出
// ---------------------------------------------------------------------------

void printPulse() {
  Serial.print("pwm   : X=");
  Serial.print(lastCommand.xUs);
  Serial.print(" us (level");
  Serial.print(pulseOffset(lastCommand.xUs, LEVEL_X_US) >= 0 ? "+" : "");
  Serial.print(pulseOffset(lastCommand.xUs, LEVEL_X_US));
  Serial.print("), Y=");
  Serial.print(lastCommand.yUs);
  Serial.print(" us (level");
  Serial.print(pulseOffset(lastCommand.yUs, LEVEL_Y_US) >= 0 ? "+" : "");
  Serial.print(pulseOffset(lastCommand.yUs, LEVEL_Y_US));
  Serial.println(")");
}

void printGains() {
  Serial.print("gains : kp=");
  Serial.print(kp, 2);
  Serial.print(" us/mm, ki=");
  Serial.print(ki, 2);
  Serial.print(" us/(mm*s), kd=");
  Serial.print(kd, 2);
  Serial.println(" us/(mm/s)");
}

void printDeadband() {
  Serial.print("deadband: integral frozen when pos<=");
  Serial.print(deadbandPosMm, 1);
  Serial.print(" mm and vel<=");
  Serial.print(deadbandVelMmS, 2);
  Serial.println(" mm/s (P/D still active)");
}

void printOrbit() {
  Serial.print("ORBIT center=(");
  Serial.print(orbitCx, 1);
  Serial.print(", ");
  Serial.print(orbitCy, 1);
  Serial.print(") r=");
  Serial.print(orbitR, 1);
  Serial.print(" mm, v=");
  Serial.print(orbitSpeed, 1);
  Serial.print(" mm/s, period=");
  Serial.print(2.0f * PI * orbitR / orbitSpeed * 1000.0f, 0);
  Serial.print(" ms, dir=");
  Serial.println(orbitClockwise ? "CW" : "CCW");
}

void printMotion() {
  Serial.print("motion: ");
  switch (motion) {
    case Motion::Hold:
      Serial.print("HOLD at (");
      Serial.print(targetX, 1);
      Serial.print(", ");
      Serial.print(targetY, 1);
      Serial.println(") mm");
      break;
    case Motion::Move:
      Serial.print("MOVE ref=(");
      Serial.print(lastReference.xMm, 1);
      Serial.print(", ");
      Serial.print(lastReference.yMm, 1);
      Serial.print(") -> dest=(");
      Serial.print(targetX, 1);
      Serial.print(", ");
      Serial.print(targetY, 1);
      Serial.println(") mm");
      break;
    case Motion::Entry:
      Serial.print("ORBIT ENTRY ref=(");
      Serial.print(lastReference.xMm, 1);
      Serial.print(", ");
      Serial.print(lastReference.yMm, 1);
      Serial.print(") -> entry=(");
      Serial.print(orbitEntryX, 1);
      Serial.print(", ");
      Serial.print(orbitEntryY, 1);
      Serial.print(") ");
      printOrbit();
      break;
    case Motion::Orbit:
      printOrbit();
      break;
  }
}

void printReport() {
  Serial.print("mode  : ");
  Serial.println(closedLoop ? "CLOSED LOOP" : "MANUAL");

  printMotion();

  printGains();
  printDeadband();

  Serial.print("level : X=");
  Serial.print(LEVEL_X_US);
  Serial.print(" us, Y=");
  Serial.print(LEVEL_Y_US);
  Serial.print(" us, radius=");
  Serial.print(PULSE_RADIUS_US);
  Serial.print(" us, dir=(");
  Serial.print(DIR_X);
  Serial.print(", ");
  Serial.print(DIR_Y);
  Serial.println(")");

  printPulse();

  const CameraFrame frame = camera.currentFrame(FRAME_TIMEOUT_MS);
  Serial.print("camera: ");
  if (frame.valid) {
    Serial.print("OK x=");
    Serial.print(frame.xMm, 1);
    Serial.print(" y=");
    Serial.print(frame.yMm, 1);
    Serial.print(" vx=");
    Serial.print(frame.vxMmS, 1);
    Serial.print(" vy=");
    Serial.print(frame.vyMmS, 1);
    Serial.print(" seq=");
    Serial.print(frame.seq);
    Serial.print(" fps=");
    Serial.print(frame.fps, 1);
    Serial.print(" age=");
    Serial.print(frame.ageMs);
    Serial.println(" ms");
  } else {
    Serial.println("no valid frame (timeout or ball lost)");
  }
}

void printHelp() {
  Serial.println();
  Serial.println("Ball-on-plate controller commands (115200, Enter to send):");
  Serial.println("  T x y        hold ball at (x,y) mm, |x|,|y| <= 90   e.g. T 30 -20");
  Serial.println("  T            show target / motion");
  Serial.println("  A x y [ms]   smooth move from current point to (x,y), default 1500 ms");
  Serial.println("  A            show move status");
  Serial.println("  O cx cy r v [cw|ccw]  circle: center, radius mm, speed mm/s");
  Serial.println("  O            show motion status");
  Serial.println("  G kp ki kd   set PID gains (us/mm, us/(mm*s), us/(mm/s))");
  Serial.println("  G            show gains");
  Serial.println("  Z pos vel    integral deadband: pos mm, vel mm/s (freeze integral inside)");
  Serial.println("  Z            show deadband");
  Serial.println("  M0 / M1      stop (level pulses) / start closed loop");
  Serial.println("  V0 / V1      telemetry off / on");
  Serial.println("  R            full status report");
  Serial.println("  X1500        manual X pulse (also X+20 / X-20), auto M0");
  Serial.println("  Y1500        manual Y pulse (also Y+20 / Y-20), auto M0");
  Serial.println("  P1500 1600   manual both pulses, auto M0");
  Serial.println("  1500         bare number: both pulses, auto M0");
  Serial.println("  C            level pulses, auto M0");
  Serial.println("  ?            this help");
  Serial.println();
}

// ---------------------------------------------------------------------------
// 舵机 / 闭环
// ---------------------------------------------------------------------------

void writeLevel() {
  lastCommand = pid.levelCommand();
  servos.writeMicroseconds(lastCommand.xUs, lastCommand.yUs);
}

// 停止当前的移动/绕圆，把当前参考点当作新的保持点（M0 / 手动脉宽时用）。
void freezeMotion() {
  const TrajectorySample current = trajectory.sample();
  if (!trajectory.hold(current.xMm, current.yMm)) return;
  targetX = current.xMm;
  targetY = current.yMm;
  lastReference = current;
  motion = Motion::Hold;
}

void goLevelAndStop() {
  freezeMotion();
  pid.reset();
  closedLoop = false;
  frameAlive = false;
  writeLevel();
}

void startClosedLoop() {
  pid.reset();
  closedLoop = true;
  frameAlive = false;
  writeLevel();          // 先回平，等下一帧有效数据再进入控制
  lastPidUs = micros();
  Serial.println("mode = CLOSED LOOP (M0 stop, T hold, A x y ms glide, O cx cy r v orbit)");
}

// 用最新一帧做一次 PID 更新。dt 是本次与上次控制更新的间隔。
void controlStep(const CameraFrame& frame, uint32_t nowUs) {
  float dt = static_cast<float>(nowUs - lastPidUs) * 1e-6f;
  lastPidUs = nowUs;
  if (dt < 0.004f) return;  // 同一帧内重复进来，跳过，避免积分被重复累加
  if (dt > 0.2f) dt = 0.05f;  // 掉帧后重新捕获：按名义 20 fps 周期计算

  lastReference = trajectory.sample();
  lastCommand = pid.update(frame, lastReference, dt);
  servos.writeMicroseconds(lastCommand.xUs, lastCommand.yUs);
}

// 手动脉宽（会暂停闭环）。
void applyManualPulse(long rawX, long rawY) {
  bool clampedX = false, clampedY = false;
  bool unsafeX = false, unsafeY = false;
  const int x = clampPulse(rawX, clampedX, unsafeX);
  const int y = clampPulse(rawY, clampedY, unsafeY);

  freezeMotion();
  closedLoop = false;
  frameAlive = false;
  pid.reset();
  lastCommand = {x, y, false};
  servos.writeMicroseconds(x, y);

  if (clampedX || clampedY) Serial.println("note: pulse clamped to 500~2500 us");
  if (unsafeX || unsafeY) Serial.println("warning: outside recommended 1040~2040 us");
  printPulse();
  Serial.println("manual mode: closed loop paused (M1 to resume)");
}

void setTarget(float x, float y) {
  if (!trajectory.hold(x, y)) {  // hold() 内部会检查 |x|,|y| <= 90 mm
    Serial.println("err: target outside +/-90 mm");
    return;
  }
  targetX = x;
  targetY = y;
  motion = Motion::Hold;
  lastReference = trajectory.sample();
  pid.reset();
  Serial.print("target = (");
  Serial.print(targetX, 1);
  Serial.print(", ");
  Serial.print(targetY, 1);
  Serial.println(") mm (hold)");
}

// 用五次多项式从当前参考点平滑移动到 (x, y)。起点取当前插值位置，保证位置连续。
void startMove(float x, float y, uint32_t durationMs) {
  const TrajectorySample from = trajectory.sample();
  if (!trajectory.moveTo(from.xMm, from.yMm, x, y, durationMs)) {
    Serial.println("err: move rejected: |x|,|y| <= 90 mm, 50 <= ms <= 60000");
    return;
  }
  targetX = x;
  targetY = y;
  motion = Motion::Move;
  pid.reset();
  lastReference = from;
  Serial.print("move  : (");
  Serial.print(from.xMm, 1);
  Serial.print(", ");
  Serial.print(from.yMm, 1);
  Serial.print(") -> (");
  Serial.print(x, 1);
  Serial.print(", ");
  Serial.print(y, 1);
  Serial.print(") in ");
  Serial.print(durationMs);
  Serial.println(" ms (quintic)");
  if (!closedLoop) {
    Serial.println("note: manual mode, send M1 to let PID follow this move");
  }
}

// 真正启动 startCircle。入口点与当前参考点重合，所以位置是连续的。
void beginCircle() {
  const float periodMs = 2.0f * PI * orbitR / orbitSpeed * 1000.0f;
  if (!trajectory.startCircle(orbitCx, orbitCy, orbitR,
                              static_cast<uint32_t>(lroundf(periodMs)),
                              orbitClockwise, orbitStartAngle)) {
    Serial.println("err: circle rejected by trajectory");
    motion = Motion::Hold;
    return;
  }
  motion = Motion::Orbit;
  lastReference = trajectory.sample();
  Serial.println("[ORBIT] started");
  printOrbit();
}

// O cx cy r v [cw|ccw]：先平滑移动到离当前参考点最近的圆周入口点，再开始绕圆。
void startOrbit(float cx, float cy, float radius, float speed, bool clockwise) {
  if (!isfinite(cx) || !isfinite(cy) || !isfinite(radius) || !isfinite(speed) ||
      radius <= 0.0f || speed <= 0.0f) {
    Serial.println("err: circle needs finite cx, cy and r>0, v>0");
    return;
  }
  if (fabsf(cx) + radius > 90.0f || fabsf(cy) + radius > 90.0f) {
    Serial.println("err: whole circle must stay inside |x|,|y| <= 90 mm");
    return;
  }
  const float periodMs = 2.0f * PI * radius / speed * 1000.0f;
  if (periodMs < static_cast<float>(MIN_CIRCLE_PERIOD_MS) ||
      periodMs > static_cast<float>(MAX_CIRCLE_PERIOD_MS)) {
    Serial.println("err: speed out of range (period must be 500~60000 ms)");
    return;
  }

  orbitCx = cx;
  orbitCy = cy;
  orbitR = radius;
  orbitSpeed = speed;
  orbitClockwise = clockwise;
  pid.reset();

  // 入口点取当前参考点在圆上的径向投影，引导距离最短。
  const TrajectorySample from = trajectory.sample();
  const float dx = from.xMm - cx;
  const float dy = from.yMm - cy;
  const float distance = hypotf(dx, dy);
  orbitStartAngle = (distance > 1.0f) ? atan2f(dy, dx) : 0.0f;
  orbitEntryX = cx + radius * cosf(orbitStartAngle);
  orbitEntryY = cy + radius * sinf(orbitStartAngle);

  const float gap = hypotf(from.xMm - orbitEntryX, from.yMm - orbitEntryY);
  if (gap <= 0.5f) {  // 已经在圆上，直接起转
    beginCircle();
    return;
  }

  if (!trajectory.moveTo(from.xMm, from.yMm, orbitEntryX, orbitEntryY, ORBIT_ENTRY_MS)) {
    Serial.println("err: circle entry move rejected");
    motion = Motion::Hold;
    return;
  }
  motion = Motion::Entry;
  lastReference = from;
  Serial.print("orbit : entry (");
  Serial.print(from.xMm, 1);
  Serial.print(", ");
  Serial.print(from.yMm, 1);
  Serial.print(") -> (");
  Serial.print(orbitEntryX, 1);
  Serial.print(", ");
  Serial.print(orbitEntryY, 1);
  Serial.print(") in ");
  Serial.print(ORBIT_ENTRY_MS);
  Serial.println(" ms");
  printOrbit();
  if (!closedLoop) {
    Serial.println("note: manual mode, send M1 to run the orbit");
  }
}

void setGains(float p, float i, float d) {
  if (!pid.xPid().setGains(p, i, d) || !pid.yPid().setGains(p, i, d)) {
    Serial.println("err: gains must be finite and >= 0");
    return;
  }
  kp = p;
  ki = i;
  kd = d;
  pid.reset();
  printGains();
}

// 积分死区（位置误差半径 mm + 速度误差半径 mm/s）。
void setDeadband(float posMm, float velMmS) {
  if (!isfinite(posMm) || !isfinite(velMmS) || posMm < 0.0f || velMmS < 0.0f) {
    Serial.println("err: deadband must be finite and >= 0");
    return;
  }
  deadbandPosMm = posMm;
  deadbandVelMmS = velMmS;
  pid.setIntegralDeadband(posMm, velMmS);
  printDeadband();
}

// ---------------------------------------------------------------------------
// 遥测
// ---------------------------------------------------------------------------

void printTelemetry() {
  const CameraFrame frame = camera.currentFrame(FRAME_TIMEOUT_MS);
  Serial.print("[PID] ");
  if (motion == Motion::Orbit) {
    Serial.print("orbit=(");
    Serial.print(orbitCx, 1);
    Serial.print(", ");
    Serial.print(orbitCy, 1);
    Serial.print(") r=");
    Serial.print(orbitR, 1);
    Serial.print(" v=");
    Serial.print(orbitSpeed, 1);
    Serial.print("mm/s ");
  } else if (motion == Motion::Entry) {
    Serial.print("entry=(");
    Serial.print(orbitEntryX, 1);
    Serial.print(", ");
    Serial.print(orbitEntryY, 1);
    Serial.print(") ");
  } else {
    Serial.print("tgt=(");
    Serial.print(targetX, 1);
    Serial.print(", ");
    Serial.print(targetY, 1);
    Serial.print(") ");
  }

  if (motion != Motion::Hold) {
    const TrajectorySample ref = trajectory.sample();
    Serial.print("ref=(");
    Serial.print(ref.xMm, 1);
    Serial.print(", ");
    Serial.print(ref.yMm, 1);
    Serial.print(") ");
  }

  if (frame.valid) {
    Serial.print("ball=(");
    Serial.print(frame.xMm, 1);
    Serial.print(", ");
    Serial.print(frame.yMm, 1);
    Serial.print(") v=(");
    Serial.print(frame.vxMmS, 1);
    Serial.print(", ");
    Serial.print(frame.vyMmS, 1);
    Serial.print(") fps=");
    Serial.print(frame.fps, 1);
    Serial.print(" age=");
    Serial.print(frame.ageMs);
    Serial.print("ms");
  } else {
    Serial.print("ball=LOST");
  }

  Serial.print(" pwm=(");
  Serial.print(lastCommand.xUs);
  Serial.print(", ");
  Serial.print(lastCommand.yUs);
  Serial.println(")");
}

// ---------------------------------------------------------------------------
// 串口控制台
// ---------------------------------------------------------------------------

void handleLine(char* line) {
  char* cmd = trim(line);
  if (*cmd == '\0' || *cmd == '#') return;

  if (*cmd == '?' || equalsIgnoreCase(cmd, "help")) {
    printHelp();
    return;
  }
  if (equalsIgnoreCase(cmd, "r") || equalsIgnoreCase(cmd, "status")) {
    printReport();
    return;
  }
  if (equalsIgnoreCase(cmd, "c") || equalsIgnoreCase(cmd, "center")) {
    goLevelAndStop();
    printPulse();
    Serial.println("manual: level pulses, closed loop paused (M1 to resume)");
    return;
  }

  const char op = static_cast<char>(toupper(static_cast<unsigned char>(cmd[0])));
  char* args = cmd + 1;
  char* items[5] = {};
  size_t count = 0;

  // ---- T：目标点 ----
  if (op == 'T') {
    count = splitArgs(args, items, 4);
    if (count == 0) {
      printMotion();
      return;
    }
    float x = 0.0f, y = 0.0f;
    if (count != 2 || !parseFloatArg(items[0], x) || !parseFloatArg(items[1], y)) {
      Serial.println("err: usage T x y, e.g. T 30 -20");
      return;
    }
    setTarget(x, y);
    return;
  }

  // ---- A：平滑 A->B 移动 ----
  if (op == 'A') {
    count = splitArgs(args, items, 4);
    if (count == 0) {
      printMotion();
      return;
    }
    if (count != 2 && count != 3) {
      Serial.println("err: usage A x y [ms], e.g. A 60 -20 1500");
      return;
    }
    float x = 0.0f, y = 0.0f;
    if (!parseFloatArg(items[0], x) || !parseFloatArg(items[1], y)) {
      Serial.println("err: usage A x y [ms], e.g. A 60 -20 1500");
      return;
    }
    uint32_t durationMs = DEFAULT_MOVE_MS;
    if (count == 3) {
      float duration = 0.0f;
      if (!parseFloatArg(items[2], duration) ||
          duration < static_cast<float>(MIN_MOVE_MS) ||
          duration > static_cast<float>(MAX_MOVE_MS)) {
        Serial.println("err: duration must be 50~60000 ms");
        return;
      }
      durationMs = static_cast<uint32_t>(lroundf(duration));
    }
    startMove(x, y, durationMs);
    return;
  }

  // ---- O：绕圆运动 ----
  if (op == 'O') {
    count = splitArgs(args, items, 5);
    if (count == 0) {
      printMotion();
      return;
    }
    float cx = 0.0f, cy = 0.0f, radius = 0.0f, speed = 0.0f;
    if (count != 4 && count != 5) {
      Serial.println("err: usage O cx cy r v [cw|ccw], e.g. O 0 0 30 50");
      return;
    }
    if (!parseFloatArg(items[0], cx) || !parseFloatArg(items[1], cy) ||
        !parseFloatArg(items[2], radius) || !parseFloatArg(items[3], speed)) {
      Serial.println("err: usage O cx cy r v [cw|ccw], e.g. O 0 0 30 50");
      return;
    }
    bool clockwise = false;
    if (count == 5) {
      if (equalsIgnoreCase(items[4], "cw")) {
        clockwise = true;
      } else if (!equalsIgnoreCase(items[4], "ccw")) {
        Serial.println("err: direction must be cw or ccw");
        return;
      }
    }
    startOrbit(cx, cy, radius, speed, clockwise);
    return;
  }

  // ---- G：PID 增益 ----
  if (op == 'G') {
    count = splitArgs(args, items, 4);
    if (count == 0) {
      printGains();
      return;
    }
    float p = 0.0f, i = 0.0f, d = 0.0f;
    if (count != 3 || !parseFloatArg(items[0], p) || !parseFloatArg(items[1], i) ||
        !parseFloatArg(items[2], d)) {
      Serial.println("err: usage G kp ki kd, e.g. G 1.5 0 0.6");
      return;
    }
    setGains(p, i, d);
    return;
  }

  // ---- Z：积分死区 ----
  if (op == 'Z') {
    count = splitArgs(args, items, 3);
    if (count == 0) {
      printDeadband();
      return;
    }
    float pos = 0.0f, vel = 0.0f;
    if (count != 2 || !parseFloatArg(items[0], pos) || !parseFloatArg(items[1], vel)) {
      Serial.println("err: usage Z posMm velMmS, e.g. Z 6 0.1");
      return;
    }
    setDeadband(pos, vel);
    return;
  }

  // ---- M：闭环开关 ----
  if (op == 'M') {
    count = splitArgs(args, items, 2);
    if (count == 0) {
      Serial.print("mode = ");
      Serial.println(closedLoop ? "CLOSED LOOP" : "MANUAL");
      return;
    }
    if (count == 1 && strcmp(items[0], "0") == 0) {
      goLevelAndStop();
      printPulse();
      Serial.println("mode = MANUAL (level pulses)");
      return;
    }
    if (count == 1 && strcmp(items[0], "1") == 0) {
      startClosedLoop();
      return;
    }
    Serial.println("err: usage M0 or M1");
    return;
  }

  // ---- V：遥测开关 ----
  if (op == 'V') {
    count = splitArgs(args, items, 2);
    if (count == 0) {
      telemetryOn = !telemetryOn;
    } else if (count == 1 && strcmp(items[0], "0") == 0) {
      telemetryOn = false;
    } else if (count == 1 && strcmp(items[0], "1") == 0) {
      telemetryOn = true;
    } else {
      Serial.println("err: usage V0 or V1");
      return;
    }
    Serial.print("telemetry = ");
    Serial.println(telemetryOn ? "ON" : "OFF");
    return;
  }

  // ---- 手动脉宽：X / Y / P / 裸数字 ----
  if (op == 'X' || op == 'Y') {
    count = splitArgs(args, items, 3);
    long value = 0;
    const long base = (op == 'X') ? lastCommand.xUs : lastCommand.yUs;
    if (count != 1 || !resolvePulse(items[0], base, value)) {
      Serial.println("err: usage X1500 / X+20 / X-20");
      return;
    }
    applyManualPulse(op == 'X' ? value : lastCommand.xUs,
                     op == 'Y' ? value : lastCommand.yUs);
    return;
  }

  if (op == 'P' || op == 'B') {
    count = splitArgs(args, items, 3);
    long x = 0, y = 0;
    if (count == 1) {
      if (!resolvePulse(items[0], lastCommand.xUs, x) ||
          !resolvePulse(items[0], lastCommand.yUs, y)) {
        Serial.println("err: usage P1500 1600");
        return;
      }
    } else if (count == 2) {
      if (!resolvePulse(items[0], lastCommand.xUs, x) ||
          !resolvePulse(items[1], lastCommand.yUs, y)) {
        Serial.println("err: usage P1500 1600");
        return;
      }
    } else {
      Serial.println("err: usage P1500 1600");
      return;
    }
    applyManualPulse(x, y);
    return;
  }

  if (isdigit(static_cast<unsigned char>(op)) || op == '+' || op == '-') {
    count = splitArgs(cmd, items, 3);
    long x = 0, y = 0;
    if (count == 1) {
      if (!resolvePulse(items[0], lastCommand.xUs, x) ||
          !resolvePulse(items[0], lastCommand.yUs, y)) {
        Serial.println("err: not a number");
        return;
      }
    } else if (count == 2) {
      if (!resolvePulse(items[0], lastCommand.xUs, x) ||
          !resolvePulse(items[1], lastCommand.yUs, y)) {
        Serial.println("err: not a number");
        return;
      }
    } else {
      Serial.println("err: too many numbers");
      return;
    }
    applyManualPulse(x, y);
    return;
  }

  Serial.print("err: unknown command '");
  Serial.print(cmd);
  Serial.println("'. send ? for help");
}

void pollConsole() {
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) break;

    if (c == '\r' || c == '\n') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (c == 0x08 || c == 0x7F) {  // 退格
      if (lineLen > 0) --lineLen;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = static_cast<char>(c);
    } else {
      lineLen = 0;
      Serial.println("err: line too long, dropped");
    }
  }
}

// ---------------------------------------------------------------------------
// Arduino 入口
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  const uint32_t startMs = millis();
  while (!Serial && millis() - startMs < 2000) delay(10);
  delay(200);

  camera.begin(115200, PIN_CAM_RX, PIN_CAM_TX);
  servos.begin(PIN_SERVO_X, PIN_SERVO_Y);

  if (!pid.setCalibrationUs(LEVEL_X_US, LEVEL_Y_US, PULSE_RADIUS_US)) {
    Serial.println("err: calibration out of 500~2500 us");
  }
  pid.setDirections(DIR_X, DIR_Y);
  pid.xPid().setGains(kp, ki, kd);
  pid.yPid().setGains(kp, ki, kd);
  pid.setIntegralDeadband(deadbandPosMm, deadbandVelMmS);

  // Servos::begin() 里写的是 1540/1540，这里立刻改成实测水平脉宽，
  // 否则相机没接线时平台会一直歪着，而且闭环会带一个恒定偏置。
  writeLevel();

  trajectory.setBoundsMm(90.0f, 90.0f);
  if (!trajectory.hold(targetX, targetY)) {
    Serial.println("err: default target rejected");
  }
  lastReference = trajectory.sample();

  lastPidUs = micros();
  lastTelemetryMs = millis();

  Serial.println();
  Serial.println("=== ESP32 ball-on-plate: camera + PID (hold / move / orbit) ===");
  Serial.println("camera: UART1 115200, RX=18 TX=17 (OpenMV P4 -> 18, GND common)");
  Serial.print("servo : X=12 Y=13, level=");
  Serial.print(LEVEL_X_US);
  Serial.print("/");
  Serial.print(LEVEL_Y_US);
  Serial.print(" us, +/-");
  Serial.print(PULSE_RADIUS_US);
  Serial.println(" us");
  Serial.print("target: ");
  Serial.print(targetX, 1);
  Serial.print(",");
  Serial.print(targetY, 1);
  Serial.println(" mm");
  printGains();
  printDeadband();
  printHelp();
}

void loop() {
  pollConsole();

  const uint32_t nowUs = micros();
  const uint32_t nowMs = millis();
  const bool newFrame = camera.poll();

  if (closedLoop) {
    if (newFrame) {
      const CameraFrame frame = camera.currentFrame(FRAME_TIMEOUT_MS);
      frameAlive = frame.valid;
      if (frame.valid) {
        controlStep(frame, nowUs);
        if (lastReference.finished) {
          if (motion == Motion::Entry) {
            beginCircle();
          } else if (motion == Motion::Move) {
            motion = Motion::Hold;
            Serial.println("[MOVE] finished");
          }
        }
      } else {
        pid.reset();  // 球丢了/出界：回平并清积分
        writeLevel();
      }
    } else if (frameAlive && !camera.hasFreshFrame(FRAME_TIMEOUT_MS)) {
      frameAlive = false;
      pid.reset();
      writeLevel();
      Serial.println("[PID] frame timeout -> level");
    }
  }

  if (telemetryOn && nowMs - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = nowMs;
    printTelemetry();
  }

  delay(LOOP_DELAY_MS);
}
