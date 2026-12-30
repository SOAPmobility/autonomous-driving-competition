/*
  CLE53 주행 펌웨어 (Arduino Mega 2560)
  - 노트북 명령을 받아 뒷바퀴 2개와 조향모터를 움직임
  - 조향은 회전 센서(A0)를 보며 목표 위치로 맞춤(위치 제어)
  - 초음파 6개를 차례로 재서 노트북에 보고
  - 명령이 0.3초 끊기면 스스로 정지(워치독)

  시리얼 115200bps, 한 줄 = 한 메시지
    받는 것: C,<steer -100~100>,<left -255~255>,<right -255~255>   (steer + = 오른쪽, 속도 + = 전진)
             X                 모든 모터 PWM 즉시 0, 워치독 상태로
             M,<pwm>            통합 펌웨어에서는 거부 (보정은 steer_only 사용)
             P                  상태 즉시 보고
    보내는 것(초당 20회): S,<pot>,<목표 pot>,<us1>,...,<us6>,<flags>
             flags: 1 = 워치독 정지, 2 = 조향 보정 안 됨, 4 = 조향 센서 이상, 16 = X 정지 지원 통합 펌웨어

  ★ 조향 보정: steer_only 스케치로 d → R, C, L → w(저장) 한 뒤 이 스케치를 올리면
    EEPROM 의 값을 자동으로 읽음 (README 2장). 저장된 값이 없거나 이상하면 조향이 움직이지 않음
*/

#include <EEPROM.h>

// ───────── 핀 (팀 핀맵) ─────────
struct MotorPins { uint8_t pwm, in1, in2; bool invert; };
MotorPins MOT_L = {2, 3, 4, false};    // MD1 뒷바퀴 왼쪽
MotorPins MOT_R = {5, 6, 7, false};    // MD2 뒷바퀴 오른쪽 (전진 명령에 뒤로 돌면 invert = true)
MotorPins MOT_S = {9, 22, 23, false};  // MD3 조향 (EEPROM 보정값이 있으면 invert 는 자동으로 정해짐)
const uint8_t POT_PIN = A0;            // 조향 회전 센서 OUT

// 초음파: S1 후방 대각 좌, S2 후방 대각 우, S3 좌측면(문), S4 우측면(문), S5 후면 좌, S6 후면 우 (좌우 = 운전석 기준, 전방은 라이다)
const uint8_t US_TRIG[6] = {24, 26, 28, 30, 32, 34};
const uint8_t US_ECHO[6] = {25, 27, 29, 31, 33, 35};

// ───────── 보정값: EEPROM 에 저장된 값이 우선. 아래는 저장된 값이 없을 때만 씀 ─────────
const bool STEER_CALIBRATED = false;   // 아래 세 값을 직접 재서 넣었을 때만 true 로
const int  POT_LEFT   = 300;           // 조향 왼쪽 끝일 때 pot 값
const int  POT_CENTER = 512;           // 바퀴가 똑바로일 때
const int  POT_RIGHT  = 700;           // 오른쪽 끝일 때
const int  STEER_END_MARGIN = 15;      // 끝에서 이만큼 덜 꺾음(기계적 끝에 부딪혀 모터가 버티지 않게)

// steer_only.ino, hw_check.ino 와 같은 저장 형식 (바꾸면 셋 다 바꿀 것)
const uint16_t EE_MAGIC = 0xC153;
struct Cal { uint16_t magic; int left, center, right, dir; };   // dir: +PWM 일 때 pot 이 커지면 1, 작아지면 -1

// 실제로 쓰는 값 (setup 에서 loadCal 이 EEPROM 값으로 바꿈)
bool steerCal = STEER_CALIBRATED;
int potLeft = POT_LEFT, potCenter = POT_CENTER, potRight = POT_RIGHT;

// ───────── 조향 제어 튜닝 ─────────
const float STEER_KP      = 3.0;       // 오차 1당 PWM. 느리면 키우고, 목표를 지나쳐 떨면 줄임
const int   STEER_DEADBAND = 4;        // 이 정도 오차는 무시(떨림 방지)
const int   STEER_MIN_PWM = 70;        // 이보다 약하면 모터가 안 움직임
const int   STEER_MAX_PWM = 200;
const int   POT_FAULT_LOW = 5, POT_FAULT_HIGH = 1018;   // 센서 선이 빠지면 0 또는 1023 근처가 됨

// ───────── 구동 ─────────
const int DRIVE_STEP = 8;              // 10ms마다 바꿀 수 있는 최대 PWM 변화(급출발·급정지로 기어 상하는 것 방지)
const unsigned long WATCHDOG_MS = 300;
const unsigned long US_TIMEOUT_US = 12000;   // 약 2m. 짧을수록 루프가 빨라짐
const unsigned long REPORT_MS = 50;

// ───────── 상태 ─────────
int targetL = 0, targetR = 0, curL = 0, curR = 0;
int steerCmd = 0;            // -100~100
int steerRawPwm = 0;         // M 명령
bool rawMode = false;
int potTarget = potCenter;
int potNow = 0;
int usCm[6] = {-1, -1, -1, -1, -1, -1};
uint8_t usIdx = 0;
unsigned long lastCmd = 0, lastCtrl = 0, lastUs = 0, lastReport = 0;
bool wdStop = true;
bool gotCmd = false;        // 부팅 후 첫 명령 전에는 아무것도 움직이지 않음
bool potFault = false, stallFault = false;
int stallPot = 0;
unsigned long stallSince = 0; // 조향 PWM이 걸렸는데 센서가 변하지 않는 경우
const unsigned long STALL_LIMIT_MS = 700; // 초기 안전값: 실차에서 검증 필요
char buf[48];
uint8_t bufLen = 0;
bool discardLine = false;

void setMotor(const MotorPins &m, int v) {
  v = constrain(v, -255, 255);
  if (m.invert) v = -v;
  if (v > 0)      { digitalWrite(m.in1, HIGH); digitalWrite(m.in2, LOW); }
  else if (v < 0) { digitalWrite(m.in1, LOW);  digitalWrite(m.in2, HIGH); }
  else            { digitalWrite(m.in1, LOW);  digitalWrite(m.in2, LOW); }
  analogWrite(m.pwm, abs(v));
}

int stepToward(int cur, int tgt, int step) {
  if (tgt > cur) return min(cur + step, tgt);
  if (tgt < cur) return max(cur - step, tgt);
  return cur;
}

// 오른쪽으로 갈수록 pot 이 커지면 +1, 작아지면 -1
int potDir() { return (potRight >= potLeft) ? 1 : -1; }

// steer_only 의 w 로 저장한 보정값 불러오기. 믿을 수 없는 값이면 쓰지 않고 조향을 막음
void loadCal() {
  Cal k; EEPROM.get(0, k);
  if (k.magic != EE_MAGIC) {
    Serial.println(steerCal ? F("# 조향 보정: 코드에 적힌 값 사용") : F("# ! 조향 보정값 없음: steer_only 로 보정 후 w 로 저장하세요"));
    return;
  }
  bool inRange = k.left >= 0 && k.left <= 1023 && k.center >= 0 && k.center <= 1023 && k.right >= 0 && k.right <= 1023;
  bool between = (k.left < k.center && k.center < k.right) || (k.left > k.center && k.center > k.right);
  if (!inRange || !between || (k.dir != 1 && k.dir != -1)
      || abs(k.center - k.left) <= STEER_END_MARGIN || abs(k.right - k.center) <= STEER_END_MARGIN) {
    steerCal = false;
    Serial.println(F("# ! 저장된 조향 보정값이 이상함: steer_only 로 d, R, C, L, w 를 다시 하세요"));
    return;
  }
  potLeft = k.left; potCenter = k.center; potRight = k.right;
  potTarget = potCenter;
  MOT_S.invert = (k.dir != potDir());      // 명령 + 가 항상 오른쪽이 되게
  steerCal = true;
  Serial.print(F("# 조향 보정(EEPROM): 왼쪽 ")); Serial.print(potLeft);
  Serial.print(F(", 가운데 ")); Serial.print(potCenter);
  Serial.print(F(", 오른쪽 ")); Serial.println(potRight);
}

int steerToPot(int s) {
  s = constrain(s, -100, 100);
  int leftLim  = potLeft  + STEER_END_MARGIN * ((potCenter > potLeft) ? 1 : -1);
  int rightLim = potRight + STEER_END_MARGIN * ((potCenter > potRight) ? 1 : -1);
  if (s >= 0) return potCenter + (long)(rightLim - potCenter) * s / 100;
  return potCenter + (long)(leftLim - potCenter) * (-s) / 100;
}

void steeringControl() {
  potNow = analogRead(POT_PIN);
  potFault = stallFault || (potNow < POT_FAULT_LOW || potNow > POT_FAULT_HIGH ||
              (steerCal && (potNow < min(potLeft,potRight) - STEER_END_MARGIN ||
                            potNow > max(potLeft,potRight) + STEER_END_MARGIN)));
  if (wdStop) { stallSince = 0; setMotor(MOT_S, 0); return; }
  if (rawMode) { setMotor(MOT_S, 0); return; }        // 보정용 직접 구동
  if (!steerCal || potFault) { setMotor(MOT_S, 0); return; }

  potTarget = steerToPot(steerCmd);
  int err = (potTarget - potNow) * potDir();                    // + 이면 오른쪽으로 더 가야 함
  int pwm = 0;
  if (abs(err) > STEER_DEADBAND) {
    pwm = (int)(STEER_KP * err);
    if (abs(pwm) < STEER_MIN_PWM) pwm = (pwm > 0) ? STEER_MIN_PWM : -STEER_MIN_PWM;
    pwm = constrain(pwm, -STEER_MAX_PWM, STEER_MAX_PWM);
  }
  // 안전: 끝을 넘어섰는데 더 바깥으로 미는 명령이면 멈춤
  int r = (potNow - potCenter) * potDir();
  int rMax = (potRight - potCenter) * potDir();
  int lMax = (potLeft - potCenter) * potDir();               // 음수
  if ((r > rMax && pwm > 0) || (r < lMax && pwm < 0)) pwm = 0;
  if (pwm == 0) {
    stallSince = 0;
  } else if (stallSince == 0 || abs(potNow - stallPot) >= 3) {
    stallPot = potNow;
    stallSince = millis();
  } else if (millis() - stallSince >= STALL_LIMIT_MS) {
    stallFault = potFault = true;
    pwm = 0;  // 전원을 끄고 기계 결합과 보정을 확인해야 다시 시도 가능
  }
  setMotor(MOT_S, pwm);
}

void driveControl() {
  if (wdStop || !steerCal || potFault || rawMode) {
    curL = curR = 0;
    setMotor(MOT_L, 0); setMotor(MOT_R, 0);
    return;
  }
  int tl = targetL, tr = targetR;
  if (tl == 0) curL = 0;
  if (tr == 0) curR = 0;
  curL = stepToward(curL, tl, DRIVE_STEP);
  curR = stepToward(curR, tr, DRIVE_STEP);
  setMotor(MOT_L, curL);
  setMotor(MOT_R, curR);
}

void measureOneUltrasonic() {
  uint8_t i = usIdx;
  digitalWrite(US_TRIG[i], LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG[i], LOW);
  unsigned long t = pulseIn(US_ECHO[i], HIGH, US_TIMEOUT_US);
  usCm[i] = (t == 0) ? -1 : (int)(t / 58);
  usIdx = (usIdx + 1) % 6;      // 한 번에 하나씩 → 서로의 소리를 잘못 받는 간섭 방지
}

void report() {
  uint8_t flags = (wdStop ? 1 : 0) | (steerCal ? 0 : 2) | (potFault ? 4 : 0) | 16;
  Serial.print(F("S,"));
  Serial.print(potNow); Serial.print(',');
  Serial.print(potTarget);
  for (uint8_t i = 0; i < 6; i++) { Serial.print(','); Serial.print(usCm[i]); }
  Serial.print(','); Serial.println(flags);
}

void hardStop() {
  targetL = targetR = curL = curR = 0;
  rawMode = false; steerRawPwm = 0; gotCmd = false; wdStop = true;
  setMotor(MOT_L, 0); setMotor(MOT_R, 0); setMotor(MOT_S, 0);
}

void handleLine(char *s) {
  if (s[0] == 'X' && s[1] == 0) { hardStop(); return; }
  if (s[0] == 'C' && s[1] == ',') {
    long a, b, c; char extra;
    if (sscanf(s + 2, "%ld,%ld,%ld%c", &a, &b, &c, &extra) == 3 &&
        a >= -100 && a <= 100 && b >= -255 && b <= 255 && c >= -255 && c <= 255) {
      steerCmd = constrain(a, -100, 100);
      targetL = constrain(b, -255, 255);
      targetR = constrain(c, -255, 255);
      rawMode = false;
      lastCmd = millis();
      gotCmd = true;
      wdStop = false;
    }
  } else if (s[0] == 'M' && s[1] == ',') {
    hardStop(); // 직접 PWM 보정은 steer_only.ino 에서만
  } else if (s[0] == 'P') {
    report();
  }
}

void readSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (!discardLine && bufLen > 0) { buf[bufLen] = 0; handleLine(buf); }
      bufLen = 0; discardLine = false;
    } else if (!discardLine && bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = ch;
    } else {
      bufLen = 0; discardLine = true; // 줄 전체를 버림
    }
  }
}

void setup() {
  Serial.begin(115200);
  loadCal();
  MotorPins all[3] = {MOT_L, MOT_R, MOT_S};
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(all[i].pwm, OUTPUT); pinMode(all[i].in1, OUTPUT); pinMode(all[i].in2, OUTPUT);
    setMotor(all[i], 0);
  }
  for (uint8_t i = 0; i < 6; i++) { pinMode(US_TRIG[i], OUTPUT); pinMode(US_ECHO[i], INPUT); digitalWrite(US_TRIG[i], LOW); }
  potNow = analogRead(POT_PIN);
  Serial.println(F("# CLE53 drive firmware ready"));
}

void loop() {
  readSerial();
  unsigned long now = millis();
  wdStop = !gotCmd || (now - lastCmd > WATCHDOG_MS);
  if (wdStop) { hardStop(); }

  if (now - lastCtrl >= 10) { lastCtrl = now; steeringControl(); driveControl(); }
  if (now - lastUs >= 30)   { lastUs = now; measureOneUltrasonic(); } // 간섭을 줄이며 순차 전송
  if (now - lastReport >= REPORT_MS) { lastReport = now; report(); }
}
