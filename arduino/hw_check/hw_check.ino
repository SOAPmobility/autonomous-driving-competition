/*
  CLE53 하드웨어 전체 점검 스케치 (Arduino Mega 2560)
  - 노트북의 hw_check.py 가 이 스케치에 명령을 보내 하나씩 시험함
  - 시리얼 모니터로 직접 써도 됨: 115200bps, 줄 끝 "새 줄(Newline)", 아래 명령 입력
  - 모든 동작은 정해진 시간만 움직이고 스스로 멈춤 (노트북 프로그램이 죽어도 계속 돌지 않음)
  - 모터는 "보정 없이 날것 그대로" 돌림 → 어느 쪽 invert 를 켜야 하는지 hw_check.py 가 알려줌

  명령 (한 줄에 하나)
    PING                    → PONG,hwcheck,1
    US                      → US,<s1>,...,<s6>        초음파 6개 (cm, -1 = 반사 없음)
    POT                     → POT,<값>
    POTN,<횟수>             → POTN,<최소>,<최대>,<평균>,<표준편차>   센서 잡음 측정
    CAL                     → CAL,<1/0>,<왼쪽>,<가운데>,<오른쪽>,<방향>   steer_only 로 저장한 보정값
    MOT,<L|R|S>,<pwm>,<ms>  → MOT,<채널>,<시작 pot>,<끝 pot>,<최소 pot>,<최대 pot>,<사유>
                              모터 하나를 pwm(-255~255)으로 ms(최대 3000) 동안 돌리고 멈춤
    GOTO,<목표>,<방향>,<ms> → GOTO,<OK|TIMEOUT|FAULT>,<최종 pot>,<걸린 ms>
                              조향을 목표 pot 값으로 (방향 = +PWM 일 때 pot 이 커지면 1, 작아지면 -1)
    STOP                    → STOP  모든 모터 정지
*/

#include <EEPROM.h>

// ───────── 핀 (팀 핀맵, cle53_drive.ino 와 같음) ─────────
struct MotorPins { uint8_t pwm, in1, in2; };
const MotorPins MOT_L = {2, 3, 4};      // MD1 뒷바퀴 왼쪽
const MotorPins MOT_R = {5, 6, 7};      // MD2 뒷바퀴 오른쪽
const MotorPins MOT_S = {9, 22, 23};    // MD3 조향
const uint8_t POT_PIN = A0;

// 초음파: S1 후방 대각 좌, S2 후방 대각 우, S3 좌측면(문), S4 우측면(문), S5 후면 좌, S6 후면 우 (좌우 = 운전석 기준, 전방은 라이다)
const uint8_t US_TRIG[6] = {24, 26, 28, 30, 32, 34};
const uint8_t US_ECHO[6] = {25, 27, 29, 31, 33, 35};

const unsigned long US_TIMEOUT_US = 30000;   // 약 5m 까지 (점검용이라 길게)
const unsigned long MAX_RUN_MS = 3000;       // 한 번에 모터를 돌릴 수 있는 최대 시간
const int POT_FAULT_LOW = 5, POT_FAULT_HIGH = 1018;
const int STEER_KP = 3, STEER_MIN_PWM = 70, STEER_MAX_PWM = 200, STEER_DEADBAND = 4;
const int DRIVE_RAMP_MS = 200;               // 뒷바퀴는 서서히 올리고 내림 (기어 보호)

// steer_only.ino 와 같은 저장 형식 (같아야 읽을 수 있음)
const uint16_t EE_MAGIC = 0xC153;
struct Cal { uint16_t magic; int left, center, right, dir; };

char buf[40];
uint8_t bufLen = 0;

void setMotor(const MotorPins &m, int v) {
  v = constrain(v, -255, 255);
  digitalWrite(m.in1, v > 0 ? HIGH : LOW);
  digitalWrite(m.in2, v < 0 ? HIGH : LOW);
  analogWrite(m.pwm, abs(v));
}

void stopAll() { setMotor(MOT_L, 0); setMotor(MOT_R, 0); setMotor(MOT_S, 0); }

bool potFault(int p) { return p < POT_FAULT_LOW || p > POT_FAULT_HIGH; }

int readPot() {                         // 4번 평균 (steer_only 와 같은 방식)
  long s = 0;
  for (uint8_t i = 0; i < 4; i++) s += analogRead(POT_PIN);
  return s / 4;
}

int readUltrasonic(uint8_t i) {
  digitalWrite(US_TRIG[i], LOW);  delayMicroseconds(2);
  digitalWrite(US_TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(US_TRIG[i], LOW);
  unsigned long t = pulseIn(US_ECHO[i], HIGH, US_TIMEOUT_US);
  return (t == 0) ? -1 : (int)(t / 58);
}

void cmdUS() {
  int d[6];
  for (uint8_t i = 0; i < 6; i++) { d[i] = readUltrasonic(i); delay(30); }   // 하나씩, 간격 두고 (서로 간섭 방지)
  Serial.print(F("US"));
  for (uint8_t i = 0; i < 6; i++) { Serial.print(','); Serial.print(d[i]); }
  Serial.println();
}

void cmdPOTN(int n) {
  n = constrain(n, 10, 1000);
  int mn = 1023, mx = 0; long sum = 0; long sq = 0;
  for (int i = 0; i < n; i++) {
    int v = analogRead(POT_PIN);       // 평균 없이 날것 그대로 (잡음을 보려는 것)
    mn = min(mn, v); mx = max(mx, v); sum += v; sq += (long)v * v;
    delay(1);
  }
  float mean = (float)sum / n;
  float var = (float)sq / n - mean * mean;
  if (var < 0) var = 0;
  Serial.print(F("POTN,")); Serial.print(mn); Serial.print(','); Serial.print(mx); Serial.print(',');
  Serial.print(mean, 1); Serial.print(','); Serial.println(sqrt(var), 2);
}

void cmdCAL() {
  Cal k; EEPROM.get(0, k);
  bool ok = (k.magic == EE_MAGIC);
  Serial.print(F("CAL,")); Serial.print(ok ? 1 : 0);
  Serial.print(','); Serial.print(ok ? k.left : -1);
  Serial.print(','); Serial.print(ok ? k.center : -1);
  Serial.print(','); Serial.print(ok ? k.right : -1);
  Serial.print(','); Serial.println(ok ? k.dir : 0);
}

// 모터 하나를 정해진 시간만 돌림. 조향이면 pot 을 지켜보다 이상하면 바로 멈춤
void cmdMOT(char ch, int pwm, unsigned long ms) {
  ms = min(ms, MAX_RUN_MS);
  pwm = constrain(pwm, -255, 255);
  const MotorPins *m = (ch == 'L') ? &MOT_L : (ch == 'R') ? &MOT_R : (ch == 'S') ? &MOT_S : 0;
  if (!m) { Serial.println(F("ERR,channel")); return; }
  int p0 = readPot(), pmin = p0, pmax = p0;
  const char *why = "OK";
  unsigned long t0 = millis();
  while (true) {
    unsigned long t = millis() - t0;
    if (t >= ms) break;
    int v = pwm;
    if (ch != 'S') {                                  // 뒷바퀴: 서서히 올리고 내림
      if (t < (unsigned long)DRIVE_RAMP_MS) v = (long)pwm * t / DRIVE_RAMP_MS;
      else if (ms - t < (unsigned long)DRIVE_RAMP_MS) v = (long)pwm * (ms - t) / DRIVE_RAMP_MS;
    }
    setMotor(*m, v);
    int p = readPot();
    pmin = min(pmin, p); pmax = max(pmax, p);
    if (ch == 'S' && potFault(p)) { why = "FAULT"; break; }   // 센서 선 빠짐 → 즉시 정지
    if (Serial.available() && Serial.peek() == 'X') { Serial.read(); why = "ABORT"; break; }
    delay(5);
  }
  setMotor(*m, 0);
  delay(150);                                         // 관성으로 조금 더 도는 것까지 기다렸다가 읽음
  int p1 = readPot();
  Serial.print(F("MOT,")); Serial.print(ch); Serial.print(',');
  Serial.print(p0); Serial.print(','); Serial.print(p1); Serial.print(',');
  Serial.print(pmin); Serial.print(','); Serial.print(pmax); Serial.print(',');
  Serial.println(why);
}

// 조향을 목표 pot 값으로. 보정값이 있으면 그 범위를 넘는 목표는 받지 않음
void cmdGOTO(int target, int dir, unsigned long ms) {
  ms = min(ms, MAX_RUN_MS);
  if (dir != 1 && dir != -1) { Serial.println(F("ERR,dir")); return; }
  Cal k; EEPROM.get(0, k);
  int lo = 30, hi = 993;
  if (k.magic == EE_MAGIC) { lo = min(k.left, k.right); hi = max(k.left, k.right); }
  target = constrain(target, lo, hi);
  unsigned long t0 = millis();
  const char *res = "TIMEOUT";
  int p = readPot();
  int settled = 0;
  while (millis() - t0 < ms) {
    p = readPot();
    if (potFault(p)) { res = "FAULT"; break; }
    int err = (target - p) * dir;
    if (abs(err) <= STEER_DEADBAND) {
      setMotor(MOT_S, 0);
      if (++settled >= 10) { res = "OK"; break; }      // 50ms 동안 계속 목표 안이면 도착
    } else {
      settled = 0;
      int v = STEER_KP * err;
      if (abs(v) < STEER_MIN_PWM) v = (v > 0) ? STEER_MIN_PWM : -STEER_MIN_PWM;
      setMotor(MOT_S, constrain(v, -STEER_MAX_PWM, STEER_MAX_PWM));
    }
    delay(5);
  }
  setMotor(MOT_S, 0);
  Serial.print(F("GOTO,")); Serial.print(res); Serial.print(',');
  Serial.print(p); Serial.print(','); Serial.println(millis() - t0);
}

void handleLine(char *s) {
  if (!strcmp(s, "PING"))      Serial.println(F("PONG,hwcheck,1"));
  else if (!strcmp(s, "US"))   cmdUS();
  else if (!strcmp(s, "POT"))  { Serial.print(F("POT,")); Serial.println(readPot()); }
  else if (!strcmp(s, "CAL"))  cmdCAL();
  else if (!strcmp(s, "STOP")) { stopAll(); Serial.println(F("STOP")); }
  else if (!strncmp(s, "POTN,", 5)) cmdPOTN(atoi(s + 5));
  else if (!strncmp(s, "MOT,", 4) && s[4] && s[5] == ',') {
    int pwm; long ms;
    if (sscanf(s + 6, "%d,%ld", &pwm, &ms) == 2) cmdMOT(s[4], pwm, (unsigned long)max(ms, 0L));
    else Serial.println(F("ERR,args"));
  }
  else if (!strncmp(s, "GOTO,", 5)) {
    int tg, dir; long ms;
    if (sscanf(s + 5, "%d,%d,%ld", &tg, &dir, &ms) == 3) cmdGOTO(tg, dir, (unsigned long)max(ms, 0L));
    else Serial.println(F("ERR,args"));
  }
  else if (s[0]) Serial.println(F("ERR,unknown"));
}

void setup() {
  Serial.begin(115200);
  const MotorPins all[3] = {MOT_L, MOT_R, MOT_S};
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(all[i].pwm, OUTPUT); pinMode(all[i].in1, OUTPUT); pinMode(all[i].in2, OUTPUT);
  }
  stopAll();
  for (uint8_t i = 0; i < 6; i++) { pinMode(US_TRIG[i], OUTPUT); pinMode(US_ECHO[i], INPUT); digitalWrite(US_TRIG[i], LOW); }
  Serial.println(F("# CLE53 hw_check ready"));
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      buf[bufLen] = 0;
      if (bufLen) handleLine(buf);
      bufLen = 0;
    } else if (bufLen < sizeof(buf) - 1) buf[bufLen++] = ch;
    else bufLen = 0;
  }
}
