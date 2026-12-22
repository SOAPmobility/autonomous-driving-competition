/*
  CLE53 주행 펌웨어 (Arduino Mega 2560)
  - 노트북 명령을 받아 뒷바퀴 2개와 조향모터를 움직임
  - 조향은 회전 센서(A0)를 보며 목표 위치로 맞춤(위치 제어)
  - 초음파 6개를 차례로 재서 노트북에 보고
  - 명령이 0.3초 끊기면 스스로 정지(워치독)

  시리얼 115200bps, 한 줄 = 한 메시지
    받는 것: C,<steer -100~100>,<left -255~255>,<right -255~255>   (steer + = 오른쪽, 속도 + = 전진)
             M,<pwm -255~255>   조향모터 직접 구동(보정용, + = 오른쪽으로 가야 함)
             P                  상태 즉시 보고
    보내는 것(초당 20회): S,<pot>,<목표 pot>,<us1>,...,<us6>,<flags>
             flags: 1 = 워치독 정지, 2 = 조향 보정 안 됨, 4 = 조향 센서 이상

  ★ 처음 올린 뒤 할 일:
    1) STEER_CALIBRATED = false 상태로 업로드 → 바퀴를 손으로 돌리며 POT_LEFT/CENTER/RIGHT 실측
    2) M,90 명령으로 오른쪽으로 돌아가는지 확인 (반대면 MOT_S.invert = true)
    3) 실측값을 아래에 입력하고 STEER_CALIBRATED = true 로 바꿔 다시 업로드
*/

// ───────── 핀 (팀 핀맵) ─────────
struct MotorPins { uint8_t pwm, in1, in2; bool invert; };
MotorPins MOT_L = {2, 3, 4, true};    // MD1 뒷바퀴 왼쪽
MotorPins MOT_R = {5, 6, 7, true};    // MD2 뒷바퀴 오른쪽 (전진 명령에 뒤로 돌면 invert = true)
MotorPins MOT_S = {9, 22, 23, false}; // MD3 조향 (M,+100 에 바퀴가 왼쪽으로 가면 invert = true)
const uint8_t POT_PIN = A0;           // 조향 회전 센서 OUT

// 초음파: S1 전방좌, S2 전방우, S3 좌측면, S4 우측면, S5 후방좌, S6 후방우 (좌우 = 운전석 기준)
const uint8_t US_TRIG[6] = {24, 26, 28, 30, 32, 34};
const uint8_t US_ECHO[6] = {25, 27, 29, 31, 33, 35};

// ───────── 보정값 (실측해서 채우기) ─────────
// 안전을 위해 기본값 false: 실측 완료 후 true 로 변경하세요.
const bool STEER_CALIBRATED = false;
const int  POT_LEFT   = 300;          // 조향 왼쪽 끝일 때 pot 값
const int  POT_CENTER = 512;          // 바퀴가 똑바로일 때
const int  POT_RIGHT  = 700;          // 오른쪽 끝일 때
const int  STEER_END_MARGIN = 15;     // 끝에서 이만큼 덜 꺾음(기계적 끝에 부딪혀 모터가 버티지 않게)

// ───────── 조향 제어 튜닝 ─────────
const float STEER_KP       = 3.0;     // 오차 1당 PWM. 느리면 키우고, 목표를 지나쳐 떨면 줄임
const int   STEER_DEADBAND = 4;       // 이 정도 오차는 무시(떨림 방지)
const int   STEER_MIN_PWM  = 70;      // 이보다 약하면 모터가 안 움직임
const int   STEER_MAX_PWM  = 200;
const int   POT_FAULT_LOW  = 5, POT_FAULT_HIGH = 1018; // 센서 선이 빠지면 0 또는 1023 근처가 됨

// ───────── 구동 ─────────
const int DRIVE_STEP = 8;             // 10ms마다 바꿀 수 있는 최대 PWM 변화(급출발·급정지로 기어 상하는 것 방지)
const unsigned long WATCHDOG_MS = 300;
const unsigned long US_TIMEOUT_US = 12000; // 약 2m. 짧을수록 루프가 빨라짐
const unsigned long REPORT_MS = 50;

// ───────── 상태 ─────────
int targetL = 0, targetR = 0, curL = 0, curR = 0;
int steerCmd = 0;            // -100~100
int steerRawPwm = 0;         // M 명령
bool rawMode = false;
int potTarget = POT_CENTER;
int potNow = 0;
int usCm[6] = {-1, -1, -1, -1, -1, -1};
uint8_t usIdx = 0;
unsigned long lastCmd = 0, lastCtrl = 0, lastUs = 0, lastReport = 0;
bool wdStop = true;
bool gotCmd = false;         // 부팅 후 첫 명령 전에는 아무것도 움직이지 않음
bool potFault = false;
char buf[48];
uint8_t bufLen = 0;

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
int potDir() { return (POT_RIGHT >= POT_LEFT) ? 1 : -1; }

int steerToPot(int s) {
  s = constrain(s, -100, 100);
  int leftLim  = POT_LEFT  + STEER_END_MARGIN * ((POT_CENTER > POT_LEFT) ? 1 : -1);
  int rightLim = POT_RIGHT + STEER_END_MARGIN * ((POT_CENTER > POT_RIGHT) ? 1 : -1);
  if (s >= 0) return POT_CENTER + (long)(rightLim - POT_CENTER) * s / 100;
  return POT_CENTER + (long)(leftLim - POT_CENTER) * (-s) / 100;
}

void steeringControl() {
  potNow = analogRead(POT_PIN);
  potFault = (potNow < POT_FAULT_LOW || potNow > POT_FAULT_HIGH);
  if (wdStop) { setMotor(MOT_S, 0); return; }
  if (rawMode) { setMotor(MOT_S, steerRawPwm); return; }        // 보정용 직접 구동
  if (!STEER_CALIBRATED || potFault) { setMotor(MOT_S, 0); return; }

  potTarget = steerToPot(steerCmd);
  int err = (potTarget - potNow) * potDir();                    // + 이면 오른쪽으로 더 가야 함
  int pwm = 0;
  if (abs(err) > STEER_DEADBAND) {
    pwm = (int)(STEER_KP * err);
    if (abs(pwm) < STEER_MIN_PWM) pwm = (pwm > 0) ? STEER_MIN_PWM : -STEER_MIN_PWM;
    pwm = constrain(pwm, -STEER_MAX_PWM, STEER_MAX_PWM);
  }
  // 안전: 끝을 넘어섰는데 더 바깥으로 미는 명령이면 멈춤
  int r = (potNow - POT_CENTER) * potDir();
  int rMax = (POT_RIGHT - POT_CENTER) * potDir();
  int lMax = (POT_LEFT - POT_CENTER) * potDir();                // 음수
  if ((r > rMax && pwm > 0) || (r < lMax && pwm < 0)) pwm = 0;
  setMotor(MOT_S, pwm);
}

void driveControl() {
  int tl = wdStop ? 0 : targetL;
  int tr = wdStop ? 0 : targetR;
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
  uint8_t flags = (wdStop ? 1 : 0) | (STEER_CALIBRATED ? 0 : 2) | (potFault ? 4 : 0);
  Serial.print(F("S,"));
  Serial.print(potNow); Serial.print(',');
  Serial.print(potTarget);
  for (uint8_t i = 0; i < 6; i++) { Serial.print(','); Serial.print(usCm[i]); }
  Serial.print(','); Serial.println(flags);
}

void handleLine(char *s) {
  if (s[0] == 'C' && s[1] == ',') {
    int a, b, c;
    if (sscanf(s + 2, "%d,%d,%d", &a, &b, &c) == 3) {
      steerCmd = constrain(a, -100, 100);
      targetL = constrain(b, -255, 255);
      targetR = constrain(c, -255, 255);
      rawMode = false;
      lastCmd = millis();
      gotCmd = true;
      wdStop = false;
    }
  } else if (s[0] == 'M' && s[1] == ',') {
    int a;
    if (sscanf(s + 2, "%d", &a) == 1) {
      steerRawPwm = constrain(a, -255, 255);
      rawMode = true;
      targetL = targetR = 0;
      lastCmd = millis();
      gotCmd = true;
      wdStop = false;
    }
  } else if (s[0] == 'P') {
    report();
  }
}

void readSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (bufLen > 0) { buf[bufLen] = 0; handleLine(buf); bufLen = 0; }
    } else if (bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = ch;
    } else {
      bufLen = 0;   // 너무 긴 줄은 버림
    }
  }
}

void setup() {
  Serial.begin(115200);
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
  if (wdStop) { rawMode = false; steerRawPwm = 0; }

  if (now - lastCtrl >= 10) { lastCtrl = now; steeringControl(); driveControl(); }
  if (now - lastUs >= 15)   { lastUs = now; measureOneUltrasonic(); steeringControl(); }
  if (now - lastReport >= REPORT_MS) { lastReport = now; report(); }
}
