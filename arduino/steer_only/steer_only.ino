/*
  CLE53 조향만 시험하는 스케치 (Arduino Mega 2560)
  - 조향모터(MD3: PWM D9, IN1 D22, IN2 D23) + 조향 회전 센서(A0)만 사용
  - 시리얼 모니터: 115200bps, 줄 끝 "새 줄(Newline)"
  - 뒷바퀴 모터는 건드리지 않음 → 차를 받침대에 올리지 않아도 됨(조향 바퀴만 움직임)

  명령 (시리얼 모니터에 입력 후 Enter)
    d        모터 방향 자동 확인 (먼저 한 번 실행)
    r / l    오른쪽 / 왼쪽으로 조금 움직이기 (0.15초)
    R C L    지금 위치를 오른쪽 끝 / 가운데 / 왼쪽 끝으로 저장
    C505     가운데 값을 숫자로 직접 지정 (R630, L380 도 같은 방식)
    w        지금 값들을 아두이노에 영구 저장 (전원을 꺼도 유지, 켜면 자동으로 불러옴)
    -100 ~ 100   그 위치로 조향 (0 = 가운데, +100 = 오른쪽 끝)
    c        가운데로 복귀 (0 입력과 같음)
    s        정지
    p        저장된 값 출력 (본 펌웨어에 붙여 넣을 줄)
  상태는 0.2초마다 "pot=값 target=목표 pwm=출력" 으로 표시
*/

#include <EEPROM.h>

const uint8_t PIN_PWM = 9, PIN_IN1 = 22, PIN_IN2 = 23, PIN_POT = A0;

// 보정값: 시험 중에 R / C / L 로 저장해도 되고, 알면 여기 미리 적어도 됨 (-1 = 아직 모름)
int potLeft = -1, potCenter = -1, potRight = -1;

const int JOG_PWM = 150;          // r / l 로 조금 움직일 때 세기
const int JOG_MS = 150;
const float KP = 3.0;             // 오차 1당 PWM. 느리면 키우고, 떨리면 줄임
const int DEADBAND = 4;           // 이만큼 이내면 도착으로 봄
const int MIN_PWM = 70;           // 이보다 약하면 모터가 안 움직임
const int MAX_PWM = 200;
const int END_MARGIN = 15;        // 끝에서 이만큼 덜 꺾음
const unsigned long STALL_MS = 2000;   // 2초 안에 도착 못 하면 멈춤(걸림·과열 방지)

int dirSign = 0;                  // +PWM 을 줬을 때 pot 이 커지면 +1, 작아지면 -1 (d 명령으로 확인)
bool holding = false;
int target = 0, pwmOut = 0;
unsigned long moveStart = 0, lastPrint = 0;
char buf[16]; uint8_t len = 0;

void motor(int v) {
  v = constrain(v, -255, 255);
  digitalWrite(PIN_IN1, v > 0 ? HIGH : LOW);
  digitalWrite(PIN_IN2, v < 0 ? HIGH : LOW);
  analogWrite(PIN_PWM, abs(v));
  pwmOut = v;
}

int readPot() {                   // 4번 읽어 평균 (잡음 줄이기)
  long s = 0;
  for (uint8_t i = 0; i < 4; i++) s += analogRead(PIN_POT);
  return s / 4;
}

bool calibrated() { return potLeft >= 0 && potCenter >= 0 && potRight >= 0 && dirSign != 0; }

int cmdToPot(int c) {             // -100 ~ 100 → pot 목표값
  c = constrain(c, -100, 100);
  int lLim = potLeft  + (potCenter > potLeft  ? END_MARGIN : -END_MARGIN);
  int rLim = potRight + (potCenter > potRight ? END_MARGIN : -END_MARGIN);
  if (c >= 0) return potCenter + (long)(rLim - potCenter) * c / 100;
  return potCenter + (long)(lLim - potCenter) * (-c) / 100;
}

void jog(int sign) {              // sign +1 = 모터 + 방향
  holding = false;
  motor(sign * JOG_PWM); delay(JOG_MS); motor(0);
}

void detectDirection() {
  int a = readPot();
  motor(JOG_PWM); delay(JOG_MS); motor(0); delay(100);
  int b = readPot();
  motor(-JOG_PWM); delay(JOG_MS); motor(0);    // 원래 자리로 되돌리기
  int d = b - a;
  if (abs(d) < 3) {
    Serial.println(F("! pot 이 거의 안 변함: 센서가 조향과 연결됐는지, SMPS 가 켜졌는지 확인"));
    return;
  }
  dirSign = d > 0 ? 1 : -1;
  Serial.print(F("모터 + 방향 → pot ")); Serial.print(d > 0 ? F("증가") : F("감소"));
  Serial.print(F(" (변화 ")); Serial.print(d); Serial.println(F(")  방향 확인 완료"));
  Serial.println(F("(r/l 이 실제 오른쪽/왼쪽과 반대여도 괜찮음. 제어는 저장한 R/C/L 값 기준)"));
}

void printCal() {
  Serial.println(F("---- 본 펌웨어(cle53_drive.ino)에 붙여 넣기 ----"));
  Serial.println(F("const bool STEER_CALIBRATED = true;"));
  Serial.print(F("const int  POT_LEFT   = ")); Serial.print(potLeft);   Serial.println(F(";"));
  Serial.print(F("const int  POT_CENTER = ")); Serial.print(potCenter); Serial.println(F(";"));
  Serial.print(F("const int  POT_RIGHT  = ")); Serial.print(potRight);  Serial.println(F(";"));
  if (dirSign != 0 && potLeft >= 0 && potRight >= 0) {
    int potDir = (potRight >= potLeft) ? 1 : -1;
    Serial.print(F("MotorPins MOT_S = {9, 22, 23, "));
    Serial.print(dirSign == potDir ? F("false") : F("true"));
    Serial.println(F("};   // 조향모터 방향"));
  }
  Serial.print(F("// 좌우 차이 = ")); Serial.print(abs(potRight - potLeft));
  Serial.println(F(" (100 이상이면 충분)"));
  if (potLeft >= 0 && potRight >= 0 && potCenter >= 0) {
    bool between = (potCenter - potLeft) * (potRight - potCenter) > 0;
    if (!between) Serial.println(F("! 가운데 값이 좌우 끝 사이에 있지 않음: 다시 재기"));
    if (min(potLeft, potRight) < 10 || max(potLeft, potRight) > 1013)
      Serial.println(F("! 끝 값이 0 또는 1023 에 닿음: 센서가 멈춤 턱에 걸림 → 가운데를 다시 맞춰 설치"));
  }
}

const uint16_t EE_MAGIC = 0xC153;   // 저장된 값인지 확인하는 표시
struct Cal { uint16_t magic; int left, center, right, dir; };

void saveCal() {
  Cal k = {EE_MAGIC, potLeft, potCenter, potRight, dirSign};
  EEPROM.put(0, k);
  Serial.println(F("영구 저장 완료 (다음에 켜면 자동으로 불러옴)"));
}

void loadCal() {
  Cal k; EEPROM.get(0, k);
  if (k.magic != EE_MAGIC) { Serial.println(F("# 저장된 보정값 없음: d → R, C, L → w 순서로 저장하세요")); return; }
  potLeft = k.left; potCenter = k.center; potRight = k.right; dirSign = k.dir;
  Serial.print(F("# 저장된 보정값 불러옴: 왼쪽 ")); Serial.print(potLeft);
  Serial.print(F(", 가운데 ")); Serial.print(potCenter);
  Serial.print(F(", 오른쪽 ")); Serial.print(potRight);
  Serial.print(F(", 방향 ")); Serial.println(dirSign);
}

void handle(char *s) {
  if (s[0] == 0) return;
  char c = s[0];
  if (c == 'd') detectDirection();
  else if (c == 'r') jog(+1);
  else if (c == 'l') jog(-1);
  else if (c == 's') { holding = false; motor(0); Serial.println(F("정지")); }
  else if (c == 'c') { char z[2] = "0"; handle(z); }                       // 가운데로 복귀 (0 과 같음)
  else if (c == 'R' || c == 'C' || c == 'L') {
    int v = (s[1] >= '0' && s[1] <= '9') ? atoi(s + 1) : readPot();    // 숫자가 붙어 있으면 그 값, 없으면 지금 위치
    v = constrain(v, 0, 1023);
    if (c == 'R') { potRight = v;  Serial.print(F("오른쪽 끝 = ")); }
    if (c == 'C') { potCenter = v; Serial.print(F("가운데 = ")); }
    if (c == 'L') { potLeft = v;   Serial.print(F("왼쪽 끝 = ")); }
    Serial.println(v);
  }
  else if (c == 'w') saveCal();
  else if (c == 'p') printCal();
  else if (c == '-' || (c >= '0' && c <= '9')) {
    if (!calibrated()) { Serial.println(F("! 먼저 d (방향 확인) 와 R, C, L (끝·가운데 저장) 을 하세요")); return; }
    int v = atoi(s);
    target = cmdToPot(v); holding = true; moveStart = millis();
    Serial.print(F("조향 ")); Serial.print(v); Serial.print(F(" → 목표 pot ")); Serial.println(target);
  }
  else Serial.println(F("? 명령: d r l R C L(숫자) c s w p, 또는 -100~100"));
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_PWM, OUTPUT); pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  motor(0);
  Serial.println(F("# 조향 시험 스케치. 순서: d → r/l 로 끝까지 → R, L 저장 → 똑바로 맞추고 C → w(영구 저장) → c, 50, -50 → p"));
  loadCal();
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { buf[len] = 0; handle(buf); len = 0; }
    else if (len < sizeof(buf) - 1) buf[len++] = ch;
  }

  int pot = readPot();
  if (pot < 5 || pot > 1018) {     // 센서 선이 빠지면 0 또는 1023 근처
    if (holding) Serial.println(F("! 센서 값 이상(선 빠짐?) → 정지"));
    holding = false; motor(0);
  }

  if (holding) {
    int err = (target - pot) * dirSign;          // + 이면 모터를 + 방향으로 돌려야 함
    if (abs(err) <= DEADBAND) { motor(0); }
    else {
      int p = (int)(KP * err);
      if (abs(p) < MIN_PWM) p = p > 0 ? MIN_PWM : -MIN_PWM;
      motor(constrain(p, -MAX_PWM, MAX_PWM));
    }
    if (abs(err) > DEADBAND && millis() - moveStart > STALL_MS) {
      holding = false; motor(0);
      Serial.println(F("! 2초 안에 도착 못 함 → 정지 (걸림, 힘 부족이면 MIN_PWM 올리기, 방향 반대면 d 다시)"));
    } else if (abs(err) <= DEADBAND) {
      moveStart = millis();                     // 도착 상태 유지 중에는 타이머 갱신
    }
  }

  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.print(F("pot=")); Serial.print(pot);
    if (holding) { Serial.print(F(" target=")); Serial.print(target); }
    Serial.print(F(" pwm=")); Serial.println(pwmOut);
  }
}
