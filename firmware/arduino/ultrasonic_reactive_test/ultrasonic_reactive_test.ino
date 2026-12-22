// [초음파 6개 단순 반응 구동 코드]
// 전방 감지 -> 후진 / 후방 감지 -> 전진 / 양옆 감지 -> 정지
// 시리얼 모니터 (115200 baud): s 입력 시 강제 정지, g 입력 시 재개

// ================= 1. 방향 및 거리·속도 설정 =================
const bool INVERT_LEFT  = true;   // 뒷바퀴 좌 (전진 방향 반영)
const bool INVERT_RIGHT = true;   // 뒷바퀴 우 (전진 방향 반영)

const int DRIVE_SPEED = 140;      // 구동 속도 (0 ~ 255)
const int DETECT_CM   = 40;       // 장애물 인식 거리 (cm) - 필요시 30~60으로 조절

// ================= 2. 핀 정의 (최종 배선도 기준) =================
const int LEFT_PWM  = 2, LEFT_IN1  = 3, LEFT_IN2  = 4;
const int RIGHT_PWM = 5, RIGHT_IN1 = 6, RIGHT_IN2 = 7;

// S1(전좌), S2(전우), S3(좌), S4(우), S5(후좌), S6(후우)
const int TRIG_PINS[6] = {24, 26, 28, 30, 32, 34};
const int ECHO_PINS[6] = {25, 27, 29, 31, 33, 35};

// ================= 내부 변수 =================
int usDist[6] = {220, 220, 220, 220, 220, 220};
int sonicIdx = 0;
bool isRunning = true; // 업로드 직후 바로 동작 (멈추려면 's')
unsigned long lastSonicTime = 0;
unsigned long lastPrintTime = 0;
const char* statusText = "정지";

void setMotor(int pwmPin, int in1Pin, int in2Pin, int speed, bool invert) {
  if (invert) speed = -speed;
  if (speed > 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
    analogWrite(pwmPin, constrain(speed, 0, 255));
  } else if (speed < 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
    analogWrite(pwmPin, constrain(-speed, 0, 255));
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
    analogWrite(pwmPin, 0);
  }
}

void setDrive(int speed) {
  setMotor(LEFT_PWM,  LEFT_IN1,  LEFT_IN2,  speed, INVERT_LEFT);
  setMotor(RIGHT_PWM, RIGHT_IN1, RIGHT_IN2, speed, INVERT_RIGHT);
}

void updateUltrasonics() {
  if (millis() - lastSonicTime < 25) return;
  lastSonicTime = millis();

  int i = sonicIdx;
  digitalWrite(TRIG_PINS[i], LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PINS[i], HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PINS[i], LOW);

  long dur = pulseIn(ECHO_PINS[i], HIGH, 12000); // 최대 ~206cm
  int cm = (dur == 0) ? 220 : (int)(dur / 58);
  if (cm < 3) cm = 220; // 3cm 미만 노이즈 무시

  usDist[i] = cm;
  sonicIdx = (sonicIdx + 1) % 6;
}

void setup() {
  Serial.begin(115200);

  int pins[6] = {LEFT_PWM, LEFT_IN1, LEFT_IN2, RIGHT_PWM, RIGHT_IN1, RIGHT_IN2};
  for (int i = 0; i < 6; i++) {
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], LOW);
  }
  for (int i = 0; i < 6; i++) {
    pinMode(TRIG_PINS[i], OUTPUT);
    pinMode(ECHO_PINS[i], INPUT);
  }

  setDrive(0);
  Serial.println("=== 초음파 반응 구동 시작 (s: 강제정지 / g: 재개) ===");
}

void loop() {
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 's' || cmd == 'S') {
      isRunning = false;
      setDrive(0);
      statusText = "강제정지";
    } else if (cmd == 'g' || cmd == 'G') {
      isRunning = true;
    }
  }

  updateUltrasonics();

  if (isRunning) {
    bool frontHit = (usDist[0] <= DETECT_CM) || (usDist[1] <= DETECT_CM); // S1, S2
    bool sideHit  = (usDist[2] <= DETECT_CM) || (usDist[3] <= DETECT_CM); // S3, S4
    bool rearHit  = (usDist[4] <= DETECT_CM) || (usDist[5] <= DETECT_CM); // S5, S6

    if (sideHit) {
      setDrive(0);
      statusText = "정지(양옆 감지)";
    } else if (frontHit && rearHit) {
      setDrive(0);
      statusText = "정지(전후 동시)";
    } else if (frontHit) {
      setDrive(-DRIVE_SPEED);
      statusText = "후진(전방 감지)";
    } else if (rearHit) {
      setDrive(DRIVE_SPEED);
      statusText = "전진(후방 감지)";
    } else {
      setDrive(0);
      statusText = "정지(대기)";
    }
  }

  if (millis() - lastPrintTime >= 300) {
    lastPrintTime = millis();
    Serial.print("["); Serial.print(statusText); Serial.print("] ");
    Serial.print("전좌:"); Serial.print(usDist[0]);
    Serial.print(" 전우:"); Serial.print(usDist[1]);
    Serial.print(" 좌:");   Serial.print(usDist[2]);
    Serial.print(" 우:");   Serial.print(usDist[3]);
    Serial.print(" 후좌:"); Serial.print(usDist[4]);
    Serial.print(" 후우:"); Serial.println(usDist[5]);
  }
}
