/*
  CLE53 초음파 6개 확인용 (Arduino Mega 2560)
  - 시리얼 모니터: 115200bps
  - 0.3초마다 6개 거리를 한 줄로 보여줌 (cm, "----" = 반사 없음)
  - 30cm 안에 물체가 있으면 값 옆에 * 표시 → 손을 대 보며 어느 센서가 반응하는지 확인
  - 시리얼 모니터에 g 입력 + Enter: 그래프 모드 (도구 → 시리얼 플로터로 보기)
                     t 입력 + Enter: 다시 표 모드
*/

const char *NAME[6] = {"S1 후방대각좌", "S2 후방대각우", "S3 좌측면", "S4 우측면", "S5 후면좌", "S6 후면우"};
const uint8_t TRIG[6] = {24, 26, 28, 30, 32, 34};
const uint8_t ECHO[6] = {25, 27, 29, 31, 33, 35};

const unsigned long TIMEOUT_US = 30000;   // 약 5m 까지
const int NEAR_CM = 30;
bool graph = false;
int lineCount = 0;

int readCm(uint8_t i) {
  digitalWrite(TRIG[i], LOW);  delayMicroseconds(2);
  digitalWrite(TRIG[i], HIGH); delayMicroseconds(10);
  digitalWrite(TRIG[i], LOW);
  unsigned long t = pulseIn(ECHO[i], HIGH, TIMEOUT_US);
  return (t == 0) ? -1 : (int)(t / 58);
}

void printHeader() {                 // 센서 번호와 위치 안내
  Serial.println();
  for (uint8_t i = 0; i < 6; i++) { Serial.print(NAME[i]); Serial.print(i < 5 ? F(", ") : F("\n")); }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < 6; i++) { pinMode(TRIG[i], OUTPUT); pinMode(ECHO[i], INPUT); digitalWrite(TRIG[i], LOW); }
  Serial.println(F("# 초음파 확인. 센서 앞에 손을 대면 그 칸에 * 가 떠야 함. g = 그래프, t = 표"));
  printHeader();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'g') graph = true;
    if (c == 't') { graph = false; printHeader(); }
  }

  int d[6];
  for (uint8_t i = 0; i < 6; i++) { d[i] = readCm(i); delay(30); }   // 하나씩 차례로 (서로 간섭 방지)

  if (graph) {                       // 시리얼 플로터: 이름:값 형식, 반사 없음은 0
    for (uint8_t i = 0; i < 6; i++) {
      Serial.print(F("S")); Serial.print(i + 1); Serial.print(':');
      Serial.print(d[i] < 0 ? 0 : d[i]);
      Serial.print(i < 5 ? ',' : '\n');
    }
  } else {
    for (uint8_t i = 0; i < 6; i++) {
      char buf[16];
      if (d[i] < 0) snprintf(buf, sizeof(buf), "S%d  ----   ", i + 1);
      else snprintf(buf, sizeof(buf), "S%d %4dcm%s ", i + 1, d[i], d[i] <= NEAR_CM ? "*" : " ");
      Serial.print(buf);
      Serial.print(i < 5 ? F("|") : F("\n"));
    }
    if (++lineCount % 20 == 0) printHeader();   // 20줄마다 제목 다시
  }
  delay(120);
}
