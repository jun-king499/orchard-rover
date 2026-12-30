/*
 * ============================================================
 *  Rocker-Bogie Rover 하위 제어기 (Arduino Mega 2560)
 *  ROS2(Jetson Orin Nano) 상위 제어 연동 버전 v6 (주행/엔코더 방향 보정)
 * ============================================================
 *
 *  구조:
 *    [Nav2 / teleop / joystick] --(/cmd_vel, 표준 ROS2 토픽)-->
 *    [Jetson: rclpy 브리지 노드 + pyserial] --(USB 시리얼)-->
 *    [본 아두이노: PID 실행 전담, ROS2 자체는 모름]
 *
 *
 * ------------------------------------------------------------
 *  주행모터 인덱스 순서 (배열 0~5번)
 * ------------------------------------------------------------
 *    0 = FL (좌전)   1 = FR (우전)
 *    2 = ML (좌중)   3 = MR (우중)
 *    4 = RL (좌후)   5 = RR (우후)
 *  -> 좌측 그룹: D_FL, D_ML, D_RL (인덱스 0,2,4 짝수)
 *     우측 그룹: D_FR, D_MR, D_RR (인덱스 1,3,5 홀수)
 *
 *  조향모터 인덱스 순서 (배열 0~3번)
 *    0 = FL (좌전)   1 = FR (우전)
 *    2 = RL (좌후)   3 = RR (우후)
 *
 * ------------------------------------------------------------
 *  시리얼 프로토콜 (115200 baud, 줄바꿈 '\n' 종료)
 * ------------------------------------------------------------
 *  [Jetson -> Mega] 수신 명령
 *    V <r0> <r1> <r2> <r3> <r4> <r5>   주행 6개 목표 RPM (순서: FL FR ML MR RL RR)
 *    S <d0> <d1> <d2> <d3>             조향 4개 목표 각도 (순서: FL FR RL RR)
 *    E 1                               활성화 (조향 현재위치 호밍 + 주행 동작 허용)
 *    E 0                               비활성화 (즉시 정지)
 *    P L                               제자리 좌회전 자세 프리셋
 *    P R                               제자리 우회전 자세 프리셋
 *
 *  [Mega -> Jetson] 송신 텔레메트리 (기본 20Hz)
 *    T <ms> V <r0> <r1> <r2> <r3> <r4> <r5> S <d0> <d1> <d2> <d3> E <0|1>
 *    (V 순서: FL FR ML MR RL RR / S 순서: FL FR RL RR)
 *
 *  [워치독 / 부팅 안전]
 *    - 부팅/리셋 직후에는 ESC Servo를 attach하지 않음 (신호 출력 차단)
 *    - E 1 수신 후에만 중립값을 미리 설정하고 ESC attach
 *    - 최초 attach 이후 E 0/Watchdog에서는 ESC를 detach하지 않고 중립 PWM을 계속 유지
 *    - ESC_STARTUP_NEUTRAL_MS 동안 중립 유지
 *    - 그 후 V 0 0 0 0 0 0 을 한 번 확인해야 실제 주행 명령 허용
 *    - 유효한 V 명령이 WATCHDOG_MS 이상 안 들어오면 주행 즉시 중립 정지
 *    - S/P 명령만으로는 주행 워치독이 갱신되지 않음
 *    -> 시리얼 포트 open에 의한 Arduino reset 및 상위제어 이상 시 폭주 방지
 * ============================================================
 */

#include <Arduino.h>
#include <Servo.h>

const uint8_t NUM_DRIVE = 6;
const uint8_t NUM_STEER = 4;

// ============================================================
//  핀 배치 (기존과 동일)
// ============================================================
const uint8_t DRIVE_SIG[NUM_DRIVE]   = { 23, 25, 27, 29, 31, 33 };
const uint8_t DRIVE_ENC_A[NUM_DRIVE] = { 2, 3, 18, 19, 20, 21 };
const uint8_t DRIVE_ENC_B[NUM_DRIVE] = { 37, 39, 41, 43, 45, 47 };

const uint8_t STEER_PWM[NUM_STEER]   = { 11, 12, 6, 7 };
const uint8_t STEER_DIR[NUM_STEER]   = { 22, 24, 26, 28 };
const uint8_t STEER_BRK[NUM_STEER]   = { 30, 32, 34, 36 };
const uint8_t STEER_ENC_A[NUM_STEER] = { A0, A2, A4, A6 };
const uint8_t STEER_ENC_B[NUM_STEER] = { A1, A3, A5, A7 };

// 조향 코너: FL(좌전) FR(우전) RL(좌후) RR(우후)
enum { FL = 0, FR = 1, RL = 2, RR = 3 };

// ★ 주행모터: FL(좌전) FR(우전) ML(좌중) MR(우중) RL(좌후) RR(우후)
enum { D_FL = 0, D_FR = 1, D_ML = 2, D_MR = 3, D_RL = 4, D_RR = 5 };


// ============================================================
//  주행모터 / 엔코더 방향 보정
//  기준: +RPM = 차량 전진, -RPM = 차량 후진
//  실제 테스트 결과 반영
// ============================================================
const bool DRIVE_INVERT[NUM_DRIVE] = {
  false,  // FL
  true,   // FR
  false,  // ML
  false,  // MR
  true,   // RL
  true    // RR
};

const bool DRIVE_ENC_INVERT[NUM_DRIVE] = {
  false,  // FL
  false,  // FR
  true,   // ML
  true,   // MR
  false,  // RL
  true    // RR
};

// ============================================================
//  주행 파라미터 (기존 튜닝값)
// ============================================================
const int   D_PULSE_NEUTRAL = 1488;
const int   D_PULSE_MIN = 1000, D_PULSE_MAX = 2000;
int         D_OUTPUT_LIMIT = 200;
const float D_TARGET_RPM_MAX = 20.0;
int         D_DEADBAND_COMP = 55;
const float D_ENC_PPR = 128.0, D_GEAR = 1.0;
volatile uint32_t D_EDGE_MIN_US = 300;

float D_Kp = 4.0, D_Ki = 1.0, D_Kd = 0.0;
float D_RPM_FILTER = 0.85;

const uint16_t D_PID_HZ = 20;
const uint32_t D_PID_DT_US = 1000000UL / D_PID_HZ;
const float D_RAMP_RATE = 10.0;   // 2초에 0->20RPM

// ============================================================
//  조향 파라미터 (기존 튜닝값)
// ============================================================
const float S_PULSE_PER_REV = 1176.0;
const float S_PULSE_PER_DEG = S_PULSE_PER_REV / 360.0;
const float S_LIMIT_DEG = 47.73;

float S_Kp = 10.0, S_Ki = 0.0, S_Kd = 0.0;

const long S_DEADBAND = 0;   // 약 0.61deg: 목표점 근처 헌팅 완화
const int  S_PWM_MIN_MOVE = 40;
const int  S_PWM_MAX = 255;

const uint16_t S_PID_HZ = 100;
const uint32_t S_PID_DT_US = 1000000UL / S_PID_HZ;

// ============================================================
//  시스템 상태
// ============================================================
bool systemEnabled = false;

// 주행 ESC 부팅/Enable 안전 상태
bool driveEscAttached = false;
bool driveArming = false;
bool driveReady = false;
bool driveNeedZeroHandshake = true;
uint32_t driveArmStartMillis = 0;
const uint32_t ESC_STARTUP_NEUTRAL_MS = 2000; // Enable 후 최소 2초간 중립 유지
const float ZERO_V_EPS_RPM = 0.05f;           // 0 RPM handshake 판정 허용오차

// ============================================================
//  워치독
// ============================================================
const uint32_t WATCHDOG_MS = 500;   // 유효한 V 명령이 이 시간 안에 없으면 주행 정지
uint32_t lastDriveCmdMillis = 0;
bool     watchdogTripped = false;

// ============================================================
//  전역 상태 - 주행 (배열 인덱스는 위 D_FL..D_RR 순서)
// ============================================================
Servo driveEsc[NUM_DRIVE];
volatile long     dEncCount[NUM_DRIVE] = {0};
volatile uint32_t dLastEdge[NUM_DRIVE] = {0};
long     dEncPrev[NUM_DRIVE] = {0};
float    dMeasRPM_f[NUM_DRIVE] = {0};
float    dTargetRPM[NUM_DRIVE]  = {0};
float    dRampRPM[NUM_DRIVE]    = {0};
float    dIntegral[NUM_DRIVE] = {0};
float    dPrevErr[NUM_DRIVE]  = {0};
int      dCurPulse[NUM_DRIVE];

// ============================================================
//  전역 상태 - 조향 (배열 인덱스는 위 FL..RR 순서)
// ============================================================
volatile long sEncCount[NUM_STEER] = {0};
uint8_t  sLastA[NUM_STEER];
long     sTargetPulse[NUM_STEER] = {0};
float    sIntegral[NUM_STEER] = {0};
float    sPrevErr[NUM_STEER]  = {0};
bool     sAtTarget[NUM_STEER] = {false};

uint32_t lastDrivePID = 0, lastSteerPID = 0, lastDriveRamp = 0, lastTeleMs = 0;
const uint16_t TELE_HZ = 20;
const uint32_t TELE_MS = 1000UL / TELE_HZ;

// ============================================================
//  주행 엔코더 ISR
// ============================================================
inline void driveEncHandler(uint8_t i){
  uint32_t now = micros();
  if (now - dLastEdge[i] < D_EDGE_MIN_US) return;
  dLastEdge[i] = now;

  bool dec = (digitalRead(DRIVE_ENC_A[i]) == digitalRead(DRIVE_ENC_B[i]));
  if (DRIVE_ENC_INVERT[i]) dec = !dec;

  if (dec) dEncCount[i]--;
  else     dEncCount[i]++;
}
void dISR0(){ driveEncHandler(0); }
void dISR1(){ driveEncHandler(1); }
void dISR2(){ driveEncHandler(2); }
void dISR3(){ driveEncHandler(3); }
void dISR4(){ driveEncHandler(4); }
void dISR5(){ driveEncHandler(5); }
void (*driveISR[NUM_DRIVE])() = { dISR0, dISR1, dISR2, dISR3, dISR4, dISR5 };

// ============================================================
//  20kHz PWM (조향)
// ============================================================
void setupSteerPWM20kHz(){
  for (uint8_t i = 0; i < NUM_STEER; i++) pinMode(STEER_PWM[i], OUTPUT);
  TCCR1A = 0; TCCR1B = 0;
  TCCR1A |= (1 << WGM11);
  TCCR1B |= (1 << WGM12) | (1 << WGM13) | (1 << CS10);
  ICR1 = 799;
  TCCR1A |= (1 << COM1A1) | (1 << COM1B1);
  OCR1A = 0; OCR1B = 0;

  TCCR4A = 0; TCCR4B = 0;
  TCCR4A |= (1 << WGM41);
  TCCR4B |= (1 << WGM42) | (1 << WGM43) | (1 << CS40);
  ICR4 = 799;
  TCCR4A |= (1 << COM4A1) | (1 << COM4B1);
  OCR4A = 0; OCR4B = 0;
}
void steerSetPWM(uint8_t i, int duty){
  if (duty < 0) duty = 0;
  if (duty > 255) duty = 255;
  uint16_t ocr = (uint16_t)((long)duty * 799 / 255);
  switch (i){
    case 0: OCR1A = ocr; break;
    case 1: OCR1B = ocr; break;
    case 2: OCR4A = ocr; break;
    case 3: OCR4B = ocr; break;
  }
}

// ============================================================
//  출력 함수
// ============================================================
void driveWritePulse(uint8_t i, int us){
  // 장착/배선 방향이 반대인 모터는 중립(1488us)을 기준으로 출력 방향을 반전한다.
  // Jetson/상위제어기에서는 항상 +RPM=전진, -RPM=후진 규칙만 사용하면 된다.
  if (DRIVE_INVERT[i]){
    us = D_PULSE_NEUTRAL - (us - D_PULSE_NEUTRAL);
  }

  if (us < D_PULSE_MIN) us = D_PULSE_MIN;
  if (us > D_PULSE_MAX) us = D_PULSE_MAX;
  dCurPulse[i] = us;

  // Servo 라이브러리는 detach 상태에서도 writeMicroseconds()로 내부 pulse 값을
  // 미리 저장할 수 있다. attach 직후 기본 1500us가 나가는 것을 피하기 위해
  // 항상 desired pulse를 먼저 기록해 둔다.
  driveEsc[i].writeMicroseconds(us);
}

void attachDriveEscNeutral(){
  if (driveEscAttached) return;

  // 중요: attach 전에 중립 pulse를 먼저 기록한다.
  // 이렇게 하면 attach 순간 Servo 기본값(통상 1500us) 대신 1488us 중립에서 시작한다.
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    driveWritePulse(i, D_PULSE_NEUTRAL);
  }
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    driveEsc[i].attach(DRIVE_SIG[i], D_PULSE_MIN, D_PULSE_MAX);
    driveWritePulse(i, D_PULSE_NEUTRAL);
  }
  driveEscAttached = true;
}

// v5에서는 정상 Disable 경로에서 사용하지 않는다. 부팅 전 안전 초기화용/수동 비상 용도로만 남김.
void detachDriveEsc(){
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    if (driveEsc[i].attached()) driveEsc[i].detach();
    pinMode(DRIVE_SIG[i], OUTPUT);
    digitalWrite(DRIVE_SIG[i], LOW); // disable 상태에서는 제어 pulse 자체를 차단
    dCurPulse[i] = D_PULSE_NEUTRAL;
  }
  driveEscAttached = false;
}
void steerDrive(uint8_t i, int signedDuty){
  if (signedDuty == 0){ digitalWrite(STEER_BRK[i], HIGH); steerSetPWM(i, 0); return; }
  digitalWrite(STEER_BRK[i], LOW);
  digitalWrite(STEER_DIR[i], signedDuty > 0 ? HIGH : LOW);
  int d = abs(signedDuty);
  if (d < S_PWM_MIN_MOVE) d = S_PWM_MIN_MOVE;
  if (d > S_PWM_MAX) d = S_PWM_MAX;
  steerSetPWM(i, d);
}

// ============================================================
//  조향 엔코더 폴링
// ============================================================
void steerPollEncoders(){
  for (uint8_t i = 0; i < NUM_STEER; i++){
    uint8_t a = digitalRead(STEER_ENC_A[i]);
    if (a != sLastA[i]){
      if (a == HIGH){
        if (digitalRead(STEER_ENC_B[i]) == LOW) sEncCount[i]++;
        else                                    sEncCount[i]--;
      }
      sLastA[i] = a;
    }
  }
}

// ============================================================
//  주행 감가속 램프
// ============================================================
void updateDriveRamp(float dt){
  float step = D_RAMP_RATE * dt;
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    float diff = dTargetRPM[i] - dRampRPM[i];
    if (fabs(diff) <= step) dRampRPM[i] = dTargetRPM[i];
    else dRampRPM[i] += (diff > 0 ? step : -step);
  }
}

// ============================================================
//  주행 속도 PID
// ============================================================
void driveRunPID(float dt){
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    noInterrupts(); long c = dEncCount[i]; interrupts();
    long delta = c - dEncPrev[i]; dEncPrev[i] = c;
    float rpm = (delta / dt) / (D_ENC_PPR * D_GEAR) * 60.0;
    dMeasRPM_f[i] = D_RPM_FILTER * dMeasRPM_f[i] + (1.0 - D_RPM_FILTER) * rpm;

    // 비활성 또는 워치독 발동 시 attach된 ESC에는 중립 PWM을 계속 유지
    if (!systemEnabled || !driveReady || watchdogTripped){
      if (driveEscAttached) driveWritePulse(i, D_PULSE_NEUTRAL);
      dIntegral[i] = 0;
      dPrevErr[i] = 0;
      continue;
    }

    float err = dRampRPM[i] - dMeasRPM_f[i];
    dIntegral[i] += err * dt;
    if (D_Ki > 0.0f){
      if (dIntegral[i]*D_Ki >  D_OUTPUT_LIMIT) dIntegral[i] =  D_OUTPUT_LIMIT/D_Ki;
      if (dIntegral[i]*D_Ki < -D_OUTPUT_LIMIT) dIntegral[i] = -D_OUTPUT_LIMIT/D_Ki;
    } else {
      dIntegral[i] = 0.0f;
    }
    float deriv = (err - dPrevErr[i]) / dt; dPrevErr[i] = err;
    float u = D_Kp*err + D_Ki*dIntegral[i] + D_Kd*deriv;
    if (u >  D_OUTPUT_LIMIT) u =  D_OUTPUT_LIMIT;
    if (u < -D_OUTPUT_LIMIT) u = -D_OUTPUT_LIMIT;

    int pulse;
    if (dRampRPM[i] == 0.0 && dTargetRPM[i] == 0.0){
      pulse = D_PULSE_NEUTRAL; dIntegral[i] = 0; dPrevErr[i] = 0;
    } else {
      int ui = (int)u;
      if (ui > 0 && ui <  D_DEADBAND_COMP) ui =  D_DEADBAND_COMP;
      if (ui < 0 && ui > -D_DEADBAND_COMP) ui = -D_DEADBAND_COMP;
      pulse = D_PULSE_NEUTRAL + ui;
    }
    driveWritePulse(i, pulse);
  }
}

// ============================================================
//  조향 위치 PID
//  (조향은 워치독 발동해도 마지막 목표각을 유지 -> 급격한 자세변화 방지.
//   단, systemEnabled=false면 정지)
// ============================================================
void steerRunPID(float dt){
  for (uint8_t i = 0; i < NUM_STEER; i++){
    if (!systemEnabled){ steerDrive(i, 0); continue; }

    noInterrupts(); long c = sEncCount[i]; interrupts();
    long err = sTargetPulse[i] - c;
    if (labs(err) <= S_DEADBAND){ steerDrive(i, 0); sIntegral[i]=0; sAtTarget[i]=true; continue; }
    sAtTarget[i] = false;
    float e = (float)err;
    sIntegral[i] += e * dt;
    if (S_Ki > 0){
      float iMax = S_PWM_MAX / S_Ki;
      if (sIntegral[i] >  iMax) sIntegral[i] =  iMax;
      if (sIntegral[i] < -iMax) sIntegral[i] = -iMax;
    }
    float deriv = (e - sPrevErr[i]) / dt; sPrevErr[i] = e;
    float out = S_Kp*e + S_Ki*sIntegral[i] + S_Kd*deriv;
    steerDrive(i, (int)out);
  }
}

// ============================================================
//  조향 목표 설정 헬퍼
// ============================================================
void setSteerDeg(uint8_t i, float deg){
  if (deg >  S_LIMIT_DEG) deg =  S_LIMIT_DEG;
  if (deg < -S_LIMIT_DEG) deg = -S_LIMIT_DEG;
  sTargetPulse[i] = (long)(deg * S_PULSE_PER_DEG);
  sIntegral[i] = 0;
}
void presetPivot(bool turnLeft){
  // 대각선(십자) 배치: FL,RR 같은 부호 / FR,RL 반대 부호
  // Both pivot directions use the verified right-pivot steering posture.
  // Reverse wheel drive directions with V commands in the bridge.
  (void)turnLeft;
  const float s = 1.0f;
  setSteerDeg(FL,  s * S_LIMIT_DEG);
  setSteerDeg(FR, -s * S_LIMIT_DEG);
  setSteerDeg(RL, -s * S_LIMIT_DEG);
  setSteerDeg(RR,  s * S_LIMIT_DEG);
}

// ============================================================
//  활성화 / 비활성화
// ============================================================
void doEnable(){
  // 이미 활성화된 상태에서 E 1이 다시 들어오면 조향 원점을 재설정하지 않는다.
  if (systemEnabled){
    Serial.println(F("# ENABLE ALREADY"));
    return;
  }

  // 주의: 절대엔코더/리미트 스위치가 없으므로 최초 E 1 시 현재 조향 위치를
  // 소프트웨어 0도로 간주한다. 최초 Enable 전에 바퀴를 기계적 0도에 맞출 것.
  for (uint8_t i = 0; i < NUM_STEER; i++){
    noInterrupts(); sEncCount[i] = 0; interrupts();
    sTargetPulse[i] = 0; sIntegral[i] = 0; sPrevErr[i] = 0;
  }
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    dTargetRPM[i] = 0;
    dRampRPM[i] = 0;
    dIntegral[i] = 0;
    dPrevErr[i] = 0;
  }

  systemEnabled = true;
  watchdogTripped = true;
  driveReady = false;
  driveNeedZeroHandshake = true;

  // 부팅 중에는 ESC가 detach 상태였고, Enable 시점에만 중립으로 attach한다.
  attachDriveEscNeutral();
  driveArming = true;
  driveArmStartMillis = millis();
  lastDriveCmdMillis = millis();

  Serial.println(F("# ENABLED - ESC NEUTRAL ARMING"));
}

void doDisable(){
  // 먼저 소프트웨어 상태를 비활성화해서 이후 PID가 구동 출력을 만들지 못하게 한다.
  systemEnabled = false;
  watchdogTripped = true;
  driveArming = false;
  driveReady = false;
  driveNeedZeroHandshake = true;

  // 중요(v5): Disable 시 ESC를 detach하지 않는다.
  // 일부 ESC/드라이버는 PWM 신호 소실을 중립으로 보장하지 않아 순간 구동할 수 있다.
  // 이미 attach된 ESC에는 1488us 중립 PWM을 계속 유지한다.
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    dTargetRPM[i] = 0;
    dRampRPM[i] = 0;
    dIntegral[i] = 0;
    dPrevErr[i] = 0;
    if (driveEscAttached) driveWritePulse(i, D_PULSE_NEUTRAL);
  }

  for (uint8_t i = 0; i < NUM_STEER; i++){
    sIntegral[i] = 0;
    sPrevErr[i] = 0;
    steerDrive(i, 0);
  }
  Serial.println(F("# DISABLED - ESC NEUTRAL HOLD"));
}

void updateDriveStartupSafety(){
  if (!systemEnabled || !driveArming) return;

  // Enable 후 지정 시간 동안 ESC에 중립만 유지한다.
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    if (driveEscAttached) driveWritePulse(i, D_PULSE_NEUTRAL);
  }

  if (millis() - driveArmStartMillis >= ESC_STARTUP_NEUTRAL_MS){
    driveArming = false;
    driveReady = false;
    driveNeedZeroHandshake = true;
    watchdogTripped = true;
    Serial.println(F("# ESC ARMING COMPLETE - WAIT V ZERO"));
  }
}

// ============================================================
//  셋업
// ============================================================
void setup(){
  // 가장 먼저 모든 액추에이터 출력을 안전 상태로 만든다.
  systemEnabled = false;
  watchdogTripped = true;
  driveArming = false;
  driveReady = false;
  driveNeedZeroHandshake = true;

  // 주행 ESC: 부팅/리셋 시에는 attach하지 않는다.
  // 신호선을 LOW로 고정해 Servo 기본 pulse가 순간 출력되는 것을 차단한다.
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    pinMode(DRIVE_SIG[i], OUTPUT);
    digitalWrite(DRIVE_SIG[i], LOW);
    driveWritePulse(i, D_PULSE_NEUTRAL); // attach 전에 내부 pulse를 중립으로 preload
  }

  // 조향: PWM 타이머를 켜기 전에 brake를 먼저 걸어 둔다.
  for (uint8_t i = 0; i < NUM_STEER; i++){
    pinMode(STEER_DIR[i], OUTPUT);
    digitalWrite(STEER_DIR[i], LOW);
    pinMode(STEER_BRK[i], OUTPUT);
    digitalWrite(STEER_BRK[i], HIGH);
    pinMode(STEER_PWM[i], OUTPUT);
    digitalWrite(STEER_PWM[i], LOW);
  }
  setupSteerPWM20kHz();

  // 엔코더 입력 초기화
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    pinMode(DRIVE_ENC_A[i], INPUT_PULLUP);
    pinMode(DRIVE_ENC_B[i], INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(DRIVE_ENC_A[i]), driveISR[i], CHANGE);
  }
  for (uint8_t i = 0; i < NUM_STEER; i++){
    pinMode(STEER_ENC_A[i], INPUT_PULLUP);
    pinMode(STEER_ENC_B[i], INPUT_PULLUP);
    steerSetPWM(i, 0);
    sLastA[i] = digitalRead(STEER_ENC_A[i]);
  }

  Serial.begin(115200);

  // 부팅 안정화 동안에도 ESC는 detach 상태라 주행 pulse가 출력되지 않는다.
  delay(500);
  lastDrivePID = micros();
  lastSteerPID = micros();
  lastDriveRamp = micros();
  lastDriveCmdMillis = millis();

  Serial.println(F("# READY SAFE - DRIVE ESC DETACHED"));
  Serial.println(F("# MOTOR MAP: FL FR ML MR RL RR"));
  Serial.println(F("# DRIVE INV: 0 1 0 0 1 1"));
  Serial.println(F("# ENC INV:   0 0 1 1 0 1"));
}

// ============================================================
//  명령 파서 (V / S / E / P)
//  V 순서: FL FR ML MR RL RR   /   S 순서: FL FR RL RR
// ============================================================

// 숫자 토큰을 엄격하게 검사한다. atof()와 달리 NaN/Inf/문자 혼입을 거부.
bool parseFiniteFloat(const char* text, float &out){
  if (!text || *text == '\0') return false;
  char* endp = nullptr;
  double v = strtod(text, &endp);
  if (endp == text || *endp != '\0' || !isfinite(v)) return false;
  out = (float)v;
  return true;
}

void parseCommand(char* line){
  char* tok = strtok(line, " ");
  if (!tok) return;

  if (strcmp(tok, "V") == 0){
    float v[NUM_DRIVE];
    bool ok = true;
    for (uint8_t i = 0; i < NUM_DRIVE; i++){
      char* t = strtok(NULL, " ");
      if (!parseFiniteFloat(t, v[i])){ ok = false; break; }
    }
    // 필요한 6개 뒤에 불필요한 토큰이 더 붙은 손상 명령도 거부
    if (ok && strtok(NULL, " ") != nullptr) ok = false;

    if (ok && systemEnabled){
      // ESC neutral arming 중에는 어떤 V 명령도 실제 목표값으로 사용하지 않는다.
      if (driveArming) return;

      // Enable 후에는 반드시 6개 모두 0 RPM인 V 명령을 먼저 받아야 한다.
      // Jetson에 남아 있던 stale non-zero 명령이 Enable 직후 재전송되어도 움직이지 않는다.
      if (driveNeedZeroHandshake){
        bool allZero = true;
        for (uint8_t i = 0; i < NUM_DRIVE; i++){
          if (fabs(v[i]) > ZERO_V_EPS_RPM){ allZero = false; break; }
        }
        if (!allZero) return;

        for (uint8_t i = 0; i < NUM_DRIVE; i++){
          dTargetRPM[i] = 0;
          dRampRPM[i] = 0;
          dIntegral[i] = 0;
          dPrevErr[i] = 0;
        }
        driveNeedZeroHandshake = false;
        driveReady = true;
        lastDriveCmdMillis = millis();
        watchdogTripped = false;
        Serial.println(F("# DRIVE READY - ZERO V CONFIRMED"));
        return;
      }

      if (!driveReady) return;

      for (uint8_t i = 0; i < NUM_DRIVE; i++){
        float r = v[i];
        if (r >  D_TARGET_RPM_MAX) r =  D_TARGET_RPM_MAX;
        if (r < -D_TARGET_RPM_MAX) r = -D_TARGET_RPM_MAX;
        dTargetRPM[i] = r;
      }
      lastDriveCmdMillis = millis();
      watchdogTripped = false;
    }
  }
  else if (strcmp(tok, "S") == 0){
    float d[NUM_STEER];
    bool ok = true;
    for (uint8_t i = 0; i < NUM_STEER; i++){
      char* t = strtok(NULL, " ");
      if (!parseFiniteFloat(t, d[i])){ ok = false; break; }
    }
    if (ok && strtok(NULL, " ") != nullptr) ok = false;
    if (ok && systemEnabled){
      for (uint8_t i = 0; i < NUM_STEER; i++) setSteerDeg(i, d[i]);
    }
  }
  else if (strcmp(tok, "E") == 0){
    char* t = strtok(NULL, " ");
    char* extra = strtok(NULL, " ");
    if (!t || extra) return;
    if (strcmp(t, "1") == 0) doEnable();
    else if (strcmp(t, "0") == 0) doDisable();
  }
  else if (strcmp(tok, "P") == 0){
    char* t = strtok(NULL, " ");
    char* extra = strtok(NULL, " ");
    if (!t || extra || !systemEnabled) return;
    if (strcmp(t, "L") == 0) presetPivot(true);
    else if (strcmp(t, "R") == 0) presetPivot(false);
    // 중요: P 명령만으로 주행 watchdog를 갱신하지 않는다.
    // 실제 주행 허용은 반드시 유효한 V 명령이 계속 들어와야 한다.
  }
}

void handleSerial(){
  static char buf[64];
  static uint8_t idx = 0;
  static bool overflow = false;

  while (Serial.available()){
    char ch = Serial.read();

    if (ch == '\n' || ch == '\r'){
      if (overflow){
        // 길이가 초과된 라인은 일부만 잘라서 실행하지 않고 통째로 폐기
        overflow = false;
        idx = 0;
        continue;
      }
      if (idx == 0) continue;
      buf[idx] = '\0';
      idx = 0;
      parseCommand(buf);
    }
    else if (!overflow){
      if (idx < sizeof(buf) - 1){
        buf[idx++] = ch;
      } else {
        overflow = true;
        idx = 0;
      }
    }
  }
}

// ============================================================
//  워치독 체크
// ============================================================
void checkWatchdog(){
  if (!systemEnabled) return;

  if (driveReady && !watchdogTripped && (millis() - lastDriveCmdMillis > WATCHDOG_MS)){
    // 유효한 V 명령이 끊기면 즉시 주행 목표/램프/PID 상태를 모두 0으로 만들고 중립 출력.
    // S/P만 계속 들어와도 이 watchdog는 해제되지 않는다.
    watchdogTripped = true;
    for (uint8_t i = 0; i < NUM_DRIVE; i++){
      dTargetRPM[i] = 0;
      dRampRPM[i] = 0;
      dIntegral[i] = 0;
      dPrevErr[i] = 0;
      if (driveEscAttached) driveWritePulse(i, D_PULSE_NEUTRAL);
    }
    Serial.println(F("# WATCHDOG DRIVE STOP"));
  }
}

// ============================================================
//  텔레메트리 (고정 포맷, 파이썬 파싱용)
//  V 순서: FL FR ML MR RL RR   /   S 순서: FL FR RL RR
// ============================================================
void sendTelemetry(){
  Serial.print(F("T "));
  Serial.print(millis());
  Serial.print(F(" V"));
  for (uint8_t i = 0; i < NUM_DRIVE; i++){
    Serial.print(' ');
    Serial.print(dMeasRPM_f[i], 2);
  }
  Serial.print(F(" S"));
  for (uint8_t i = 0; i < NUM_STEER; i++){
    noInterrupts(); long c = sEncCount[i]; interrupts();
    Serial.print(' ');
    Serial.print(c / S_PULSE_PER_DEG, 2);
  }
  Serial.print(F(" E "));
  Serial.println(systemEnabled ? 1 : 0);
}

// ============================================================
//  루프
// ============================================================
void loop(){
  steerPollEncoders();
  handleSerial();
  updateDriveStartupSafety();
  checkWatchdog();

  uint32_t now = micros();

  if (now - lastDriveRamp >= D_PID_DT_US){
    float dt = (now - lastDriveRamp) / 1000000.0;
    lastDriveRamp = now;
    updateDriveRamp(dt);
  }
  if (now - lastDrivePID >= D_PID_DT_US){
    float dt = (now - lastDrivePID) / 1000000.0;
    lastDrivePID = now;
    driveRunPID(dt);
  }
  if (now - lastSteerPID >= S_PID_DT_US){
    float dt = (now - lastSteerPID) / 1000000.0;
    lastSteerPID = now;
    steerRunPID(dt);
  }

  uint32_t ms = millis();
  if (ms - lastTeleMs >= TELE_MS){
    lastTeleMs = ms;
    sendTelemetry();
  }
}
