/*
 * RP2040 Motion Simulator v2.1 - USB Audio Speaker
 * 
 * Phil Schatzmann의 Adafruit_TinyUSB_Arduino 사용
 * https://github.com/pschatzmann/Adafruit_TinyUSB_Arduino
 * 
 * Features:
 * - Angle-based motion control
 * - USB Stereo Audio Speaker (16kHz)
 * - EEPROM config storage
 * - Python GUI support
 */

#include <Arduino.h>
#include <EEPROM.h>
#include "Adafruit_TinyUSB.h"

// ========== 핀 정의 ==========
#define M1_RPWM  2
#define M1_LPWM  3
#define M1_REN   4
#define M1_LEN   5

#define M2_RPWM  6
#define M2_LPWM  7
#define M2_REN   8
#define M2_LEN   9

#define ENC1_A   10
#define ENC1_B   11
#define ENC1_Z   12

#define ENC2_A   13
#define ENC2_B   14
#define ENC2_Z   15

#define LED_PIN  25

// ========== 기본 설정 ==========
#define SERIAL_BAUD     115200
#define PWM_FREQ        20000
#define MAX_PWM         250
#define EEPROM_SIZE     512

// USB Audio 설정
#define AUDIO_SAMPLE_RATE   16000  // 16kHz
#define AUDIO_CHANNELS      2      // Stereo
#define AUDIO_BITS          16     // 16-bit

// ========== USB Audio ==========
Adafruit_USBD_Audio usb_audio;

// 오디오 버퍼
volatile int16_t current_audio_left = 0;
volatile int16_t current_audio_right = 0;
volatile bool audio_data_ready = false;

// ========== 설정 구조체 ==========
struct Config {
  uint16_t encoder_cpr;
  uint8_t motor_teeth;
  uint8_t encoder_teeth;
  
  float angle_min;
  float angle_max;
  
  float kp;
  float ki;
  float kd;
  
  uint8_t audio_gain;
  bool audio_enabled;
  
  long center_count1;
  long center_count2;
  
  int8_t enc1_direction;
  int8_t enc2_direction;
  
  uint32_t checksum;
};

Config config;

// ========== 기본값 ==========
void setDefaultConfig() {
  config.encoder_cpr = 7200;
  config.motor_teeth = 40;
  config.encoder_teeth = 20;
  config.angle_min = -10.0f;
  config.angle_max = 10.0f;
  config.kp = 1.0f;
  config.ki = 0.0f;
  config.kd = 0.0f;
  config.audio_gain = 40;
  config.audio_enabled = true;
  config.center_count1 = 0;
  config.center_count2 = 0;
  config.enc1_direction = 1;
  config.enc2_direction = 1;
}

// ========== 체크섬 ==========
uint32_t calculateChecksum() {
  uint32_t sum = 0;
  uint8_t* data = (uint8_t*)&config;
  for (size_t i = 0; i < sizeof(Config) - sizeof(uint32_t); i++) {
    sum += data[i];
  }
  return sum;
}

// ========== EEPROM ==========
void saveConfig() {
  config.checksum = calculateChecksum();
  EEPROM.put(0, config);
  EEPROM.commit();
  Serial.println("CONFIG_SAVED");
}

bool loadConfig() {
  EEPROM.get(0, config);
  if (config.checksum == calculateChecksum()) {
    Serial.println("CONFIG_LOADED");
    return true;
  }
  Serial.println("CONFIG_DEFAULT");
  setDefaultConfig();
  return false;
}

// ========== 계산된 값 ==========
float gear_ratio;
float motor_cpr;
float counts_per_degree;

void updateCalculatedValues() {
  gear_ratio = (float)config.motor_teeth / (float)config.encoder_teeth;
  motor_cpr = config.encoder_cpr * gear_ratio;
  counts_per_degree = motor_cpr / 360.0f;
}

// ========== 전역 변수 ==========
volatile long encoder1_count = 0;
volatile long encoder2_count = 0;

float target_angle1 = 0.0f;
float target_angle2 = 0.0f;

float pid1_integral = 0, pid1_prev_error = 0;
float pid2_integral = 0, pid2_prev_error = 0;

String serial_buffer = "";
uint32_t last_serial_time = 0;
uint32_t loop_counter = 0;
uint32_t last_gui_update = 0;

// ========== USB Audio 콜백 ==========
size_t audio_write_callback(const uint8_t* data, size_t len, Adafruit_USBD_Audio& ref) {
  // 스테레오 16비트 데이터
  int16_t* samples = (int16_t*)data;
  int sample_count = len / 2;  // 16비트 = 2바이트
  
  if (sample_count >= 2) {
    // 가장 최근 샘플 저장 (왼쪽, 오른쪽)
    current_audio_left = samples[sample_count - 2];
    current_audio_right = samples[sample_count - 1];
    audio_data_ready = true;
  }
  
  return len;
}

// ========== 각도 변환 ==========
float simtoolsToAngle(int value) {
  if (value <= 511) {
    return map(value, 0, 511, config.angle_min * 100, 0) / 100.0f;
  } else {
    return map(value, 511, 1024, 0, config.angle_max * 100) / 100.0f;
  }
}

long angleToEncoderCount(float angle, long center) {
  return center + (long)(angle * counts_per_degree);
}

float encoderCountToAngle(long count, long center) {
  return (count - center) / counts_per_degree;
}

// ========== 엔코더 인터럽트 ==========
void encoder1_isr() {
  bool a = digitalRead(ENC1_A);
  bool b = digitalRead(ENC1_B);
  encoder1_count += ((a == b) ? -1 : 1) * config.enc1_direction;
}

void encoder2_isr() {
  bool a = digitalRead(ENC2_A);
  bool b = digitalRead(ENC2_B);
  encoder2_count += ((a == b) ? -1 : 1) * config.enc2_direction;
}

// ========== 모터 제어 ==========
void setMotor(uint8_t rpwm, uint8_t lpwm, int pwm) {
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  
  if (pwm > 0) {
    analogWrite(rpwm, pwm);
    analogWrite(lpwm, 0);
  } else if (pwm < 0) {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -pwm);
  } else {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
  }
}

// ========== PID 제어 ==========
int computePID(float error, float &integral, float &prev_error) {
  float p = config.kp * error;
  
  integral += error * 0.005f;
  integral = constrain(integral, -1000, 1000);
  float i = config.ki * integral;
  
  float d = config.kd * (error - prev_error) / 0.005f;
  prev_error = error;
  
  return (int)constrain(p + i + d, -MAX_PWM, MAX_PWM);
}

// ========== GUI 명령 처리 ==========
void processGuiCommand(String cmd) {
  cmd.trim();
  
  if (cmd.startsWith("SET:")) {
    String param = cmd.substring(4);
    int colonPos = param.indexOf(':');
    if (colonPos > 0) {
      String key = param.substring(0, colonPos);
      String value = param.substring(colonPos + 1);
      
      if (key == "KP") config.kp = value.toFloat();
      else if (key == "KI") config.ki = value.toFloat();
      else if (key == "KD") config.kd = value.toFloat();
      else if (key == "CPR") config.encoder_cpr = value.toInt();
      else if (key == "MOTOR_T") config.motor_teeth = value.toInt();
      else if (key == "ENC_T") config.encoder_teeth = value.toInt();
      else if (key == "ANGLE_MIN") config.angle_min = value.toFloat();
      else if (key == "ANGLE_MAX") config.angle_max = value.toFloat();
      else if (key == "AUDIO_GAIN") config.audio_gain = value.toInt();
      else if (key == "AUDIO_EN") config.audio_enabled = (value == "1");
      else if (key == "ENC1_DIR") config.enc1_direction = value.toInt();
      else if (key == "ENC2_DIR") config.enc2_direction = value.toInt();
      
      updateCalculatedValues();
      Serial.println("OK:" + key);
    }
  }
  else if (cmd == "GET:INFO") {
    Serial.println("INFO:START");
    Serial.println("CPR:" + String(config.encoder_cpr));
    Serial.println("MOTOR_T:" + String(config.motor_teeth));
    Serial.println("ENC_T:" + String(config.encoder_teeth));
    Serial.println("GEAR_RATIO:" + String(gear_ratio, 2));
    Serial.println("MOTOR_CPR:" + String(motor_cpr, 1));
    Serial.println("ANGLE_MIN:" + String(config.angle_min, 1));
    Serial.println("ANGLE_MAX:" + String(config.angle_max, 1));
    Serial.println("KP:" + String(config.kp, 2));
    Serial.println("KI:" + String(config.ki, 3));
    Serial.println("KD:" + String(config.kd, 3));
    Serial.println("AUDIO_GAIN:" + String(config.audio_gain));
    Serial.println("AUDIO_EN:" + String(config.audio_enabled ? 1 : 0));
    Serial.println("ENC1_DIR:" + String(config.enc1_direction));
    Serial.println("ENC2_DIR:" + String(config.enc2_direction));
    Serial.println("INFO:END");
  }
  else if (cmd == "GET:STATUS") {
    noInterrupts();
    long enc1 = encoder1_count;
    long enc2 = encoder2_count;
    interrupts();
    
    float angle1 = encoderCountToAngle(enc1, config.center_count1);
    float angle2 = encoderCountToAngle(enc2, config.center_count2);
    
    Serial.print("STATUS:");
    Serial.print(target_angle1, 2);
    Serial.print(",");
    Serial.print(target_angle2, 2);
    Serial.print(",");
    Serial.print(angle1, 2);
    Serial.print(",");
    Serial.print(angle2, 2);
    Serial.print(",");
    Serial.print(enc1);
    Serial.print(",");
    Serial.println(enc2);
  }
  else if (cmd == "CAL:CENTER") {
    noInterrupts();
    config.center_count1 = encoder1_count;
    config.center_count2 = encoder2_count;
    interrupts();
    target_angle1 = 0.0f;
    target_angle2 = 0.0f;
    pid1_integral = 0;
    pid2_integral = 0;
    Serial.println("CALIBRATED");
  }
  else if (cmd == "RESET") {
    noInterrupts();
    encoder1_count = config.center_count1;
    encoder2_count = config.center_count2;
    interrupts();
    target_angle1 = 0.0f;
    target_angle2 = 0.0f;
    pid1_integral = 0;
    pid2_integral = 0;
    Serial.println("RESET_OK");
  }
  else if (cmd == "SAVE") {
    saveConfig();
  }
  else if (cmd == "LOAD") {
    loadConfig();
    updateCalculatedValues();
  }
  else if (cmd == "DEFAULT") {
    setDefaultConfig();
    updateCalculatedValues();
    Serial.println("DEFAULT_OK");
  }
  else if (cmd.startsWith("TEST:")) {
    String testCmd = cmd.substring(5);
    if (testCmd == "M1+") {
      setMotor(M1_RPWM, M1_LPWM, 50);
      delay(500);
      setMotor(M1_RPWM, M1_LPWM, 0);
      Serial.println("TEST_M1_FWD_OK");
    }
    else if (testCmd == "M1-") {
      setMotor(M1_RPWM, M1_LPWM, -50);
      delay(500);
      setMotor(M1_RPWM, M1_LPWM, 0);
      Serial.println("TEST_M1_REV_OK");
    }
    else if (testCmd == "M2+") {
      setMotor(M2_RPWM, M2_LPWM, 50);
      delay(500);
      setMotor(M2_RPWM, M2_LPWM, 0);
      Serial.println("TEST_M2_FWD_OK");
    }
    else if (testCmd == "M2-") {
      setMotor(M2_RPWM, M2_LPWM, -50);
      delay(500);
      setMotor(M2_RPWM, M2_LPWM, 0);
      Serial.println("TEST_M2_REV_OK");
    }
  }
}

// ========== SimTools 파싱 ==========
void parseSimToolsData(String data) {
  int val1 = 0, val2 = 0;
  bool foundA = false, foundB = false;
  bool negative = false;
  int current_val = 0;
  
  for (size_t i = 0; i < data.length(); i++) {
    char c = data.charAt(i);
    
    if (c == 'A') {
      foundA = true;
      foundB = false;
      current_val = 0;
      negative = false;
    }
    else if (c == 'B') {
      if (foundA) {
        val1 = negative ? -current_val : current_val;
        foundB = true;
        current_val = 0;
        negative = false;
      }
    }
    else if (c == '-') {
      negative = true;
    }
    else if (c >= '0' && c <= '9') {
      current_val = current_val * 10 + (c - '0');
    }
  }
  
  if (foundB) {
    val2 = negative ? -current_val : current_val;
    target_angle1 = simtoolsToAngle(val1);
    target_angle2 = simtoolsToAngle(val2);
  }
}

// ========== 초기화 ==========
void setup() {
  // ⭐ TinyUSB 초기화 (중요!)
  if (!TinyUSBDevice.isInitialized()) {
    TinyUSBDevice.begin(0);
  }
  
  // 시리얼 초기화
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  
  Serial.println("=================================");
  Serial.println("Motion Simulator v2.1 USB Audio");
  Serial.println("=================================");
  
  // EEPROM 초기화
  EEPROM.begin(EEPROM_SIZE);
  
  // 설정 로드
  if (!loadConfig()) {
    saveConfig();
  }
  updateCalculatedValues();
  
  // 모터 핀
  pinMode(M1_RPWM, OUTPUT);
  pinMode(M1_LPWM, OUTPUT);
  pinMode(M1_REN, OUTPUT);
  pinMode(M1_LEN, OUTPUT);
  pinMode(M2_RPWM, OUTPUT);
  pinMode(M2_LPWM, OUTPUT);
  pinMode(M2_REN, OUTPUT);
  pinMode(M2_LEN, OUTPUT);
  
  digitalWrite(M1_REN, HIGH);
  digitalWrite(M1_LEN, HIGH);
  digitalWrite(M2_REN, HIGH);
  digitalWrite(M2_LEN, HIGH);
  
  // PWM 설정
  analogWriteFreq(PWM_FREQ);
  analogWriteResolution(8);
  
  // 엔코더 핀
  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC1_Z, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);
  pinMode(ENC2_Z, INPUT_PULLUP);
  
  pinMode(LED_PIN, OUTPUT);
  
  // 인터럽트
  attachInterrupt(digitalPinToInterrupt(ENC1_A), encoder1_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), encoder2_isr, CHANGE);
  
  // 초기화
  noInterrupts();
  encoder1_count = config.center_count1;
  encoder2_count = config.center_count2;
  interrupts();
  
  // ⭐ USB Audio 초기화
  Serial.println("Initializing USB Audio...");
  usb_audio.setWriteCallback(audio_write_callback);
  
  if (!usb_audio.begin(AUDIO_SAMPLE_RATE, AUDIO_CHANNELS, AUDIO_BITS)) {
    Serial.println("❌ USB Audio init failed!");
  } else {
    Serial.println("✅ USB Audio initialized");
    Serial.print("   Sample Rate: ");
    Serial.print(AUDIO_SAMPLE_RATE);
    Serial.println(" Hz");
    Serial.print("   Channels: ");
    Serial.print(AUDIO_CHANNELS);
    Serial.println(" (Stereo)");
  }
  
  // ⭐ 재열거 (Re-enumeration)
  if (TinyUSBDevice.mounted()) {
    Serial.println("Re-enumerating USB...");
    TinyUSBDevice.detach();
    delay(10);
    TinyUSBDevice.attach();
  }
  
  Serial.println("=================================");
  Serial.println("READY");
  Serial.println("Check Device Manager for:");
  Serial.println("  'TinyUSB Audio' device");
  Serial.println("=================================");
  
  digitalWrite(LED_PIN, HIGH);
  delay(200);
  digitalWrite(LED_PIN, LOW);
}

// ========== 메인 루프 ==========
void loop() {
  // ⭐ TinyUSB 폴링 (중요!)
  #ifdef TINYUSB_NEED_POLLING_TASK
  TinyUSBDevice.task();
  #endif
  
  // 시리얼 수신
  while (Serial.available()) {
    char c = Serial.read();
    serial_buffer += c;
    last_serial_time = millis();
    
    if (c == '\n') {
      String cmd = serial_buffer;
      cmd.trim();
      
      // GUI 명령 처리
      if (cmd.startsWith("SET:") || cmd.startsWith("GET:") || 
          cmd.startsWith("CAL:") || cmd.startsWith("TEST:") ||
          cmd == "RESET" || cmd == "SAVE" || 
          cmd == "LOAD" || cmd == "DEFAULT") {
        processGuiCommand(cmd);
      }
      // SimTools 데이터
      else if (cmd.indexOf('A') >= 0 && cmd.indexOf('B') >= 0) {
        parseSimToolsData(cmd);
      }
      
      serial_buffer = "";
    }
  }
  
  // 타임아웃 파싱
  if (serial_buffer.length() > 0 && (millis() - last_serial_time > 5)) {
    if (serial_buffer.indexOf('A') >= 0 && serial_buffer.indexOf('B') >= 0) {
      parseSimToolsData(serial_buffer);
    }
    serial_buffer = "";
  }
  
  // 엔코더 읽기
  noInterrupts();
  long enc1 = encoder1_count;
  long enc2 = encoder2_count;
  interrupts();
  
  // 각도 계산
  float current_angle1 = encoderCountToAngle(enc1, config.center_count1);
  float current_angle2 = encoderCountToAngle(enc2, config.center_count2);
  
  // 목표 카운트
  long target_count1 = angleToEncoderCount(target_angle1, config.center_count1);
  long target_count2 = angleToEncoderCount(target_angle2, config.center_count2);
  
  // 오차
  int16_t error1 = target_count1 - enc1;
  int16_t error2 = target_count2 - enc2;
  
  // PID
  int pwm1 = computePID(error1, pid1_integral, pid1_prev_error);
  int pwm2 = computePID(error2, pid2_integral, pid2_prev_error);
  
  // USB 오디오 믹싱
  int audio_left = 0;
  int audio_right = 0;
  
  if (config.audio_enabled && audio_data_ready) {
    // 16비트 샘플을 PWM 범위로 변환
    audio_left = map(current_audio_left, -32768, 32767, -config.audio_gain, config.audio_gain);
    audio_right = map(current_audio_right, -32768, 32767, -config.audio_gain, config.audio_gain);
  }
  
  // 모터 출력 (모션 + 스테레오 오디오)
  setMotor(M1_RPWM, M1_LPWM, pwm1 + audio_left);   // 왼쪽 채널
  setMotor(M2_RPWM, M2_LPWM, pwm2 + audio_right);  // 오른쪽 채널
  
  // GUI 업데이트 (100ms마다)
  loop_counter++;
  if (millis() - last_gui_update > 100) {
    Serial.print("STATUS:");
    Serial.print(target_angle1, 2);
    Serial.print(",");
    Serial.print(target_angle2, 2);
    Serial.print(",");
    Serial.print(current_angle1, 2);
    Serial.print(",");
    Serial.print(current_angle2, 2);
    Serial.print(",");
    Serial.print(pwm1);
    Serial.print(",");
    Serial.println(pwm2);
    last_gui_update = millis();
  }
  
  // LED (USB Audio 상태 표시)
  if (usb_audio.updateLED()) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }
  
  delayMicroseconds(5000);
}
