/*
 * Nano Board V2 - Autonomous Control Mode
 * 
 * Architecture:
 * - Fully autonomous motor cycle & temperature control
 * - Receives only: TIME_SYNC, START, STOP, ADD_TIME commands from Mega
 * - Self-manages: Motor timer, heater/fan control based on NTC
 * - Reports: Status every 1s (temperature, motor countdown, relay states)
 * 
 * Features:
 * - Independent operation (survives Mega LAN outage)
 * - No master timeout (autonomous operation)
 * - 60s motor ON / 60s OFF cycle
 * - Temperature control: 80°C target, 70°C reheat
 */

#include <SoftwareSerial.h>
#include <math.h>

// ==================== Hardware Configuration ====================
constexpr uint8_t RELAY_PINS[] = {7, 6, 5, 4, 8};  // Motor, Heater, PadHeater, Fan, UV
constexpr uint8_t RELAY_COUNT = sizeof(RELAY_PINS) / sizeof(RELAY_PINS[0]);
constexpr uint8_t NTC_PAD_HEATER_PIN = A1;  // PadHeater NTC temperature sensor
constexpr uint8_t NTC_HEATER_PIN = A0;      // Heater NTC temperature sensor

constexpr uint8_t RS485_DE_RE_PIN = 12;
constexpr uint8_t RS485_RX_PIN = 2;
constexpr uint8_t RS485_TX_PIN = 3;
constexpr uint32_t RS485_BAUD = 57600;

// ==================== Protocol Constants ====================
constexpr uint8_t RS485_SOF0 = 0xAA;
constexpr uint8_t RS485_SOF1 = 0x55;
constexpr uint16_t MASTER_TIMEOUT_MS = 10000;  // 10s safety timeout
constexpr uint16_t STATUS_INTERVAL_MS = 1000;   // Report every 1s

// ==================== Motor Control ====================
constexpr uint32_t MOTOR_CYCLE_ON_MS = 60000;   // 60s ON
constexpr uint32_t MOTOR_CYCLE_OFF_MS = 60000;  // 60s OFF
constexpr uint32_t MOTOR_MAX_RUNTIME_MS = 21600000; // 6 hours

// ==================== Temperature Control ====================
constexpr int16_t TEMP_TARGET = 80;      // 80°C target
constexpr int16_t TEMP_REHEAT = 70;      // 70°C reheat threshold
constexpr int16_t TEMP_HYSTERESIS = 2;   // ±2°C hysteresis

// ==================== NTC Configuration ====================
constexpr float NTC_R_SERIES = 10000.0;      // 직렬 고정저항 (10k)
constexpr float NTC_R_NOMINAL = 10000.0;    // NTC 저항 @ 25℃ (10k)
constexpr float NTC_T_NOMINAL_C = 25.0;     // 기준 온도 (℃)
constexpr float NTC_BETA = 3950.0;          // NTC Beta 값
constexpr float ADC_MAX = 1023.0;           // 10bit ADC

// ==================== Relay Slots ====================
enum RelaySlot : uint8_t {
  RELAY_MOTOR = 0,
  RELAY_HEATER = 1,
  RELAY_PAD_HEATER = 2,
  RELAY_FAN = 3,
  RELAY_UV = 4
};

// ==================== Command Types ====================
enum CommandType : uint8_t {
  CMD_TIME_SYNC = 0x01,    // Sync time only
  CMD_START = 0x02,        // Start motor cycle
  CMD_STOP = 0x03,         // Stop motor cycle
  CMD_ADD_TIME = 0x04,     // Add time to motor
  CMD_ALL_OFF = 0x05       // Emergency: Turn off all relays
};

// ==================== Frame Types ====================
enum Rs485FrameType : uint8_t {
  FRAME_COMMAND = 0x10,
  FRAME_STATUS = 0x81
};

// ==================== Payloads ====================
struct __attribute__((packed)) CmdTimeSync {
  uint32_t unixTimeSeconds;
};

struct __attribute__((packed)) CmdStart {
  uint32_t durationMs;
};

struct __attribute__((packed)) CmdAddTime {
  uint32_t addMs;
};

struct __attribute__((packed)) CommandPayload {
  uint8_t commandType;  // CommandType enum
  union {
    CmdTimeSync timeSync;
    CmdStart start;
    CmdAddTime addTime;
    uint8_t raw[4];  // 최대 4 bytes
  };
};  // Total: 5 bytes

struct __attribute__((packed)) StatusPayload {
  uint8_t motorRunning;       // 1 byte
  uint32_t motorRemainingMs;  // 4 bytes
  uint8_t padHeaterTemp;      // 1 byte (PadHeater temperature)
  uint8_t heaterTemp;         // 1 byte (Heater temperature)
  uint8_t relayStateMask;     // 1 byte
  uint16_t faultFlags;        // 2 bytes
  uint32_t uptimeMs;          // 4 bytes
  uint8_t padding;            // 1 byte (adjusted padding)
};                            // Total: 15 bytes

// ==================== Global State ====================
SoftwareSerial RS485(RS485_RX_PIN, RS485_TX_PIN);

// Time
static uint32_t g_unixTimeSeconds = 0;
static unsigned long g_lastTimeSyncMillis = 0;

// Motor state
static bool g_motorRunning = false;
static uint32_t g_motorRemainingMs = 0;
static unsigned long g_motorCycleStartMs = 0;
static bool g_motorCyclePhaseOn = true;  // true=ON, false=OFF
static unsigned long g_motorStartTimeMs = 0;  // Total runtime tracking

// Cooling fan extended operation (60 minutes after motor stop)
static bool g_fanCoolingMode = false;  // true = 냉각 모드 (모터 종료 후 팬만 작동)
static unsigned long g_fanCoolingStartMs = 0;  // 냉각 시작 시간
static const uint32_t FAN_COOLING_DURATION_MS = 3600000UL;  // 60분 = 60 * 60 * 1000

// Temperature
static int16_t g_padHeaterTemp = 25;  // PadHeater temperature
static int16_t g_heaterTemp = 25;     // Heater temperature
static bool g_padHeaterActive = false;
static bool g_heaterActive = false;

// Relays
static uint8_t g_relayStateMask = 0;

// Communication
static unsigned long g_lastCommandMillis = 0;
static unsigned long g_lastStatusMillis = 0;
static uint16_t g_faultFlags = 0;

// RS485 RX state machine
static uint8_t g_rxState = 0;
static uint8_t g_rxLen = 0;
static uint8_t g_rxType = 0;
static uint8_t g_rxSeq = 0;
static uint8_t g_rxPayload[64];
static uint8_t g_rxIndex = 0;
static uint8_t g_txSeq = 0;

// ==================== CRC-8 ====================
// CRC-8 polynomial: 0x07 (matching .bak version)
static uint8_t crc8(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0x00;  // Init value 0x00 (was 0xFF in wrong version)
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x80) crc = (crc << 1) ^ 0x07;  // Polynomial 0x07 (was 0x31)
      else crc = (crc << 1);
    }
  }
  return crc;
}

// Compute frame CRC from type, seq, and payload (matching .bak version)
static uint8_t computeFrameCrc(uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len) {
  uint8_t header[2] = {type, seq};  // Only type and seq, NOT length
  uint8_t crc = crc8(header, 2);
  if (len > 0 && payload != nullptr) {
    for (uint8_t i = 0; i < len; i++) {
      crc ^= payload[i];
      for (uint8_t j = 0; j < 8; j++) {
        if (crc & 0x80) crc = (crc << 1) ^ 0x07;
        else crc <<= 1;
      }
    }
  }
  return crc;
}

// ==================== RS485 Communication ====================
static void enterTransmitMode() { digitalWrite(RS485_DE_RE_PIN, HIGH); }
static void enterReceiveMode() { digitalWrite(RS485_DE_RE_PIN, LOW); }

static void sendFrame(uint8_t type, const uint8_t* payload, uint8_t payloadLen) {
  uint8_t frame[128];
  uint8_t idx = 0;

  frame[idx++] = RS485_SOF0;
  frame[idx++] = RS485_SOF1;
  frame[idx++] = payloadLen;
  frame[idx++] = type;
  frame[idx++] = g_txSeq;

  for (uint8_t i = 0; i < payloadLen; i++) {
    frame[idx++] = payload[i];
  }

  // Use computeFrameCrc (matching .bak): only type, seq, payload - NOT length
  uint8_t crc = computeFrameCrc(type, g_txSeq, payload, payloadLen);
  frame[idx++] = crc;


  enterTransmitMode();
  delayMicroseconds(250);
  RS485.write(frame, idx);
  RS485.flush();
  delayMicroseconds(250);
  enterReceiveMode();

  g_txSeq = (g_txSeq + 1) & 0xFF;
}

static void sendStatus() {
  StatusPayload payload;
  payload.motorRunning = g_motorRunning ? 1 : 0;
  payload.motorRemainingMs = g_motorRemainingMs;
  payload.padHeaterTemp = g_padHeaterTemp;
  payload.heaterTemp = g_heaterTemp;
  payload.relayStateMask = g_relayStateMask;
  payload.faultFlags = g_faultFlags;
  payload.uptimeMs = millis();
  payload.padding = 0;
  
  sendFrame(FRAME_STATUS, (const uint8_t*)&payload, sizeof(payload));
}

static void handleCommandFrame(const uint8_t* payload, uint8_t len) {
  if (len != sizeof(CommandPayload)) {
    // Ignore corrupted packets silently (RS485 noise)
    // Serial.print(F("[RS485] Invalid command length: "));
    // Serial.print(len);
    // Serial.print(F(" (expected "));
    // Serial.print(sizeof(CommandPayload));
    // Serial.println(F(")"));
    return;
  }
  
  CommandPayload cmd;
  memcpy(&cmd, payload, sizeof(cmd));
  
  g_lastCommandMillis = millis();
  g_faultFlags &= ~0x0001;  // Clear NO_MASTER fault
  
  // Process command based on type
  switch (cmd.commandType) {
    case CMD_TIME_SYNC:
      g_unixTimeSeconds = cmd.timeSync.unixTimeSeconds;
      g_lastTimeSyncMillis = millis();
      Serial.print(F("[TIME_SYNC] Unix time: "));
      Serial.println(g_unixTimeSeconds);
      break;
      
    case CMD_START:
      if (!g_motorRunning) {
        g_motorRunning = true;
        g_motorRemainingMs = cmd.start.durationMs;
        g_motorCycleStartMs = millis();
        g_motorCyclePhaseOn = true;
        g_motorStartTimeMs = millis();

        // Cancel cooling mode if new cycle starts
        if (g_fanCoolingMode) {
          g_fanCoolingMode = false;
          Serial.println(F("[FAN] Cooling mode cancelled - New cycle started"));
        }

        Serial.println(F("========================================"));
        Serial.println(F("[CMD] *** START RECEIVED ***"));
        Serial.print(F("  Duration: "));
        Serial.print(g_motorRemainingMs / 1000);
        Serial.print(F("s ("));
        Serial.print(g_motorRemainingMs / 60000);
        Serial.println(F(" min)"));
        Serial.print(F("  Cycle: "));
        Serial.print(MOTOR_CYCLE_ON_MS / 1000);
        Serial.print(F("s ON / "));
        Serial.print(MOTOR_CYCLE_OFF_MS / 1000);
        Serial.println(F("s OFF"));
        Serial.println(F("  Motor relay will start ON"));
        Serial.println(F("========================================"));
      } else {
        Serial.println(F("[CMD] START ignored - already running"));
      }
      break;
      
    case CMD_STOP:
      g_motorRunning = false;
      g_motorRemainingMs = 0;

      // Manual STOP does NOT trigger cooling mode (emergency stop)
      // Cooling mode is only for natural expiration
      if (g_fanCoolingMode) {
        g_fanCoolingMode = false;
        Serial.println(F("[FAN] Cooling mode cancelled - Manual STOP"));
      }

      Serial.println(F("========================================"));
      Serial.println(F("[CMD] *** STOP RECEIVED ***"));
      Serial.println(F("  All motor operations halted"));
      Serial.println(F("========================================"));
      break;
      
    case CMD_ADD_TIME:
      if (g_motorRunning) {
        uint32_t oldTime = g_motorRemainingMs;
        g_motorRemainingMs += cmd.addTime.addMs;
        
        // Cap at 6 hours
        if (g_motorRemainingMs > MOTOR_MAX_RUNTIME_MS) {
          g_motorRemainingMs = MOTOR_MAX_RUNTIME_MS;
        }
        
        Serial.print(F("[MOTOR] ADD_TIME: +"));
        Serial.print(cmd.addTime.addMs / 1000);
        Serial.print(F("s ("));
        Serial.print(oldTime / 1000);
        Serial.print(F("s → "));
        Serial.print(g_motorRemainingMs / 1000);
        Serial.println(F("s)"));
      }
      break;
      
    case CMD_ALL_OFF:
      // 완전 초기화: 부팅 직후 상태로 복원
      allRelaysOff();
      g_motorRunning = false;
      g_motorRemainingMs = 0;
      g_motorCyclePhaseOn = true;      // 다음 START 시 ON 단계부터
      g_motorCycleStartMs = 0;         // 사이클 타이머 리셋
      g_motorStartTimeMs = 0;          // 누적 시간 리셋
      g_padHeaterActive = false;
      g_heaterActive = false;
      g_relayStateMask = 0;            // 릴레이 마스크 완전 클리어

      // Cancel cooling mode on emergency ALL_OFF
      if (g_fanCoolingMode) {
        g_fanCoolingMode = false;
        Serial.println(F("[FAN] Cooling mode cancelled - ALL_OFF"));
      }

      Serial.println(F("[CMD] *** ALL RELAYS OFF + FULL RESET ***"));
      break;
      
    default:
      Serial.print(F("[CMD] Unknown command type: 0x"));
      Serial.println(cmd.commandType, HEX);
      return;
  }
  
  // Send ACK immediately
  sendStatus();
}


static void pollRS485() {
  while (RS485.available()) {
    uint8_t b = RS485.read();

    // Debug: Print received byte in state 0 (looking for SOF) - DISABLED
    // if (g_rxState == 0 && (millis() % 5000 < 100)) {
    //   Serial.print(F("[RS485_RX] 0x"));
    //   if (b < 0x10) Serial.print('0');
    //   Serial.print(b, HEX);
    //   Serial.print(' ');
    //   if (b == RS485_SOF0) Serial.println(F("(SOF0!)"));
    //   else Serial.println();
    // }

    switch (g_rxState) {
      case 0:  // Wait for SOF0
        if (b == RS485_SOF0) g_rxState = 1;
        break;
        
      case 1:  // Wait for SOF1
        if (b == RS485_SOF1) g_rxState = 2;
        else g_rxState = 0;
        break;
        
      case 2:  // Length
        g_rxLen = b;
        g_rxState = 3;
        break;
        
      case 3:  // Type
        g_rxType = b;
        g_rxState = 4;
        break;
        
      case 4:  // Sequence
        g_rxSeq = b;
        g_rxState = 5;
        g_rxIndex = 0;
        break;
        
      case 5:  // Payload
        if (g_rxIndex < g_rxLen && g_rxIndex < sizeof(g_rxPayload)) {
          g_rxPayload[g_rxIndex++] = b;
        }
        if (g_rxIndex >= g_rxLen) {
          g_rxState = 6;
        }
        break;
        
      case 6:  // CRC
        {
          // Use computeFrameCrc (matching .bak): only type, seq, payload - NOT length
          uint8_t expectedCrc = computeFrameCrc(g_rxType, g_rxSeq, g_rxPayload, g_rxLen);

          if (b == expectedCrc) {
            Serial.print(F("[RS485] RX OK: Type=0x"));
            Serial.print(g_rxType, HEX);
            Serial.print(F(" Len="));
            Serial.print(g_rxLen);
            Serial.print(F(" Seq="));
            Serial.println(g_rxSeq);

            if (g_rxType == FRAME_COMMAND) {
              handleCommandFrame(g_rxPayload, g_rxLen);
            }
          } else {
            Serial.print(F("[RS485] CRC error! Expected:0x"));
            if (expectedCrc < 0x10) Serial.print('0');
            Serial.print(expectedCrc, HEX);
            Serial.print(F(" Got:0x"));
            if (b < 0x10) Serial.print('0');
            Serial.println(b, HEX);
            g_faultFlags |= 0x0008;  // CRC error
          }
        }
        g_rxState = 0;
        break;
    }
  }
}

// ==================== Relay Control ====================
static void setRelay(uint8_t slot, bool state) {
  if (slot >= RELAY_COUNT) return;
  digitalWrite(RELAY_PINS[slot], state ? HIGH : LOW);  // Active HIGH (matching .bak)

  if (state) g_relayStateMask |= (1 << slot);
  else g_relayStateMask &= ~(1 << slot);
}

static void allRelaysOff() {
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    setRelay(i, false);
  }
  g_relayStateMask = 0;
}

// ==================== Temperature Control ====================
// NTC 온도 계산 함수 (Steinhart-Hart + Linear calibration)
// 회로: VCC --[R_SERIES]-- A핀 --[NTC]-- GND
// 실측 보정: A0 (ADC 441→31°C 실측, 목표 80°C), A1 (ADC 468→29°C 실측, 목표 80°C)
static float readNTCTemperatureC(uint8_t analogPin) {
  // ADC 평균화 (16 samples) - 노이즈 감소
  uint32_t adcSum = 0;
  constexpr uint8_t ADC_SAMPLES = 16;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
    adcSum += analogRead(analogPin);
    delayMicroseconds(100);  // 샘플 간 간격
  }
  int adc = adcSum / ADC_SAMPLES;
  
  if (adc <= 0 || adc >= (int)ADC_MAX) {
    return -999.0;  // Invalid reading
  }

  // A핀 전압 기준으로 NTC 저항 계산
  // R_ntc = R_series * (ADC / (ADC_MAX - ADC))
  float adcF = (float)adc;
  float r_ntc = NTC_R_SERIES * (adcF / (ADC_MAX - adcF));

  // Beta 공식 기반 Steinhart-Hart 단순화
  float steinhart;
  steinhart = r_ntc / NTC_R_NOMINAL;   // R/R0
  steinhart = log(steinhart);          // ln(R/R0)
  steinhart /= NTC_BETA;               // 1/B * ln(R/R0)
  steinhart += 1.0 / (NTC_T_NOMINAL_C + 273.15); // + 1/T0(K)
  steinhart = 1.0 / steinhart;         // 다시 뒤집기 → K
  steinhart -= 273.15;                 // K → ℃

  // 실측값 기반 선형 보정
  float calibratedTemp;
  if (analogPin == NTC_HEATER_PIN) {
    // A0 (Heater): ADC 430→80°C, ADC 150→30°C
    // 선형 매핑: temp = 30 + (adc - 150) * (80 - 30) / (430 - 150)
    calibratedTemp = 30.0 + (adc - 150) * (80.0 - 30.0) / (430.0 - 150.0);
  } else {
    // A1 (PadHeater): ADC 480→80°C, ADC 350→30°C
    // 선형 매핑: temp = 30 + (adc - 350) * (80 - 30) / (480 - 350)
    calibratedTemp = 30.0 + (adc - 350) * (80.0 - 30.0) / (480.0 - 350.0);
  }
  
  return calibratedTemp;
}

static void readTemperature() {
  // Read PadHeater temperature from A1
  float tempPad = readNTCTemperatureC(NTC_PAD_HEATER_PIN);
  if (tempPad > -100.0) {  // Valid reading
    g_padHeaterTemp = (int16_t)(tempPad + 0.5);  // Round to nearest integer
  }
  
  // Read Heater temperature from A0
  float tempHeater = readNTCTemperatureC(NTC_HEATER_PIN);
  if (tempHeater > -100.0) {  // Valid reading
    g_heaterTemp = (int16_t)(tempHeater + 0.5);  // Round to nearest integer
  }
  
  // Debug output every 5 seconds
  static unsigned long lastTempDebug = 0;
  unsigned long now = millis();
  if (now - lastTempDebug >= 5000) {
    int rawPadHeater = analogRead(NTC_PAD_HEATER_PIN);
    int rawHeater = analogRead(NTC_HEATER_PIN);
    
    Serial.print(F("[TEMP] Raw ADC - PadHeater(A1):"));
    Serial.print(rawPadHeater);
    Serial.print(F(" = "));
    if (tempPad > -100.0) {
      Serial.print(g_padHeaterTemp);
      Serial.print(F("°C"));
    } else {
      Serial.print(F("ERR"));
    }
    
    Serial.print(F(", Heater(A0):"));
    Serial.print(rawHeater);
    Serial.print(F(" = "));
    if (tempHeater > -100.0) {
      Serial.print(g_heaterTemp);
      Serial.print(F("°C"));
    } else {
      Serial.print(F("ERR"));
    }
    Serial.println();
    
    lastTempDebug = now;
  }
}

static void updateHeaterControl() {
  // 제어 주기 제한 (1초마다 실행)
  static unsigned long lastControlTime = 0;
  unsigned long now = millis();
  if (now - lastControlTime < 1000) {
    return;  // 아직 1초 안 지남
  }
  lastControlTime = now;
  
  // 온도 읽기 (평균화된 값)
  readTemperature();
  
  if (!g_motorRunning) {
    // Motor not running - turn off both heaters
    if (g_padHeaterActive) {
      setRelay(RELAY_PAD_HEATER, false);
      g_padHeaterActive = false;
      Serial.println(F("[TEMP] PadHeater OFF (motor stopped)"));
    }
    if (g_heaterActive) {
      setRelay(RELAY_HEATER, false);
      g_heaterActive = false;
      Serial.println(F("[TEMP] Heater OFF (motor stopped)"));
    }
    return;
  }
  
  // Motor running - independent temperature-based control with hysteresis
  
  // PadHeater control with proper hysteresis
  if (g_padHeaterActive) {
    // 현재 켜진 상태 -> TEMP_TARGET (80°C) 이상이면 끄기
    if (g_padHeaterTemp >= TEMP_TARGET) {
      setRelay(RELAY_PAD_HEATER, false);
      g_padHeaterActive = false;
      Serial.print(F("[TEMP] PadHeater OFF ("));
      Serial.print(g_padHeaterTemp);
      Serial.print(F("°C >= "));
      Serial.print(TEMP_TARGET);
      Serial.println(F("°C)"));
    }
  } else {
    // 현재 꺼진 상태 -> TEMP_REHEAT (70°C) 미만이면 켜기
    if (g_padHeaterTemp < TEMP_REHEAT) {
      setRelay(RELAY_PAD_HEATER, true);
      g_padHeaterActive = true;
      Serial.print(F("[TEMP] PadHeater ON ("));
      Serial.print(g_padHeaterTemp);
      Serial.print(F("°C < "));
      Serial.print(TEMP_REHEAT);
      Serial.println(F("°C)"));
    }
  }
  
  // Heater control with proper hysteresis
  if (g_heaterActive) {
    // 현재 켜진 상태 -> TEMP_TARGET (80°C) 이상이면 끄기
    if (g_heaterTemp >= TEMP_TARGET) {
      setRelay(RELAY_HEATER, false);
      g_heaterActive = false;
      Serial.print(F("[TEMP] Heater OFF ("));
      Serial.print(g_heaterTemp);
      Serial.print(F("°C >= "));
      Serial.print(TEMP_TARGET);
      Serial.println(F("°C)"));
    }
  } else {
    // 현재 꺼진 상태 -> TEMP_REHEAT (70°C) 미만이면 켜기
    if (g_heaterTemp < TEMP_REHEAT) {
      setRelay(RELAY_HEATER, true);
      g_heaterActive = true;
      Serial.print(F("[TEMP] Heater ON ("));
      Serial.print(g_heaterTemp);
      Serial.print(F("°C < "));
      Serial.print(TEMP_REHEAT);
      Serial.println(F("°C)"));
    }
  }
  
  // Debug: Show heater state every control cycle
  static unsigned long lastHeaterDebug = 0;
  if (now - lastHeaterDebug >= 5000) {
    Serial.print(F("[HEATER_STATE] PadHeater:"));
    Serial.print(g_padHeaterActive ? "ON" : "OFF");
    Serial.print(F("("));
    Serial.print(g_padHeaterTemp);
    Serial.print(F("°C) | Heater:"));
    Serial.print(g_heaterActive ? "ON" : "OFF");
    Serial.print(F("("));
    Serial.print(g_heaterTemp);
    Serial.println(F("°C)"));
    lastHeaterDebug = now;
  }
  
  // Hysteresis: between TEMP_REHEAT and TEMP_TARGET, maintain current state
}

// ==================== Motor Cycle Management ====================
// ==================== Motor Cycle Management ====================
static void updateMotorCycle() {
  if (!g_motorRunning) {
    // Ensure motor relay is off
    if (g_relayStateMask & (1 << RELAY_MOTOR)) {
      setRelay(RELAY_MOTOR, false);
    }
    return;
  }
  
  unsigned long now = millis();
  unsigned long elapsed = now - g_motorCycleStartMs;
  
  // Check for cycle phase transition
  if (g_motorCyclePhaseOn) {
    // Currently ON phase
    uint32_t remainingInPhase = MOTOR_CYCLE_ON_MS - elapsed;
    
    if (elapsed >= MOTOR_CYCLE_ON_MS) {
      // Switch to OFF phase
      g_motorCyclePhaseOn = false;
      g_motorCycleStartMs = now;
      setRelay(RELAY_MOTOR, false);
      Serial.print(F("[CYCLE] ON->OFF | Total remain: "));
      Serial.print(g_motorRemainingMs / 1000);
      Serial.println(F("s"));
    } else {
      // Stay ON
      setRelay(RELAY_MOTOR, true);
      
      // Debug every 10 seconds
      static unsigned long lastDebug = 0;
      if (now - lastDebug >= 10000) {
        Serial.print(F("[CYCLE] ON | Phase: "));
        Serial.print(remainingInPhase / 1000);
        Serial.print(F("s | Total: "));
        Serial.print(g_motorRemainingMs / 1000);
        Serial.print(F("s | Relay:"));
        Serial.println((g_relayStateMask & (1 << RELAY_MOTOR)) ? "ON" : "OFF");
        lastDebug = now;
      }
    }
  } else {
    // Currently OFF phase
    uint32_t remainingInPhase = MOTOR_CYCLE_OFF_MS - elapsed;
    
    if (elapsed >= MOTOR_CYCLE_OFF_MS) {
      // Switch to ON phase
      g_motorCyclePhaseOn = true;
      g_motorCycleStartMs = now;
      setRelay(RELAY_MOTOR, true);
      Serial.print(F("[CYCLE] OFF->ON | Total remain: "));
      Serial.print(g_motorRemainingMs / 1000);
      Serial.println(F("s"));
    } else {
      // Stay OFF
      setRelay(RELAY_MOTOR, false);
      
      // Debug every 10 seconds
      static unsigned long lastDebugOff = 0;
      if (now - lastDebugOff >= 10000) {
        Serial.print(F("[CYCLE] OFF | Phase: "));
        Serial.print(remainingInPhase / 1000);
        Serial.print(F("s | Total: "));
        Serial.print(g_motorRemainingMs / 1000);
        Serial.print(F("s | Relay:"));
        Serial.println((g_relayStateMask & (1 << RELAY_MOTOR)) ? "ON" : "OFF");
        lastDebugOff = now;
      }
    }
  }
  
  // Update remaining time
  uint32_t totalElapsed = now - g_motorStartTimeMs;
  if (totalElapsed < g_motorRemainingMs) {
    // Decrement remaining time
    uint32_t lastRemaining = g_motorRemainingMs;
    unsigned long deltaMs = now - g_motorStartTimeMs;
    
    if (deltaMs >= lastRemaining) {
      g_motorRemainingMs = 0;
    } else {
      g_motorRemainingMs = lastRemaining - deltaMs;
    }
    
    // Reset start time to now for next iteration
    g_motorStartTimeMs = now;
  } else {
    g_motorRemainingMs = 0;
  }
  
  // Check if time expired
  if (g_motorRemainingMs == 0) {
    g_motorRunning = false;
    setRelay(RELAY_MOTOR, false);

    // Start cooling mode: Fan continues for 60 minutes
    g_fanCoolingMode = true;
    g_fanCoolingStartMs = millis();

    Serial.println(F("[MOTOR] *** TIME EXPIRED - STOP ***"));
    Serial.println(F("[FAN] Cooling mode started - Fan will run for 60 minutes"));
  }
}

// ==================== Fan & UV Control ====================
static void updateFanUv() {
  if (g_motorRunning) {
    // Normal operation: Fan and UV both ON
    setRelay(RELAY_FAN, true);
    setRelay(RELAY_UV, true);
  } else {
    // Motor stopped - check cooling mode
    if (g_fanCoolingMode) {
      // Cooling mode: Fan ON for 60 minutes, UV OFF
      unsigned long coolingElapsed = millis() - g_fanCoolingStartMs;

      if (coolingElapsed < FAN_COOLING_DURATION_MS) {
        // Still within 60 minute cooling period
        setRelay(RELAY_FAN, true);
        setRelay(RELAY_UV, false);

        // Debug output every 60 seconds
        static unsigned long lastCoolingDebug = 0;
        if (millis() - lastCoolingDebug >= 60000) {
          uint32_t remainingMin = (FAN_COOLING_DURATION_MS - coolingElapsed) / 60000;
          Serial.print(F("[FAN] Cooling mode - "));
          Serial.print(remainingMin);
          Serial.println(F(" minutes remaining"));
          lastCoolingDebug = millis();
        }
      } else {
        // Cooling period expired - turn off fan
        g_fanCoolingMode = false;
        setRelay(RELAY_FAN, false);
        setRelay(RELAY_UV, false);
        Serial.println(F("[FAN] Cooling mode ended - Fan OFF"));
      }
    } else {
      // No cooling mode - both OFF
      setRelay(RELAY_FAN, false);
      setRelay(RELAY_UV, false);
    }
  }
}

// ==================== Master Timeout Safety ====================
static void checkMasterTimeout() {
  // DISABLED: V2 autonomous mode does not require master timeout
  // Nano operates independently after receiving START command
  // Only TIME_SYNC is needed for time updates, not continuous commands
  
  // Optional: Clear NO_MASTER fault if we ever received a command
  if (g_lastCommandMillis > 0 && (g_faultFlags & 0x0001)) {
    g_faultFlags &= ~0x0001;  // Clear NO_MASTER fault
  }
}

// ==================== Serial Commands (Testing) ====================
static void processSerialCommands() {
  if (!Serial.available()) return;
  
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  
  if (cmd.startsWith("tp")) {
    // Set test PadHeater temperature: tp70, tp80
    int temp = cmd.substring(2).toInt();
    if (temp > 0 && temp <= 255) {
      g_padHeaterTemp = temp;
      Serial.print(F("[TEST] PadHeater temperature set to "));
      Serial.print(g_padHeaterTemp);
      Serial.println(F("°C"));
    }
  } else if (cmd.startsWith("th")) {
    // Set test Heater temperature: th70, th80
    int temp = cmd.substring(2).toInt();
    if (temp > 0 && temp <= 255) {
      g_heaterTemp = temp;
      Serial.print(F("[TEST] Heater temperature set to "));
      Serial.print(g_heaterTemp);
      Serial.println(F("°C"));
    }
  } else if (cmd == "r") {
    // Report current temperatures
    Serial.print(F("[TEMP] PadHeater: "));
    Serial.print(g_padHeaterTemp);
    Serial.print(F("°C, Heater: "));
    Serial.print(g_heaterTemp);
    Serial.println(F("°C"));
  } else if (cmd == "s") {
    // Status report
    Serial.println(F("=== Nano Status ==="));
    Serial.print(F("Motor: "));
    Serial.println(g_motorRunning ? "RUNNING" : "STOPPED");
    Serial.print(F("Remaining: "));
    Serial.print(g_motorRemainingMs / 1000);
    Serial.println(F("s"));
    Serial.print(F("PadHeater Temp: "));
    Serial.print(g_padHeaterTemp);
    Serial.print(F("°C ("));
    Serial.print(g_padHeaterActive ? "ON" : "OFF");
    Serial.println(F(")"));
    Serial.print(F("Heater Temp: "));
    Serial.print(g_heaterTemp);
    Serial.print(F("°C ("));
    Serial.print(g_heaterActive ? "ON" : "OFF");
    Serial.println(F(")"));
    Serial.print(F("Relays: 0b"));
    Serial.println(g_relayStateMask, BIN);
    Serial.print(F("Faults: 0x"));
    Serial.println(g_faultFlags, HEX);
  } else if (cmd.startsWith("m")) {
    // Motor relay control: m0 (OFF), m1 (ON)
    int state = cmd.substring(1).toInt();
    setRelay(RELAY_MOTOR, state != 0);
    Serial.print(F("[RELAY] Motor -> "));
    Serial.println(state ? "ON" : "OFF");
  } else if (cmd.startsWith("h")) {
    // Heater relay control: h0 (OFF), h1 (ON)
    int state = cmd.substring(1).toInt();
    setRelay(RELAY_HEATER, state != 0);
    Serial.print(F("[RELAY] Heater -> "));
    Serial.println(state ? "ON" : "OFF");
  } else if (cmd.startsWith("p")) {
    // PadHeater relay control: p0 (OFF), p1 (ON)
    int state = cmd.substring(1).toInt();
    setRelay(RELAY_PAD_HEATER, state != 0);
    Serial.print(F("[RELAY] PadHeater -> "));
    Serial.println(state ? "ON" : "OFF");
  } else if (cmd.startsWith("f")) {
    // Fan relay control: f0 (OFF), f1 (ON)
    int state = cmd.substring(1).toInt();
    setRelay(RELAY_FAN, state != 0);
    Serial.print(F("[RELAY] Fan -> "));
    Serial.println(state ? "ON" : "OFF");
  } else if (cmd.startsWith("u")) {
    // UV relay control: u0 (OFF), u1 (ON)
    int state = cmd.substring(1).toInt();
    setRelay(RELAY_UV, state != 0);
    Serial.print(F("[RELAY] UV -> "));
    Serial.println(state ? "ON" : "OFF");
  } else if (cmd == "a0") {
    // All relays OFF
    allRelaysOff();
    Serial.println(F("[RELAY] All -> OFF"));
  } else if (cmd == "a1") {
    // All relays ON
    for (uint8_t i = 0; i < RELAY_COUNT; i++) {
      setRelay(i, true);
    }
    Serial.println(F("[RELAY] All -> ON"));
  } else if (cmd == "help") {
    // Print command list
    Serial.println(F("\n=== Serial Commands ==="));
    Serial.println(F("Relay Control:"));
    Serial.println(F("  m0/m1   - Motor OFF/ON"));
    Serial.println(F("  h0/h1   - Heater OFF/ON"));
    Serial.println(F("  p0/p1   - PadHeater OFF/ON"));
    Serial.println(F("  f0/f1   - Fan OFF/ON"));
    Serial.println(F("  u0/u1   - UV OFF/ON"));
    Serial.println(F("  a0/a1   - All relays OFF/ON"));
    Serial.println(F("Temperature Test:"));
    Serial.println(F("  tp<val> - Set PadHeater temp (tp70)"));
    Serial.println(F("  th<val> - Set Heater temp (th80)"));
    Serial.println(F("Info:"));
    Serial.println(F("  r       - Read temperatures"));
    Serial.println(F("  s       - Status report"));
    Serial.println(F("  help    - This help"));
    Serial.println();
  }
}

// ==================== Setup ====================
void setup() {
  Serial.begin(115200);
  Serial.println(F("\n=== Nano Board V2 - Autonomous Mode ==="));
  
  // Initialize relays - ALL OFF (set LOW before pinMode to prevent glitch)
  for (uint8_t i = 0; i < RELAY_COUNT; i++) {
    digitalWrite(RELAY_PINS[i], LOW);   // Set LOW first (OFF for active HIGH)
    pinMode(RELAY_PINS[i], OUTPUT);     // Then set as output
  }
  g_relayStateMask = 0x00;  // Clear relay state mask
  
  // Initialize RS485
  pinMode(RS485_DE_RE_PIN, OUTPUT);
  enterReceiveMode();
  RS485.begin(RS485_BAUD);
  
  // Initialize NTC pins
  pinMode(NTC_PAD_HEATER_PIN, INPUT);
  pinMode(NTC_HEATER_PIN, INPUT);
  
  // Initialize state
  g_motorRunning = false;
  g_motorRemainingMs = 0;
  g_padHeaterActive = false;
  g_heaterActive = false;
  g_fanCoolingMode = false;
  g_fanCoolingStartMs = 0;
  
  // V2 autonomous mode - no master timeout required
  g_lastCommandMillis = 0;  // Will be set when first command received
  g_faultFlags = 0x0000;  // Start with no faults
  
  Serial.println(F("Setup complete - Waiting for master commands"));
  Serial.println(F("All relays initialized to OFF state"));
}

// ==================== Loop ====================
void loop() {
  pollRS485();
  
  // Periodic status report (every 1s)
  unsigned long now = millis();
  if (now - g_lastStatusMillis >= STATUS_INTERVAL_MS) {
    // Print current temperatures to Serial
    Serial.print(F("[TEMP] PadHeater: "));
    Serial.print(g_padHeaterTemp);
    Serial.print(F("°C, Heater: "));
    Serial.print(g_heaterTemp);
    Serial.println(F("°C"));
    
    sendStatus();
    g_lastStatusMillis = now;
  }
  
  // Check master timeout
  checkMasterTimeout();
  
  // Update controls (updateHeaterControl now reads temperature internally)
  updateMotorCycle();
  updateHeaterControl();  // Reads temperature every 1s with averaging
  updateFanUv();
  
  // Serial commands for testing
  processSerialCommands();
  
  delay(10);
}
