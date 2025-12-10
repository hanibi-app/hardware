#include <Arduino.h>
#include <ctype.h>
#include <string.h>
#include "config.h"
#include "NetworkDiagnosis.h"
#include <HX711.h>
#include <Servo.h>
#include <Wire.h>
#include <EEPROM.h>

// Nano V2: 전방 선언 (RelaySlot, RelayIntentReason 삭제됨)
struct MegaCommandPayload;
struct NanoStatusPayload;

#define LOADCELL_DOUT_PIN  8   
#define LOADCELL_SCK_PIN   9   

#define SGP40_I2C_ADDRESS  0x59  
#define SHT20_I2C_ADDRESS  0x40  // SHT20 temperature & humidity sensor

#define BUZZER_PIN             A10  // Buzzer for system notifications

#define LID_SERVO_PIN          45
#define LID_SERVO_OPEN_ANGLE   90
#define LID_SERVO_CLOSED_ANGLE 0

#define SERVO_STEP_DEG        1
#define SERVO_STEP_DELAY_MS   20       // Faster movement for increased torque (25 → 20)
#define SERVO_HOLD_TIME_MS    400

#define SERVO_PULSE_MIN_US    600     // Standard range for maximum torque
#define SERVO_PULSE_MAX_US    2400     // Standard range for maximum torque 

#define LOADCELL_AVERAGE_READS  10
#define LOADCELL_CALIB_FACTOR   -7050.0f
#define LOADCELL_NOISE_THRESHOLD_G  2.0f   // Ignore weight changes < 20g (noise filter)

// EEPROM addresses for container offset
#define EEPROM_ADDR_MAGIC      0    // 2 bytes: magic number (0xAB12)
#define EEPROM_ADDR_CONTAINER  2    // 4 bytes: long container offset
#define EEPROM_MAGIC_NUMBER    0xAB12  // Magic number to verify EEPROM validity

#define NEXTION_PORT   Serial2
#define PC_PORT        Serial
#define NEXTION_BAUD   9600

#define READ_TIMEOUT_MS   80
#define MAX_COMPONENTS    16
#define MAX_NAME_LEN      20
#define MAX_EXPR_LEN      32
#define MAX_STRBUF_LEN    96
#define GETQ_SIZE         6
#define TIMER_MAX         8

#define NEX_RET_TOUCH     0x65
#define NEX_RET_PAGE      0x66
#define NEX_RET_STRING    0x70
#define NEX_RET_NUMBER    0x71

enum TouchEvent : uint8_t { EVT_RELEASE = 0x00, EVT_PRESS = 0x01 };

typedef void (*PressCb)();
typedef void (*ReleaseCb)();
typedef void (*StateCb)(int32_t val);
typedef void (*PageCb)(uint8_t newPage);
typedef void (*NumberCbCtx)(const char* expr, long v, void* ctx);
typedef void (*StringCbCtx)(const char* expr, const char* s, void* ctx);
typedef void (*TimerCb)();

struct NexComponent {
  uint8_t id;
  uint8_t page;
  char    name[MAX_NAME_LEN];
  PressCb onPress;
  ReleaseCb onRelease;
  StateCb onState;
  bool    used;
};
static NexComponent g_components[MAX_COMPONENTS];
static volatile uint8_t g_currentPage = 0xFF;
static PageCb g_onPageChanged = NULL;

struct GetItem {
  bool        wantNumber;
  bool        wantString;
  NumberCbCtx numCb;
  StringCbCtx strCb;
  char        expr[MAX_EXPR_LEN];
  void*       ctx;
};
static GetItem g_getQ[GETQ_SIZE];
static uint8_t g_qHead=0, g_qTail=0, g_qCount=0;
static bool    g_qActive=false;
static GetItem g_activeItem;

struct TimerItem { 
  bool used; 
  bool enabled; 
  bool repeat; 
  uint32_t intervalMs; 
  uint32_t nextDue; 
  TimerCb cb; 
};
static TimerItem g_timers[TIMER_MAX];
static int g_timerPeriodicJson = -1;  
static int g_timerSlowUi = -1;
static int g_timerBackendHeartbeat = -1;
static int g_timerPage1Update = -1;  // Page 1 센서 표시 갱신 (2초)
static bool g_uiHoldActive = false;
static uint16_t g_uiHoldPendingMask = 0;

static const char* BACKEND_API_HOST = nullptr;                     // Use IP instead of hostname for ENC28J60
// BACKEND_API_PORT defined in config.h
static const char* BACKEND_API_BASE_PATH = "/api/v1";
static const IPAddress BACKEND_API_FALLBACK_IP(BACKEND_API_IP);
static const unsigned long BACKEND_API_RESPONSE_TIMEOUT_MS = 7000UL;
static const size_t BACKEND_API_BODY_PREVIEW = 512;
static const uint32_t BACKEND_HEARTBEAT_INTERVAL_DEFAULT_MS = 60000UL;
static const uint32_t BACKEND_HEARTBEAT_INTERVAL_MIN_MS = 5000UL;
static const uint32_t BACKEND_HEARTBEAT_INTERVAL_MAX_MS = 300000UL;
static uint32_t g_backendHeartbeatIntervalMs = BACKEND_HEARTBEAT_INTERVAL_DEFAULT_MS;

// Device ID defined in config.h

static uint32_t g_backendHeartbeatOk = 0;
static uint32_t g_backendHeartbeatFail = 0;
static unsigned long g_backendLastHeartbeatMs = 0;

static const uint32_t TIME_SYNC_INTERVAL_MS = 600000UL; 
static const unsigned long RTC_QUERY_TIMEOUT_MS = 200UL;
static int g_timerTimeSync = -1;
static bool g_timeInitialized = false;
static uint32_t g_lastKnownEpoch = 0;
static unsigned long g_lastKnownEpochMillis = 0;

enum UiRefreshBits : uint16_t {
  UI_REFRESH_NETWORK      = 0x0001,
  UI_REFRESH_TIME         = 0x0002,
  UI_REFRESH_SENSOR       = 0x0004,
  UI_REFRESH_MOTOR        = 0x0008,
  UI_REFRESH_LOAD         = 0x0010,
  UI_REFRESH_SENSOR_PERIOD= 0x0020
};

static void uiHoldTouch();
static bool uiHoldIsActive();
static void uiHoldRelease();
static void uiHoldRequestRefresh(uint16_t bits);
static void uiHoldRunPending(uint16_t mask);
static bool uiHoldShouldDefer(uint16_t mask);

enum ProcessState {
  STATE_IDLE = 0,       
  STATE_INPUT,          
  STATE_MEASURING,      
  STATE_MIXING          
};

enum MotorState {
  MOTOR_STOPPED = 0,
  MOTOR_RUNNING
};

struct RTCTime {
  uint8_t year, month, day;
  uint8_t hour, minute, second;
};

struct DateTimeParts {
  uint16_t year;
  uint8_t month;
  uint8_t day;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
};

static DiagnosisResult g_lastDiagResult = DIAG_CRITICAL_FAIL;
static bool g_offlineMode = false;  // Offline mode flag (true = no more network attempts)
static bool g_bootPhaseComplete = false;  // Boot phase complete flag (true = no auto-retry, only manual b5)

static ProcessState g_processState = STATE_IDLE;
static uint32_t g_sensorPeriodSec = 60;  
static int g_timerSensorData = -1;  

static float g_previousWeight = 0.0f;
static float g_currentWeight = 0.0f;
static float g_loadCellZero = 0.0f;
static float g_stableWeight = 0.0f;       // Stabilized weight (filters <20g noise)
static float g_testWeight = 0.0f;         // Direct scaled weight (no noise filter, for testing)
static float g_totalWeight = 0.0f;        // Total weight including container (no filter, for Page 1 t12)
static float g_lastRawWeight = 0.0f;      // Last measured raw weight
static float g_cycleStartWeight = 0.0f;   // Weight when motor cycle starts (for moisture loss detection)
static long g_containerOffset = 0;        // Container tare offset (RAW HX711 value)
static uint16_t g_lastVocReading = 0;     // Last VOC sensor reading (RAW)
static uint16_t g_lastVocScaled = 0;      // Last VOC sensor reading (보정값 0-1000)
static bool g_sht20Available = false;     // SHT20 sensor availability
static float g_lastTemperature = 25.0f;   // Last SHT20 temperature reading
static float g_lastHumidity = 50.0f;      // Last SHT20 humidity reading
static uint32_t g_foodCount = 0;          
static uint32_t g_captureEvent = 0;       

static MotorState g_motorState = MOTOR_STOPPED;
static uint32_t g_motorRemainingMs = 0;   
static uint32_t g_motorDurationMs = 0;    
static unsigned long g_motorStartTime = 0; 
static uint32_t g_motorSavedMs = 0;       
// Nano V2: 아래 변수들 삭제 (Nano가 자체 관리)
// static bool g_motorRelayActive = false;
// static bool g_motorCycleOnPhase = false;
// static unsigned long g_motorCyclePhaseStart = 0;
static const uint32_t MOTOR_CYCLE_ON_MS = 60000UL;   // Nano V2에서 사용
static const uint32_t MOTOR_CYCLE_OFF_MS = 60000UL;  // Nano V2에서 사용
static const uint32_t MOTOR_MAX_DURATION_MS = 21600000UL;  // 6시간 = 6 * 60 * 60 * 1000
// static bool g_lastNanoMotorRelayState = false;  // 제거됨

// Temperature control (Nano V2가 자체 제어하므로 여기서는 표시용만)
static const uint8_t TEMP_TARGET = 80;     // 80도 목표 온도 (Nano V2 기준)
static const uint8_t TEMP_LOWER = 70;      // 70도 이하 시 재가열 (Nano V2 기준)
static uint8_t g_currentTemp = 80;         // Nano에서 수신한 NTC 온도 (표시용)
// Nano V2: 아래 변수들 삭제 (Nano가 자체 제어)
// static bool g_heatersActive = false;
// static bool g_fanActive = false;
// static bool g_uvActive = false;

static Servo g_lidServo;
static bool g_lidServoAttached = false;
static bool g_lidIsOpen = false;
static int g_lidServoAngle = -1;

static unsigned long g_measuringStartTime = 0;
static const uint32_t MEASURING_TIMEOUT_MS = 300000UL; 

static bool g_testMode = false;           
static uint32_t g_testMeasureCount = 0;   

static HX711 g_loadcell;
static uint32_t motor_getRemainingMs();

// Low-weight scaling function (calibration correction)
// LoadCell reads LOW, need to scale UP to actual weight
// Updated: 2025-01-27 with 7-point calibration data
static float scaleWeight(float loadcellGrams) {
  if (loadcellGrams <= 0) return 0.0f;

  // Unified scaling: 3.85x correction for all weights
  // Test data shows consistent ~3.85x ratio across all ranges
  return loadcellGrams * 3.85f;
}

static RTCTime g_rtcTime = {25, 1, 1, 0, 0, 0};

static inline void nexTerminator() { 
  NEXTION_PORT.write(0xFF); 
  NEXTION_PORT.write(0xFF); 
  NEXTION_PORT.write(0xFF); 
}

static inline void nexSendCmd(const char* cmd) { 
  NEXTION_PORT.print(cmd);
  nexTerminator();
  
  // PC_PORT.print("[Nextion] CMD: ");
  // PC_PORT.println(cmd);
}

static inline void nexSetText(const char* obj, const char* text) {
  NEXTION_PORT.print(obj);
  NEXTION_PORT.print(".txt=\"");
  NEXTION_PORT.print(text);
  NEXTION_PORT.print('"');
  nexTerminator();

  // PC_PORT.print("[Nextion] ");
  // PC_PORT.print(obj);
  // PC_PORT.print(".txt = \"");
  // PC_PORT.print(text);
  // PC_PORT.println("\"");
}

static inline void nexSetValue(const char* obj, long val) {
  NEXTION_PORT.print(obj);
  NEXTION_PORT.print(".val=");
  NEXTION_PORT.print(val);
  nexTerminator();

  // PC_PORT.print("[Nextion] ");
  // PC_PORT.print(obj);
  // PC_PORT.print(".val = ");
  // PC_PORT.println(val);
}

static bool readByteTO(uint8_t &out, uint32_t to = READ_TIMEOUT_MS) {
  uint32_t st = millis();
  while (millis() - st < to) { 
    if (NEXTION_PORT.available()) { 
      out = NEXTION_PORT.read(); 
      return true; 
    } 
  }
  return false;
}

static bool readTerminator() {
  uint8_t b;
  for (int i=0; i<3; i++) { 
    if (!readByteTO(b)) return false; 
    if (b != 0xFF) return false; 
  }
  return true;
}

static bool readNumberPayload(long &val) {
  uint8_t v[4]; 
  for (int i=0; i<4; i++) { 
    if (!readByteTO(v[i])) return false; 
  }
  if (!readTerminator()) return false;
  val = (long)((uint32_t)v[0] | ((uint32_t)v[1]<<8) | ((uint32_t)v[2]<<16) | ((uint32_t)v[3]<<24));
  return true;
}

static bool readStringResponse(char* buf, size_t bufSize) {
  uint8_t hdr; 
  if (!readByteTO(hdr)) return false;
  if (hdr != NEX_RET_STRING) return false;
  
  size_t idx=0; 
  uint8_t win[3]={0}; 
  size_t wi=0;
  
  while (true) {
    uint8_t b; 
    if (!readByteTO(b)) return false;
    win[wi%3]=b; 
    wi++;
    
    if (wi>=3 && win[(wi-3)%3]==0xFF && win[(wi-2)%3]==0xFF && win[(wi-1)%3]==0xFF) {
      if (idx < bufSize) buf[idx]='\0'; 
      else buf[bufSize-1]='\0';
      return true;
    }
    if (idx < bufSize-1) buf[idx++] = b;
  }
}

static int registerComponent(uint8_t id, const char* name, PressCb p=NULL, ReleaseCb r=NULL, StateCb s=NULL, uint8_t page=0xFF) {
  for (int i=0; i<MAX_COMPONENTS; i++) {
    if (!g_components[i].used) {
      g_components[i].id=id; 
      g_components[i].page=page; 
      strncpy(g_components[i].name, name, MAX_NAME_LEN-1); 
      g_components[i].name[MAX_NAME_LEN-1]='\0';
      g_components[i].onPress=p; 
      g_components[i].onRelease=r; 
      g_components[i].onState=s; 
      g_components[i].used=true; 
      return i;
    }
  } 
  return -1;
}

static NexComponent* findById(uint8_t id, uint8_t page) {
  for (int i=0; i<MAX_COMPONENTS; i++) {
    if (g_components[i].used && g_components[i].id==id) {
      if (g_components[i].page==0xFF || g_components[i].page==page) {
        return &g_components[i];
      }
    }
  } 
  return NULL;
}

static bool getq_enqueue(const GetItem* in) { 
  if (g_qCount>=GETQ_SIZE) return false; 
  g_getQ[g_qTail]=*in; 
  g_qTail=(g_qTail+1)%GETQ_SIZE; 
  g_qCount++; 
  return true; 
}

static bool getq_dequeue(GetItem* out) { 
  if (g_qCount==0) return false; 
  *out=g_getQ[g_qHead]; 
  g_qHead=(g_qHead+1)%GETQ_SIZE; 
  g_qCount--; 
  return true; 
}

static void getq_startNextIfIdle() {
  if (g_qActive || g_qCount==0) return;
  if (!getq_dequeue(&g_activeItem)) return;

  NEXTION_PORT.print("get ");
  NEXTION_PORT.print(g_activeItem.expr);
  nexTerminator();
  g_qActive=true;
}

static bool nexGetNumberQ(const char* expr, NumberCbCtx cb, void* ctx) {
  GetItem it{}; 
  it.wantNumber=true; 
  it.numCb=cb; 
  it.ctx=ctx; 
  strncpy(it.expr, expr, MAX_EXPR_LEN-1); 
  it.expr[MAX_EXPR_LEN-1]='\0';
  bool ok=getq_enqueue(&it); 
  if (ok) getq_startNextIfIdle(); 
  return ok;
}

static bool nexGetStringQ(const char* expr, StringCbCtx cb, void* ctx) {
  GetItem it{}; 
  it.wantString=true; 
  it.strCb=cb; 
  it.ctx=ctx; 
  strncpy(it.expr, expr, MAX_EXPR_LEN-1); 
  it.expr[MAX_EXPR_LEN-1]='\0';
  bool ok=getq_enqueue(&it); 
  if (ok) getq_startNextIfIdle(); 
  return ok;
}

static void dispatchTouch(uint8_t page, uint8_t id, uint8_t ev);

struct StateCtx { NexComponent* c; };

static void onNumber_ForState(const char* , long v, void* ctx) {
  StateCtx* sc=(StateCtx*)ctx; 
  if (sc && sc->c && sc->c->onState) sc->c->onState((int32_t)v);
}

static void pollNextion() {
  while (NEXTION_PORT.available()) {
    uint8_t b = NEXTION_PORT.peek();
    
    if (b==NEX_RET_TOUCH) {
      NEXTION_PORT.read();
      uint8_t page, id, ev; 
      if (!readByteTO(page) || !readByteTO(id) || !readByteTO(ev) || !readTerminator()) return;
      dispatchTouch(page, id, ev);
      uiHoldRelease();
      
    } else if (b==NEX_RET_PAGE) {
      NEXTION_PORT.read();
      uint8_t pg; 
      if (!readByteTO(pg)) return; 
      if (!readTerminator()) return;
      g_currentPage=pg;
      PC_PORT.print("[Nextion] Page changed to: ");
      PC_PORT.println(pg);
      if (g_onPageChanged) g_onPageChanged(g_currentPage);
      uiHoldRelease();
      
    } else if (b==NEX_RET_NUMBER) {
      NEXTION_PORT.read();
      long v; 
      if (readNumberPayload(v)) {
        if (g_qActive && g_activeItem.wantNumber && g_activeItem.numCb) {
          NumberCbCtx cb=g_activeItem.numCb; 
          char expr[MAX_EXPR_LEN]; 
          strncpy(expr, g_activeItem.expr, sizeof(expr)); 
          void* ctx=g_activeItem.ctx; 
          g_qActive=false; 
          cb(expr, v, ctx);
        } else { 

          g_qActive=false; 
        }
        getq_startNextIfIdle();
      } else { 
        g_qActive=false; 
      }
      uiHoldRelease();
      
    } else if (b==NEX_RET_STRING) {
      char sbuf[MAX_STRBUF_LEN];
      if (readStringResponse(sbuf, sizeof(sbuf))) {
        if (g_qActive && g_activeItem.wantString && g_activeItem.strCb) {
          StringCbCtx cb=g_activeItem.strCb; 
          char expr[MAX_EXPR_LEN]; 
          strncpy(expr, g_activeItem.expr, sizeof(expr)); 
          void* ctx=g_activeItem.ctx; 
          g_qActive=false; 
          cb(expr, sbuf, ctx);
        } else { 

          g_qActive=false; 
        }
        getq_startNextIfIdle();
      } else { 
        g_qActive=false; 
      }
      uiHoldRelease();
      
    } else {
      uint8_t junk=NEXTION_PORT.read();
      if (junk==0xFF) {
        
        uiHoldTouch();
      } else if (junk!=0x1A) {

      }
    }
  }
}

static void dispatchTouch(uint8_t page, uint8_t id, uint8_t ev) {
  NexComponent* c=findById(id, page);
  
  PC_PORT.print("[Nextion] Touch - Page: ");
  PC_PORT.print(page);
  PC_PORT.print(" | ID: ");
  PC_PORT.print(id);
  PC_PORT.print(" | Event: ");
  PC_PORT.print(ev == EVT_PRESS ? "PRESS" : ev == EVT_RELEASE ? "RELEASE" : "UNKNOWN");

  if (!c) {
    PC_PORT.println(" | Component NOT FOUND!");
    return;
  }
  
  PC_PORT.print(" | Component: ");
  PC_PORT.println(c->name);

  if (ev==EVT_PRESS) { 
    if (c->onPress) c->onPress(); 
  }
  else if (ev==EVT_RELEASE) {
    if (c->onRelease) {

      c->onRelease();
    }
    if (c->onState) {
      char expr[32]; 
      snprintf(expr, sizeof(expr), "%s.val", c->name);
      static StateCtx sc; 
      sc.c=c;
      if (!nexGetNumberQ(expr, onNumber_ForState, (void*)&sc)) { 

      }
    }
  }
}

  static void generateIso8601Timestamp(char* out, size_t outSize);

  static bool backendFallbackIpValid() {
    IPAddress zero(0, 0, 0, 0);
    return !(BACKEND_API_FALLBACK_IP == zero);
  }

  static bool backendReadLine(EthernetClient &client, char* out, size_t outSize, unsigned long timeoutMs) {
    if (!out || outSize == 0) return false;
    size_t idx = 0;
    unsigned long start = millis();
    while (millis() - start < timeoutMs) {
      while (client.available()) {
        char c = client.read();
        if (c == '\r') {
          continue;
        }
        if (c == '\n') {
          if (idx < outSize) out[idx] = '\0';
          return true;
        }
        if (idx < outSize - 1) {
          out[idx++] = c;
        }
      }
      if (!client.connected() && !client.available()) {
        break;
      }
      delay(1);
    }
    if (idx < outSize) out[idx] = '\0';
    return (idx > 0);
  }

  static bool httpRequest(const char* method, const char* path, const char* contentType,
                          const char* payload, size_t payloadLen, uint16_t &statusCode,
                          char* responseBody = nullptr, size_t responseBodySize = 0,
                          size_t* responseBodyLen = nullptr) {
    EthernetClient client;
    bool connected = false;
    
    if (BACKEND_API_HOST && BACKEND_API_HOST[0]) {
      connected = client.connect(BACKEND_API_HOST, BACKEND_API_PORT);
    }
    if (!connected && backendFallbackIpValid()) {
      connected = client.connect(BACKEND_API_FALLBACK_IP, BACKEND_API_PORT);
    }
    
    if (!connected) {
      return false;
    }

    client.print(method);
    client.print(' ');
    client.print(path);
    client.println(" HTTP/1.1");
    client.print("Host: ");
    if (BACKEND_API_HOST && BACKEND_API_HOST[0]) {
      client.println(BACKEND_API_HOST);
    } else {
      client.println(BACKEND_API_FALLBACK_IP);
    }
    client.println("Connection: close");
    client.println("User-Agent: Mega2560/ENC28J60");
    if (payload && payloadLen > 0) {
      if (contentType && contentType[0]) {
        client.print("Content-Type: ");
        client.println(contentType);
      }
      client.print("Content-Length: ");
      client.println(payloadLen);
      client.println();
      client.write((const uint8_t*)payload, payloadLen);
    } else {
      client.println();
    }
    client.flush();

    unsigned long waitStart = millis();
    while (!client.available() && client.connected() && (millis() - waitStart) < BACKEND_API_RESPONSE_TIMEOUT_MS) {
      delay(1);
    }

    char line[64];
    if (!backendReadLine(client, line, sizeof(line), BACKEND_API_RESPONSE_TIMEOUT_MS)) {
      client.stop();
      return false;
    }
    
    statusCode = 0;
    if (strncmp(line, "HTTP/", 5) == 0) {
      const char* sp = strchr(line, ' ');
      if (sp) {
        statusCode = (uint16_t)atoi(sp + 1);
      }
    }

    while (true) {
      if (!backendReadLine(client, line, sizeof(line), BACKEND_API_RESPONSE_TIMEOUT_MS)) {
        break;
      }
      if (line[0] == '\0') {
        break;
      }
    }

    char body[BACKEND_API_BODY_PREVIEW];
    size_t bodyLen = 0;
    bool truncated = false;
    while (client.connected() || client.available()) {
      if (client.available()) {
        char c = client.read();
        if (bodyLen < sizeof(body) - 1) {
          body[bodyLen++] = c;
        } else {
          truncated = true;
        }
      } else {
        delay(1);
      }
    }
    body[bodyLen] = '\0';
    client.stop();

    if (responseBody && responseBodySize > 0) {
      size_t copyLen = bodyLen;
      if (copyLen >= responseBodySize) {
        copyLen = responseBodySize - 1;
      }
      if (responseBodySize > 0) {
        memcpy(responseBody, body, copyLen);
        responseBody[copyLen] = '\0';
      }
      if (responseBodyLen) {
        *responseBodyLen = bodyLen;
      }
    } else if (responseBodyLen) {
      *responseBodyLen = bodyLen;
    }

    if (bodyLen > 0) {

      if (truncated) {

      }
    }

    bool ok = (statusCode >= 200 && statusCode < 300);

    return ok;
  }

  static bool httpGet(const char* path, uint16_t &statusCode, 
                      char* responseBody = nullptr, size_t responseBodySize = 0,
                      size_t* responseBodyLen = nullptr) {
    return httpRequest("GET", path, nullptr, nullptr, 0, statusCode, responseBody, responseBodySize, responseBodyLen);
  }

  static bool httpPost(const char* path, const char* contentType, const char* payload, 
                       size_t payloadLen, uint16_t &statusCode,
                       char* responseBody = nullptr, size_t responseBodySize = 0,
                       size_t* responseBodyLen = nullptr) {
    return httpRequest("POST", path, contentType, payload, payloadLen, statusCode, responseBody, responseBodySize, responseBodyLen);
  }

  static void apiBuildPath(const char* subPath, char* out, size_t outSize) {
    if (!out || outSize == 0) return;
    const char* base = BACKEND_API_BASE_PATH ? BACKEND_API_BASE_PATH : "";
    const char* tail = subPath ? subPath : "";
    
    if (*base == '\0') {
      snprintf(out, outSize, "%s", tail);
    } else if (*tail == '\0') {
      snprintf(out, outSize, "%s", base);
    } else {
      
      size_t baseLen = strlen(base);
      bool baseEndsWithSlash = (baseLen > 0 && base[baseLen - 1] == '/');
      bool tailStartsWithSlash = (tail[0] == '/');
      
      if (baseEndsWithSlash && tailStartsWithSlash) {
        
        snprintf(out, outSize, "%s%s", base, tail + 1);
      } else if (!baseEndsWithSlash && !tailStartsWithSlash) {
        
        snprintf(out, outSize, "%s/%s", base, tail);
      } else {
        
        snprintf(out, outSize, "%s%s", base, tail);
      }
    }

    if (out[0] != '/' && outSize > 2) {
      size_t len = strlen(out);
      if (len + 1 < outSize) {
        memmove(out + 1, out, len + 1);
        out[0] = '/';
      }
    }
  }

  static bool backendRequest(const char* method, const char* path, const char* contentType,
                             const char* payload, size_t payloadLen, uint16_t &statusCode,
                             char* responseBody = nullptr, size_t responseBodySize = 0,
                             size_t* responseBodyLen = nullptr) {
    return httpRequest(method, path, contentType, payload, payloadLen, statusCode, responseBody, responseBodySize, responseBodyLen);
  }

  static void backendBuildPath(const char* suffix, char* out, size_t outSize) {
    apiBuildPath(suffix, out, outSize);
  }

  static bool jsonExtractUint(const char* json, const char* key, uint32_t &outValue) {
    if (!json || !key) return false;
    const char* pos = strstr(json, key);
    if (!pos) return false;
    pos = strchr(pos, ':');
    if (!pos) return false;
    pos++;
    while (*pos == ' ' || *pos == '\t' || *pos == '"') {
      pos++;
    }
    if (!(*pos) || *pos == '"' || *pos == '-') {
      return false;
    }
    char buf[16];
    size_t idx = 0;
    while (*pos && (*pos >= '0' && *pos <= '9') && idx < sizeof(buf) - 1) {
      buf[idx++] = *pos++;
    }
    if (idx == 0) return false;
    buf[idx] = '\0';
    outValue = (uint32_t)strtoul(buf, nullptr, 10);
    return true;
  }

  static bool jsonExtractString(const char* json, const char* key, char* outValue, size_t outSize) {
    if (!json || !key || !outValue || outSize == 0) return false;
    outValue[0] = '\0';
    const char* pos = strstr(json, key);
    if (!pos) return false;
    pos = strchr(pos, ':');
    if (!pos) return false;
    pos++;
    while (*pos == ' ' || *pos == '\t') {
      pos++;
    }
    if (*pos != '"') {
      return false;
    }
    pos++;
    size_t idx = 0;
    while (*pos && *pos != '"') {
      if (*pos == '\\' && pos[1] != '\0') {
        pos++;
      }
      if (idx < outSize - 1) {
        outValue[idx++] = *pos;
      }
      pos++;
    }
    outValue[idx] = '\0';
    if (*pos != '"') {
      return false;
    }
    return true;
  }

  static void backendApplyStatusConfig(const char* jsonBody) {
    if (!jsonBody) return;
    uint32_t newInterval = 0;
    if (jsonExtractUint(jsonBody, "heartbeatIntervalMs", newInterval)) {
      if (newInterval < BACKEND_HEARTBEAT_INTERVAL_MIN_MS) {

        newInterval = BACKEND_HEARTBEAT_INTERVAL_MIN_MS;

      } else if (newInterval > BACKEND_HEARTBEAT_INTERVAL_MAX_MS) {

        newInterval = BACKEND_HEARTBEAT_INTERVAL_MAX_MS;

      }

      if (newInterval != g_backendHeartbeatIntervalMs) {
        g_backendHeartbeatIntervalMs = newInterval;

        if (g_timerBackendHeartbeat >= 0) {
          if (!timerUpdateInterval(g_timerBackendHeartbeat, g_backendHeartbeatIntervalMs)) {

          }
        }
      }
    }
  }

  static bool backendPostHeartbeat(const char* deviceId, const char* timestamp, 
                                   int wifiSignal, const char* firmwareVersion) {
    if (!deviceId || !timestamp || !firmwareVersion) {

      return false;
    }

    char jsonPayload[256];
    int written = snprintf(jsonPayload, sizeof(jsonPayload),
      "{\"deviceId\":\"%s\",\"timestamp\":\"%s\",\"wifiSignal\":%d,\"firmwareVersion\":\"%s\"}",
      deviceId, timestamp, wifiSignal, firmwareVersion);
    
    if (written < 0 || written >= (int)sizeof(jsonPayload)) {

      return false;
    }

    char path[64];
    apiBuildPath("/sensors/heartbeat", path, sizeof(path));
    
    PC_PORT.print(F("[HTTP] POST "));
    PC_PORT.print(path);
    PC_PORT.print(F(" | Body: "));
    PC_PORT.println(jsonPayload);
    
    uint16_t status;
    char responseBody[BACKEND_API_BODY_PREVIEW];
    size_t responseLen = 0;
    bool ok = httpPost(path, "application/json", jsonPayload, strlen(jsonPayload), status,
                       responseBody, sizeof(responseBody), &responseLen);
    
    PC_PORT.print(F("[HTTP] Response: "));
    PC_PORT.print(status);
    if (ok) {
      PC_PORT.print(F(" OK | Body: "));
      PC_PORT.println(responseBody);
    } else {
      PC_PORT.println(F(" FAIL"));
    }
    
    if (ok) {
      g_backendHeartbeatOk++;
      g_backendLastHeartbeatMs = millis();

      if (responseLen > 0) {
        char serverTime[64];

        const char* dataStart = strstr(responseBody, "\"data\"");
        if (dataStart) {
          
          if (jsonExtractString(dataStart, "serverTime", serverTime, sizeof(serverTime))) {
            DateTimeParts utc{};
            uint32_t epoch = 0u;
            if (parseIso8601Utc(serverTime, utc, epoch)) {
              
              nexRtcSet(utc);
              g_lastKnownEpoch = epoch;
              g_lastKnownEpochMillis = millis();
              g_timeInitialized = true;

              g_rtcTime.year = (utc.year >= 2000u) ? static_cast<uint8_t>(utc.year - 2000u) : static_cast<uint8_t>(utc.year);
              g_rtcTime.month = utc.month;
              g_rtcTime.day = utc.day;
              g_rtcTime.hour = utc.hour;
              g_rtcTime.minute = utc.minute;
              g_rtcTime.second = utc.second;

            } else {

            }
          } else {

          }
        } else {
          
          if (jsonExtractString(responseBody, "serverTime", serverTime, sizeof(serverTime))) {
            DateTimeParts utc{};
            uint32_t epoch = 0u;
            if (parseIso8601Utc(serverTime, utc, epoch)) {
              nexRtcSet(utc);
              g_lastKnownEpoch = epoch;
              g_lastKnownEpochMillis = millis();
              g_timeInitialized = true;
              
              g_rtcTime.year = (utc.year >= 2000u) ? static_cast<uint8_t>(utc.year - 2000u) : static_cast<uint8_t>(utc.year);
              g_rtcTime.month = utc.month;
              g_rtcTime.day = utc.day;
              g_rtcTime.hour = utc.hour;
              g_rtcTime.minute = utc.minute;
              g_rtcTime.second = utc.second;

            }
          } else {

          }
        }
      }
    } else {
      g_backendHeartbeatFail++;

    }
    
    return ok;
  }

  static bool backendPostFoodInputBefore(const char* deviceId, const char* timestamp,
                                         float initialWeight) {
    if (!deviceId || !timestamp) {

      return false;
    }

    char weightStr[32];
    dtostrf(initialWeight, 0, 1, weightStr);
    
    char* weightTrim = weightStr;
    while (*weightTrim == ' ') weightTrim++;
    
    char jsonPayload[512];
    int written = snprintf(jsonPayload, sizeof(jsonPayload),
      "{\"deviceId\":\"%s\",\"timestamp\":\"%s\",\"eventType\":\"FOOD_INPUT_BEFORE\","
      "\"eventData\":{"
      "\"initialWeight\":%s"
      "}}",
      deviceId, timestamp, weightTrim);
    
    if (written < 0 || written >= (int)sizeof(jsonPayload)) {

      return false;
    }

    char path[64];
    apiBuildPath("/sensors/events/food-input-before", path, sizeof(path));
    
    PC_PORT.print(F("[HTTP] POST "));
    PC_PORT.print(path);
    PC_PORT.print(F(" | Body: "));
    PC_PORT.println(jsonPayload);

    uint16_t status;
    char responseBody[BACKEND_API_BODY_PREVIEW];
    size_t responseLen = 0;
    bool ok = httpPost(path, "application/json", jsonPayload, strlen(jsonPayload), status,
                       responseBody, sizeof(responseBody), &responseLen);
    
    PC_PORT.print(F("[HTTP] Response: "));
    PC_PORT.print(status);
    if (ok) {
      PC_PORT.print(F(" OK"));
      if (responseLen > 0) {
        PC_PORT.print(F(" | Body: "));
        PC_PORT.println(responseBody);
      } else {
        PC_PORT.println();
      }
    } else {
      PC_PORT.println(F(" FAIL"));
    }
    
    return (ok && status == 201);
  }

  static bool backendPostFoodInputAfter(const char* deviceId, const char* timestamp,
                                        float finalWeight) {
    if (!deviceId || !timestamp) {

      return false;
    }

    char weightStr[32];
    dtostrf(finalWeight, 0, 1, weightStr);
    
    char* weightTrim = weightStr;
    while (*weightTrim == ' ') weightTrim++;
    
    char jsonPayload[512];
    int written = snprintf(jsonPayload, sizeof(jsonPayload),
      "{\"deviceId\":\"%s\",\"timestamp\":\"%s\",\"eventType\":\"FOOD_INPUT_AFTER\","
      "\"eventData\":{"
      "\"finalWeight\":%s"
      "}}",
      deviceId, timestamp, weightTrim);
    
    if (written < 0 || written >= (int)sizeof(jsonPayload)) {

      return false;
    }

    char path[64];
    apiBuildPath("/sensors/events/food-input-after", path, sizeof(path));
    
    PC_PORT.print(F("[HTTP] POST "));
    PC_PORT.print(path);
    PC_PORT.print(F(" | Body: "));
    PC_PORT.println(jsonPayload);

    uint16_t status;
    char responseBody[BACKEND_API_BODY_PREVIEW];
    size_t responseLen = 0;
    bool ok = httpPost(path, "application/json", jsonPayload, strlen(jsonPayload), status,
                       responseBody, sizeof(responseBody), &responseLen);
    
    PC_PORT.print(F("[HTTP] Response: "));
    PC_PORT.print(status);
    if (ok) {
      PC_PORT.print(F(" OK"));
      if (responseLen > 0) {
        PC_PORT.print(F(" | Body: "));
        PC_PORT.println(responseBody);
      } else {
        PC_PORT.println();
      }
    } else {
      PC_PORT.println(F(" FAIL"));
    }
    
    return (ok && status == 201);
  }

  // Unified sensors/events API
  static bool backendPostSensorEvent(const char* eventType) {
    if (!eventType) {
      PC_PORT.println(F("[HTTP] backendPostSensorEvent: null eventType"));
      return false;
    }

    char jsonPayload[256];
    int written = snprintf(jsonPayload, sizeof(jsonPayload),
      "{\"deviceId\":\"%s\",\"eventType\":\"%s\"}",
      DEVICE_ID, eventType);

    if (written < 0 || written >= (int)sizeof(jsonPayload)) {
      PC_PORT.println(F("[HTTP] backendPostSensorEvent: buffer overflow"));
      return false;
    }

    char path[64];
    apiBuildPath("/sensors/events", path, sizeof(path));

    PC_PORT.print(F("[HTTP] POST "));
    PC_PORT.print(path);
    PC_PORT.print(F(" | Body: "));
    PC_PORT.println(jsonPayload);

    uint16_t status;
    char responseBody[BACKEND_API_BODY_PREVIEW];
    size_t responseLen = 0;
    bool ok = httpPost(path, "application/json", jsonPayload, strlen(jsonPayload), status,
                       responseBody, sizeof(responseBody), &responseLen);

    PC_PORT.print(F("[HTTP] Response: "));
    PC_PORT.print(status);
    if (ok) {
      PC_PORT.print(F(" OK"));
      if (responseLen > 0) {
        PC_PORT.print(F(" | Body: "));
        PC_PORT.println(responseBody);
      } else {
        PC_PORT.println();
      }
    } else {
      PC_PORT.println(F(" FAIL"));
    }

    return (ok && status == 201);
  }

  // CRC-8 calculation for SGP40 (polynomial 0x31)
  static uint8_t sgp40CalcCrc(uint8_t data[2]) {
    uint8_t crc = 0xFF;
    for (int i = 0; i < 2; i++) {
      crc ^= data[i];
      for (uint8_t bit = 0; bit < 8; bit++) {
        if (crc & 0x80) {
          crc = (crc << 1) ^ 0x31;
        } else {
          crc = (crc << 1);
        }
      }
    }
    return crc;
  }

  static uint16_t sgp40_readVOC() {
    // PC_PORT.print(F("[SGP40] Reading VOC sensor..."));
    
    // Send measure command with default RH/T compensation
    Wire.beginTransmission(SGP40_I2C_ADDRESS);
    Wire.write(0x26);  // Measure raw command
    Wire.write(0x0F);
    
    // RH = 50% (default ticks 0x8000) + CRC 0xA2
    Wire.write(0x80);
    Wire.write(0x00);
    Wire.write(0xA2);
    
    // T = 25°C (default ticks 0x6666) + CRC 0x93
    Wire.write(0x66);
    Wire.write(0x66);
    Wire.write(0x93);
    
    uint8_t error = Wire.endTransmission();
    if (error != 0) {
      PC_PORT.print(F(" I2C TX Error: "));
      PC_PORT.println(error);
      return 0;
    }

    // Wait for measurement (typ 25ms, max 30ms)
    delay(30);

    // Read result: 2 bytes data + 1 byte CRC
    if (Wire.requestFrom(SGP40_I2C_ADDRESS, (uint8_t)3) != 3) {
      PC_PORT.println(F(" RX length error"));
      return 0;
    }
    
    uint8_t msb = Wire.read();
    uint8_t lsb = Wire.read();
    uint8_t crc = Wire.read();
    
    uint8_t data[2] = { msb, lsb };
    if (sgp40CalcCrc(data) != crc) {
      PC_PORT.println(F(" CRC error"));
      return 0;
    }

    uint16_t voc = ((uint16_t)msb << 8) | lsb;
    // PC_PORT.print(F(" VOC Raw: "));
    // PC_PORT.println(voc);
    return voc;
  }

  static uint16_t convertVocToServerScale(uint16_t rawVoc) {
    // SGP40: 깨끗할수록 높은 값(31000), 오염될수록 낮은 값(24000)
    // 서버: 깨끗할수록 낮은 값(0), 오염될수록 높은 값(1000)
    const uint16_t VOC_CLEAN = 31000;  // 깨끗한 공기 기준
    const uint16_t VOC_DIRTY = 24000;  // 오염된 공기 기준
    const uint16_t VOC_RANGE = VOC_CLEAN - VOC_DIRTY;  // 7000
    
    if (rawVoc >= VOC_CLEAN) return 0;     // 매우 깨끗
    if (rawVoc <= VOC_DIRTY) return 1000;  // 매우 오염
    
    // 반전 + 스케일링: (31000 - rawVoc) / 7000 * 1000
    uint16_t inverted = VOC_CLEAN - rawVoc;
    uint16_t scaled = (inverted * 1000UL) / VOC_RANGE;
    return scaled;
  }

  // ==================== SHT20 Temperature & Humidity ====================
  
  static bool sht20_init() {
    Wire.beginTransmission(SHT20_I2C_ADDRESS);
    uint8_t error = Wire.endTransmission();
    
    if (error == 0) {
      PC_PORT.println(F("[SHT20] Sensor detected at 0x40"));
      g_sht20Available = true;
      return true;
    } else {
      PC_PORT.print(F("[SHT20] Sensor NOT found (error: "));
      PC_PORT.print(error);
      PC_PORT.println(F(") - using dummy values"));
      g_sht20Available = false;
      return false;
    }
  }
  
  static float sht20_readTemperature() {
    if (!g_sht20Available) {
      return g_lastTemperature;  // Return last valid or dummy
    }
    
    // Trigger temperature measurement (no hold master)
    Wire.beginTransmission(SHT20_I2C_ADDRESS);
    Wire.write(0xF3);  // Trigger T measurement, no hold
    if (Wire.endTransmission() != 0) {
      return g_lastTemperature;
    }
    
    delay(85);  // Wait for conversion (typ. 85ms for 14-bit)
    
    // Read 3 bytes (MSB, LSB, CRC)
    if (Wire.requestFrom(SHT20_I2C_ADDRESS, (uint8_t)3) != 3) {
      return g_lastTemperature;
    }
    
    uint8_t msb = Wire.read();
    uint8_t lsb = Wire.read();
    uint8_t crc = Wire.read();  // CRC not validated for simplicity
    
    // Clear status bits (last 2 bits)
    lsb &= 0xFC;
    
    uint16_t rawTemp = ((uint16_t)msb << 8) | lsb;
    float temp = -46.85 + 175.72 * ((float)rawTemp / 65536.0);
    
    g_lastTemperature = temp;
    return temp;
  }
  
  static float sht20_readHumidity() {
    if (!g_sht20Available) {
      return g_lastHumidity;  // Return last valid or dummy
    }
    
    // Trigger humidity measurement (no hold master)
    Wire.beginTransmission(SHT20_I2C_ADDRESS);
    Wire.write(0xF5);  // Trigger RH measurement, no hold
    if (Wire.endTransmission() != 0) {
      return g_lastHumidity;
    }
    
    delay(29);  // Wait for conversion (typ. 29ms for 12-bit)
    
    // Read 3 bytes (MSB, LSB, CRC)
    if (Wire.requestFrom(SHT20_I2C_ADDRESS, (uint8_t)3) != 3) {
      return g_lastHumidity;
    }
    
    uint8_t msb = Wire.read();
    uint8_t lsb = Wire.read();
    uint8_t crc = Wire.read();  // CRC not validated for simplicity
    
    // Clear status bits (last 2 bits)
    lsb &= 0xFC;
    
    uint16_t rawHumi = ((uint16_t)msb << 8) | lsb;
    float humi = -6.0 + 125.0 * ((float)rawHumi / 65536.0);
    
    // Clamp to valid range
    if (humi < 0.0f) humi = 0.0f;
    if (humi > 100.0f) humi = 100.0f;
    
    g_lastHumidity = humi;
    return humi;
  }

  // ==================== HTTP API Functions ====================

  static bool backendPostSensorData(const char* deviceId, float temperature, float humidity,
                                     float weight, uint16_t gas, const char* processingStatus,
                                     bool tempValid, bool humValid) {
    if (!deviceId || !processingStatus) {

      return false;
    }

    char tempStr[32], humStr[32], weightStr[32];

    // Format temperature (or null if invalid)
    if (tempValid) {
      dtostrf(temperature, 0, 1, tempStr);
      char* tempTrim = tempStr;
      while (*tempTrim == ' ') tempTrim++;
      // Move to beginning for consistent pointer usage
      if (tempTrim != tempStr) {
        memmove(tempStr, tempTrim, strlen(tempTrim) + 1);
      }
    } else {
      strcpy(tempStr, "null");
    }

    // Format humidity (or null if invalid)
    if (humValid) {
      dtostrf(humidity, 0, 1, humStr);
      char* humTrim = humStr;
      while (*humTrim == ' ') humTrim++;
      if (humTrim != humStr) {
        memmove(humStr, humTrim, strlen(humTrim) + 1);
      }
    } else {
      strcpy(humStr, "null");
    }

    // Format weight (always valid from load cell)
    dtostrf(weight, 0, 1, weightStr);
    char* weightTrim = weightStr;
    while (*weightTrim == ' ') weightTrim++;
    if (weightTrim != weightStr) {
      memmove(weightStr, weightTrim, strlen(weightTrim) + 1);
    }

    char jsonPayload[512];
    int written = snprintf(jsonPayload, sizeof(jsonPayload),
      "{\"deviceId\":\"%s\",\"sensorData\":{"
      "\"temperature\":%s,"
      "\"humidity\":%s,"
      "\"weight\":%s,"
      "\"gas\":%u"
      "},\"processingStatus\":\"%s\"}",
      deviceId, tempStr, humStr, weightStr, gas, processingStatus);
    
    if (written < 0 || written >= (int)sizeof(jsonPayload)) {

      return false;
    }

    char path[64];
    apiBuildPath("/sensors/data", path, sizeof(path));
    
    PC_PORT.print(F("[HTTP] POST "));
    PC_PORT.print(path);
    PC_PORT.print(F(" | Body: "));
    PC_PORT.println(jsonPayload);

    uint16_t status;
    char responseBody[BACKEND_API_BODY_PREVIEW];
    size_t responseLen = 0;
    bool ok = httpPost(path, "application/json", jsonPayload, strlen(jsonPayload), status,
                       responseBody, sizeof(responseBody), &responseLen);
    
    PC_PORT.print(F("[HTTP] Response: "));
    PC_PORT.print(status);
    if (ok) {
      PC_PORT.print(F(" OK | Body: "));
      PC_PORT.println(responseBody);
    } else {
      PC_PORT.println(F(" FAIL"));
    }    if (ok) {

      if (responseLen > 0) {
        
        const char* configStart = strstr(responseBody, "\"config\"");
        if (configStart) {
          uint32_t newInterval = 0;
          if (jsonExtractUint(configStart, "nextInterval", newInterval)) {
            if (newInterval > 0 && newInterval <= 3600) {
              
              uint32_t newIntervalMs = newInterval * 1000UL;
              
              if (newIntervalMs != (g_sensorPeriodSec * 1000UL)) {
                g_sensorPeriodSec = newInterval;

                if (g_timerSensorData >= 0) {
                  if (timerUpdateInterval(g_timerSensorData, newIntervalMs)) {

                  } else {

                  }
                }
              }
            } else {

            }
          }
        }
      }
    } else {

    }
    
    return ok;
  }

  static bool backendGetPing() {
    
    char timestamp[32];
    generateIso8601Timestamp(timestamp, sizeof(timestamp));
    return backendPostHeartbeat(DEVICE_ID, timestamp, -45, "1.0.3");
  }

  static bool backendGetStatus() {
    
    char timestamp[32];
    generateIso8601Timestamp(timestamp, sizeof(timestamp));
    return backendPostHeartbeat(DEVICE_ID, timestamp, -45, "1.0.3");
  }

  static bool backendPostEcho(const char* payload) {
    
    if (!payload) return false;
    size_t len = strlen(payload);
    char path[64];
    apiBuildPath("/echo", path, sizeof(path));
    uint16_t status;
    return httpPost(path, "application/json", payload, len, status);
  }

  static bool backendPostCameraCapture(const char* triggerType) {
    if (!triggerType) {
      PC_PORT.println(F("[HTTP] backendPostCameraCapture: null triggerType"));
      return false;
    }

    char jsonPayload[256];
    int written = snprintf(jsonPayload, sizeof(jsonPayload),
      "{\"deviceId\":\"%s\",\"triggerType\":\"%s\"}",
      DEVICE_ID, triggerType);

    if (written < 0 || written >= (int)sizeof(jsonPayload)) {
      PC_PORT.println(F("[HTTP] backendPostCameraCapture: buffer overflow"));
      return false;
    }

    char path[128];
    apiBuildPath("/cameras/capture", path, sizeof(path));

    PC_PORT.print(F("[HTTP] POST "));
    PC_PORT.print(path);
    PC_PORT.print(F(" | Body: "));
    PC_PORT.println(jsonPayload);

    uint16_t status;
    char responseBody[BACKEND_API_BODY_PREVIEW];
    size_t responseLen = 0;
    bool ok = httpPost(path, "application/json", jsonPayload, strlen(jsonPayload), status,
                       responseBody, sizeof(responseBody), &responseLen);
    
    PC_PORT.print(F("[HTTP] Camera capture response: "));
    PC_PORT.print(status);
    if (ok) {
      PC_PORT.print(F(" OK | Body: "));
      PC_PORT.println(responseBody);
    } else {
      PC_PORT.println(F(" FAIL"));
    }
    
    return ok;
  }

  static bool backendFetchServerTime(DateTimeParts &utcOut, uint32_t &epochOut) {

    return false;
  }

static int timerAdd(uint32_t intervalMs, bool repeat, TimerCb cb) {
  for (int i=0; i<TIMER_MAX; i++) {
    if (!g_timers[i].used) {
      g_timers[i]={true, true, repeat, intervalMs, millis()+intervalMs, cb}; 
      return i;
    }
  } 
  return -1;
}

static bool timerUpdateInterval(int handle, uint32_t intervalMs) {
  if (handle < 0 || handle >= TIMER_MAX) return false;
  if (!g_timers[handle].used) return false;
  g_timers[handle].intervalMs = intervalMs;
  g_timers[handle].nextDue = millis() + intervalMs;
  return true;
}

static void uiHoldRequestRefresh(uint16_t bits) {
  g_uiHoldPendingMask |= bits;
}

static void uiHoldTouch() {
  g_uiHoldActive = true;
}

static bool uiHoldIsActive() {
  return g_uiHoldActive;
}

static bool uiHoldShouldDefer(uint16_t mask) {
  // UI Hold mechanism disabled - always allow immediate updates
  // This fixes the issue where 0xFF terminators from NEXTION
  // were constantly triggering UI Hold, blocking all display updates
  g_uiHoldPendingMask &= ~mask;
  return false;
}

static void uiHoldRelease() {
  g_uiHoldActive = false;
  if (g_uiHoldPendingMask) {
    uint16_t mask = g_uiHoldPendingMask;
    g_uiHoldPendingMask = 0;
    uiHoldRunPending(mask);
  }
}

static void timerPoll() {
  uint32_t now=millis();
  for (int i=0; i<TIMER_MAX; i++) {
    if (!g_timers[i].used || !g_timers[i].enabled || !g_timers[i].cb) continue;
    if ((int32_t)(now - g_timers[i].nextDue) >= 0) {
      g_timers[i].cb();
      if (g_timers[i].repeat) g_timers[i].nextDue = now + g_timers[i].intervalMs;
      else g_timers[i].enabled = false;
    }
  }
}

static void loadcell_calibrate() {
  if (g_testMode) {

    return;
  }

  delay(2000);
  long raw_with_weight = g_loadcell.read_average(20);
  long offset = g_loadcell.get_offset();
  long net_raw = raw_with_weight - offset;

  String line = readLine(8000); 
  float known_g = line.toFloat();
  if (known_g <= 0.0f) {

    return;
  }

  float new_scale = (float)net_raw / known_g;

  if (new_scale > 0 && LOADCELL_CALIB_FACTOR < 0) new_scale = -new_scale;

  g_loadcell.set_scale(new_scale);

}

static String readLine(unsigned long timeoutMs) {
  String s;
  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c == '\n') return s;
      s += c;
    }
  }
  return s;
}

static void loadcell_showRaw() {
  if (g_testMode) {

    return;
  }
  
  long raw = g_loadcell.read_average(LOADCELL_AVERAGE_READS);

}

static void updateNetworkStatus();
static void updateTimeDisplay();
static void updateSensorStatus();
static void updateMotorStatus();
static void updateLoadCellDisplay();
static void sendJsonData(const char* eventType, bool captureFlag);
static void on_bt0_touch();
static bool syncTimeFromServer(bool initial);
static void onTimer_TimeSync();

static bool rtc_readTime(RTCTime &t);

static bool isLeapYear(uint16_t year) {
  return ((year % 4u) == 0u && (year % 100u) != 0u) || ((year % 400u) == 0u);
}

static uint8_t daysInMonth(uint16_t year, uint8_t month) {
  static const uint8_t baseDays[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
  if (month < 1u || month > 12u) {
    return 31u;
  }
  uint8_t days = baseDays[month - 1u];
  if (month == 2u && isLeapYear(year)) {
    days = 29u;
  }
  return days;
}

static uint32_t dateToUnix(const DateTimeParts &dt) {
  if (dt.year < 1970u) {
    return 0u;
  }
  uint32_t days = 0u;
  for (uint16_t y = 1970u; y < dt.year; ++y) {
    days += isLeapYear(y) ? 366u : 365u;
  }
  for (uint8_t m = 1u; m < dt.month; ++m) {
    days += daysInMonth(dt.year, m);
  }
  if (dt.day > 0u) {
    days += static_cast<uint32_t>(dt.day - 1u);
  }
  uint32_t seconds = days * 86400u;
  seconds += static_cast<uint32_t>(dt.hour) * 3600u;
  seconds += static_cast<uint32_t>(dt.minute) * 60u;
  seconds += static_cast<uint32_t>(dt.second);
  return seconds;
}

static void unixToDate(uint32_t epoch, DateTimeParts &out) {
  uint32_t days = epoch / 86400u;
  uint32_t secOfDay = epoch % 86400u;
  out.hour = static_cast<uint8_t>(secOfDay / 3600u);
  secOfDay %= 3600u;
  out.minute = static_cast<uint8_t>(secOfDay / 60u);
  out.second = static_cast<uint8_t>(secOfDay % 60u);

  uint16_t year = 1970u;
  while (true) {
    uint16_t yearDays = isLeapYear(year) ? 366u : 365u;
    if (days < yearDays) {
      break;
    }
    days -= yearDays;
    year++;
  }
  out.year = year;

  uint8_t month = 1u;
  while (true) {
    uint8_t mdays = daysInMonth(year, month);
    if (days < mdays) {
      break;
    }
    days -= mdays;
    month++;
  }
  out.month = month;
  out.day = static_cast<uint8_t>(days + 1u);
}

static int parseTwoDigit(char a, char b) {
  if (!isdigit(static_cast<unsigned char>(a)) || !isdigit(static_cast<unsigned char>(b))) {
    return -1;
  }
  return (a - '0') * 10 + (b - '0');
}

static bool parseIso8601Components(const char* iso, DateTimeParts &local, int32_t &offsetSeconds) {
  if (!iso) {
    return false;
  }
  size_t len = strlen(iso);
  if (len < 19u) {
    return false;
  }
  if (!isdigit(static_cast<unsigned char>(iso[0])) || !isdigit(static_cast<unsigned char>(iso[1])) ||
      !isdigit(static_cast<unsigned char>(iso[2])) || !isdigit(static_cast<unsigned char>(iso[3])) ||
      iso[4] != '-' || iso[7] != '-') {
    return false;
  }

  int year = (iso[0] - '0') * 1000 + (iso[1] - '0') * 100 + (iso[2] - '0') * 10 + (iso[3] - '0');
  int month = parseTwoDigit(iso[5], iso[6]);
  int day = parseTwoDigit(iso[8], iso[9]);
  char tchar = iso[10];
  if (!(tchar == 'T' || tchar == ' ')) {
    return false;
  }
  int hour = parseTwoDigit(iso[11], iso[12]);
  if (iso[13] != ':') {
    return false;
  }
  int minute = parseTwoDigit(iso[14], iso[15]);
  if (iso[16] != ':') {
    return false;
  }
  int second = parseTwoDigit(iso[17], iso[18]);
  if (month < 1 || month > 12 || day < 1 || hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
    return false;
  }

  const char* tz = iso + 19;
  if (*tz == '.') {
    tz++;
    while (*tz && isdigit(static_cast<unsigned char>(*tz))) {
      tz++;
    }
  }

  offsetSeconds = 0;
  if (*tz == 'Z' || *tz == 'z') {
    tz++;
  } else if (*tz == '+' || *tz == '-') {
    int sign = (*tz == '-') ? -1 : 1;
    tz++;
    if (!isdigit(static_cast<unsigned char>(tz[0])) || !isdigit(static_cast<unsigned char>(tz[1]))) {
      return false;
    }
    int offHour = parseTwoDigit(tz[0], tz[1]);
    tz += 2;
    int offMin = 0;
    if (*tz == ':') {
      tz++;
      if (!isdigit(static_cast<unsigned char>(tz[0])) || !isdigit(static_cast<unsigned char>(tz[1]))) {
        return false;
      }
      offMin = parseTwoDigit(tz[0], tz[1]);
      tz += 2;
    } else if (isdigit(static_cast<unsigned char>(tz[0])) && isdigit(static_cast<unsigned char>(tz[1]))) {
      offMin = parseTwoDigit(tz[0], tz[1]);
      tz += 2;
    }
    offsetSeconds = sign * (offHour * 3600 + offMin * 60);
  } else if (*tz != '\0') {
    return false;
  }

  local.year = static_cast<uint16_t>(year);
  local.month = static_cast<uint8_t>(month);
  local.day = static_cast<uint8_t>(day);
  local.hour = static_cast<uint8_t>(hour);
  local.minute = static_cast<uint8_t>(minute);
  local.second = static_cast<uint8_t>(second);
  if (local.day > daysInMonth(local.year, local.month)) {
    return false;
  }
  return true;
}

static bool parseIso8601Utc(const char* iso, DateTimeParts &utcOut, uint32_t &epochOut) {
  DateTimeParts local{};
  int32_t offsetSeconds = 0;
  if (!parseIso8601Components(iso, local, offsetSeconds)) {
    return false;
  }
  uint32_t localEpoch = dateToUnix(local);
  int64_t adjusted = static_cast<int64_t>(localEpoch) - static_cast<int64_t>(offsetSeconds);
  if (adjusted < 0) {
    return false;
  }
  epochOut = static_cast<uint32_t>(adjusted);
  unixToDate(epochOut, utcOut);
  return true;
}

struct NexNumberWaitCtx {
  volatile bool done;
  bool ok;
  uint32_t value;
};

static void nexBlockingNumberCb(const char* , long v, void* ctxVoid) {
  NexNumberWaitCtx* ctx = static_cast<NexNumberWaitCtx*>(ctxVoid);
  if (!ctx) {
    return;
  }
  ctx->value = static_cast<uint32_t>(v);
  ctx->ok = true;
  ctx->done = true;
}

static bool nexSyncGetNumber(const char* expr, uint32_t &outValue, unsigned long timeoutMs = RTC_QUERY_TIMEOUT_MS) {
  if (!expr) {
    return false;
  }
  NexNumberWaitCtx ctx{};
  ctx.done = false;
  ctx.ok = false;
  ctx.value = 0u;
  if (!nexGetNumberQ(expr, nexBlockingNumberCb, &ctx)) {
    return false;
  }
  unsigned long start = millis();
  while (!ctx.done) {
    pollNextion();
    getq_startNextIfIdle();
    if ((millis() - start) > timeoutMs) {
      break;
    }
    delay(1);
  }
  if (!ctx.done || !ctx.ok) {
    g_qActive = false;
    g_qHead = 0;
    g_qTail = 0;
    g_qCount = 0;
    while (NEXTION_PORT.available()) {
      NEXTION_PORT.read();
    }
    return false;
  }
  outValue = ctx.value;
  return true;
}

static bool nexRtcRead(DateTimeParts &out) {
  uint32_t val = 0u;
  if (!nexSyncGetNumber("rtc0", val)) return false;
  out.year = static_cast<uint16_t>(val);
  if (!nexSyncGetNumber("rtc1", val)) return false;
  out.month = static_cast<uint8_t>(val);
  if (!nexSyncGetNumber("rtc2", val)) return false;
  out.day = static_cast<uint8_t>(val);
  if (!nexSyncGetNumber("rtc3", val)) return false;
  out.hour = static_cast<uint8_t>(val);
  if (!nexSyncGetNumber("rtc4", val)) return false;
  out.minute = static_cast<uint8_t>(val);
  if (!nexSyncGetNumber("rtc5", val)) return false;
  out.second = static_cast<uint8_t>(val);

  if (out.month < 1u || out.month > 12u) return false;
  if (out.day < 1u || out.day > daysInMonth(out.year, out.month)) return false;
  if (out.hour > 23u || out.minute > 59u || out.second > 59u) return false;
  return true;
}

static void nexRtcSet(const DateTimeParts &dt) {
  char cmd[24];
  snprintf(cmd, sizeof(cmd), "rtc0=%u", static_cast<unsigned>(dt.year));
  nexSendCmd(cmd);
  snprintf(cmd, sizeof(cmd), "rtc1=%u", static_cast<unsigned>(dt.month));
  nexSendCmd(cmd);
  snprintf(cmd, sizeof(cmd), "rtc2=%u", static_cast<unsigned>(dt.day));
  nexSendCmd(cmd);
  snprintf(cmd, sizeof(cmd), "rtc3=%u", static_cast<unsigned>(dt.hour));
  nexSendCmd(cmd);
  snprintf(cmd, sizeof(cmd), "rtc4=%u", static_cast<unsigned>(dt.minute));
  nexSendCmd(cmd);
  snprintf(cmd, sizeof(cmd), "rtc5=%u", static_cast<unsigned>(dt.second));
  nexSendCmd(cmd);
}

static bool rtc_readTime(RTCTime &t) {
  DateTimeParts parts{};
  if (nexRtcRead(parts)) {
    uint32_t epoch = dateToUnix(parts);
    g_lastKnownEpoch = epoch;
    g_lastKnownEpochMillis = millis();
    g_timeInitialized = true;

    t.year = (parts.year >= 2000u) ? static_cast<uint8_t>(parts.year - 2000u) : static_cast<uint8_t>(parts.year);
    t.month = parts.month;
    t.day = parts.day;
    t.hour = parts.hour;
    t.minute = parts.minute;
    t.second = parts.second;
    return true;
  }

  if (g_timeInitialized) {
    unsigned long elapsedMs = millis() - g_lastKnownEpochMillis;
    uint32_t deltaSec = elapsedMs / 1000u;
    if (deltaSec > 0u) {
      g_lastKnownEpoch += deltaSec;
      g_lastKnownEpochMillis += static_cast<unsigned long>(deltaSec) * 1000u;
    }
    DateTimeParts fallback;
    unixToDate(g_lastKnownEpoch, fallback);
    t.year = (fallback.year >= 2000u) ? static_cast<uint8_t>(fallback.year - 2000u) : static_cast<uint8_t>(fallback.year);
    t.month = fallback.month;
    t.day = fallback.day;
    t.hour = fallback.hour;
    t.minute = fallback.minute;
    t.second = fallback.second;
    return true;
  }

  unsigned long sec = millis() / 1000UL;
  t.year = 0u;
  t.month = 0u;
  t.day = 0u;
  t.second = sec % 60UL;
  t.minute = (sec / 60UL) % 60UL;
  t.hour = (sec / 3600UL) % 24UL;
  return false;
}

static void generateIso8601Timestamp(char* out, size_t outSize) {
  if (!out || outSize < 20) return;
  
  RTCTime rtc;
  if (!rtc_readTime(rtc)) {
    
    unsigned long sec = millis() / 1000UL;
    rtc.year = 25;
    rtc.month = 1;
    rtc.day = 1;
    rtc.hour = (sec / 3600UL) % 24UL;
    rtc.minute = (sec / 60UL) % 60UL;
    rtc.second = sec % 60UL;
  }

  snprintf(out, outSize, "20%02u-%02u-%02uT%02u:%02u:%02u.000Z",
           rtc.year, rtc.month, rtc.day,
           rtc.hour, rtc.minute, rtc.second);
}

static float loadcell_read() {
  if (g_testMode) {
    PC_PORT.print(F("[LOADCELL] TEST MODE - Current: "));
    PC_PORT.print(g_currentWeight);
    PC_PORT.println(F("g"));
    return g_currentWeight;
  } else {
    
    if (g_loadcell.is_ready()) {
      long raw = g_loadcell.read_average(10);
      
      // Apply container offset (subtract container weight from raw reading)
      long adjusted_raw = raw - g_containerOffset;
      
      PC_PORT.print(F("[LOADCELL] Raw: "));
      PC_PORT.print(raw);
      if (g_containerOffset != 0) {
        PC_PORT.print(F(" (offset: "));
        PC_PORT.print(g_containerOffset);
        PC_PORT.print(F(" → adjusted: "));
        PC_PORT.print(adjusted_raw);
        PC_PORT.print(F(")"));
      }

      float y = g_loadcell.get_units(LOADCELL_AVERAGE_READS);
      float rawGrams = y * 68.0272f;
      
      // Apply low-weight scaling correction
      float scaledGrams = scaleWeight(rawGrams);

      // g_containerOffset is already applied in HX711 via set_offset()
      // So scaledGrams already excludes container weight
      // Test weight = scaled weight (container already excluded)
      g_testWeight = max(0.0f, scaledGrams);

      // Total weight including container (for Page 1 t12 display)
      g_totalWeight = max(0.0f, scaledGrams);
      
      PC_PORT.print(F(" | Units: "));
      PC_PORT.print(y, 3);
      PC_PORT.print(F(" | RawWeight: "));
      PC_PORT.print(rawGrams, 2);
      PC_PORT.print(F("g → "));
      PC_PORT.print(scaledGrams, 2);
      PC_PORT.print(F("g"));
      
      // Apply noise filtering: ignore changes < 20g
      float delta = scaledGrams - g_lastRawWeight;

      // Update stable weight logic:
      // - If first reading (stableWeight == 0), initialize it
      // - If motor NOT running and weight decreased from cycle start = moisture loss (accept)
      // - If motor stopped, only update if change > 20g threshold
      // - Clamp negative weights to 0

      if (g_stableWeight == 0.0f && g_lastRawWeight == 0.0f) {
        // First reading - initialize (ignore if < 20g noise)
        if (scaledGrams >= LOADCELL_NOISE_THRESHOLD_G) {
          g_stableWeight = scaledGrams;
        } else {
          g_stableWeight = 0.0f;
        }
        PC_PORT.print(F(" | Stable: "));
        PC_PORT.print(g_stableWeight, 2);
        PC_PORT.print(F("g [INIT] | Test: "));
        PC_PORT.print(g_testWeight, 2);
        PC_PORT.println(F("g"));
      } else if (fabs(delta) < LOADCELL_NOISE_THRESHOLD_G) {
        // Change is small - keep stable weight (noise)
        PC_PORT.print(F(" | Stable: "));
        PC_PORT.print(g_stableWeight, 2);
        PC_PORT.print(F("g [NOISE] | Test: "));
        PC_PORT.print(g_testWeight, 2);
        PC_PORT.println(F("g"));
      } else if (g_motorState == MOTOR_STOPPED && g_cycleStartWeight > 0.0f && scaledGrams < g_cycleStartWeight) {
        // Motor stopped, but weight decreased from cycle start = moisture loss (accept)
        g_stableWeight = scaledGrams;
        // Clamp to 0 if negative
        if (g_stableWeight < 0.0f) {
          g_stableWeight = 0.0f;
        }
        PC_PORT.print(F(" | Stable: "));
        PC_PORT.print(g_stableWeight, 2);
        PC_PORT.print(F("g [MOISTURE-] CycleStart:"));
        PC_PORT.print(g_cycleStartWeight, 2);
        PC_PORT.print(F("g | Test: "));
        PC_PORT.print(g_testWeight, 2);
        PC_PORT.println(F("g"));
      } else if (delta > LOADCELL_NOISE_THRESHOLD_G) {
        // Weight increased significantly - update (food added)
        g_stableWeight = scaledGrams;
        // Clamp to 0 if negative
        if (g_stableWeight < 0.0f) {
          g_stableWeight = 0.0f;
        }
        PC_PORT.print(F(" | Stable: "));
        PC_PORT.print(g_stableWeight, 2);
        PC_PORT.print(F("g [ADDED+] | Test: "));
        PC_PORT.print(g_testWeight, 2);
        PC_PORT.println(F("g"));
      } else if (delta < -LOADCELL_NOISE_THRESHOLD_G) {
        // Weight decreased significantly - update (but check if motor was running)
        g_stableWeight = scaledGrams;
        // Clamp to 0 if negative
        if (g_stableWeight < 0.0f) {
          g_stableWeight = 0.0f;
        }
        PC_PORT.print(F(" | Stable: "));
        PC_PORT.print(g_stableWeight, 2);
        PC_PORT.print(F("g [DECREASED-] | Test: "));
        PC_PORT.print(g_testWeight, 2);
        PC_PORT.println(F("g"));
      } else {
        // Small decrease while motor stopped - keep stable (prevent drift)
        PC_PORT.print(F(" | Stable: "));
        PC_PORT.print(g_stableWeight, 2);
        PC_PORT.print(F("g [HELD] | Test: "));
        PC_PORT.print(g_testWeight, 2);
        PC_PORT.println(F("g"));
      }
      
      g_lastRawWeight = scaledGrams;
      return g_stableWeight;
    } else {
      PC_PORT.println(F("[LoadCell] NOT READY"));
      return 0.0f;
    }
  }
}

static void loadcell_tare() {
  if (g_testMode) {
    PC_PORT.println(F("[LoadCell] TARE - Test mode"));
    g_loadCellZero = 0.0f;
    g_previousWeight = 0.0f;
    g_currentWeight = 0.0f;
    g_stableWeight = 0.0f;
    g_testWeight = 0.0f;
    g_totalWeight = 0.0f;
    g_lastRawWeight = 0.0f;
    g_foodCount = 0;
    g_testMeasureCount = 0;

  } else {
    PC_PORT.print(F("[LoadCell] TARE - Zeroing..."));
    g_loadcell.set_scale();
    g_loadcell.tare(15);
    g_loadcell.set_scale(LOADCELL_CALIB_FACTOR);

    // Don't reset g_containerOffset - keep EEPROM value
    g_loadCellZero = 0.0f;
    g_previousWeight = 0.0f;
    g_currentWeight = 0.0f;
    g_stableWeight = 0.0f;
    g_testWeight = 0.0f;
    g_totalWeight = 0.0f;
    g_lastRawWeight = 0.0f;
    g_foodCount = 0;
    g_testMeasureCount = 0;
    PC_PORT.println(F(" Done!"));

  }
}

// EEPROM: Save container offset
static void eeprom_saveContainerOffset(long offset) {
  // Write magic number
  EEPROM.put(EEPROM_ADDR_MAGIC, (uint16_t)EEPROM_MAGIC_NUMBER);
  // Write container offset
  EEPROM.put(EEPROM_ADDR_CONTAINER, offset);
  PC_PORT.print(F("[EEPROM] Saved container offset: "));
  PC_PORT.println(offset);
}

// EEPROM: Load container offset
static bool eeprom_loadContainerOffset(long &offset) {
  uint16_t magic = 0;
  EEPROM.get(EEPROM_ADDR_MAGIC, magic);
  
  if (magic != EEPROM_MAGIC_NUMBER) {
    PC_PORT.println(F("[EEPROM] No valid container offset (magic mismatch)"));
    return false;
  }
  
  EEPROM.get(EEPROM_ADDR_CONTAINER, offset);
  PC_PORT.print(F("[EEPROM] Loaded container offset: "));
  PC_PORT.println(offset);
  return true;
}

// Set container tare (빈 통을 올려놓고 영점 설정)
static void loadcell_setContainerTare() {
  if (g_testMode) {
    PC_PORT.println(F("[LoadCell] Container TARE - Test mode (skipped)"));
    return;
  }
  
  PC_PORT.println(F("[LoadCell] Container TARE - Reading container weight..."));
  
  // Read RAW HX711 value (15 averages for accuracy)
  g_loadcell.set_scale();  // Temporarily disable scale
  long rawContainer = g_loadcell.read_average(15);
  g_loadcell.set_scale(LOADCELL_CALIB_FACTOR);  // Re-enable scale
  
  g_containerOffset = rawContainer;
  
  // Save to EEPROM
  eeprom_saveContainerOffset(g_containerOffset);
  
  PC_PORT.print(F("[LoadCell] RAW offset saved to EEPROM: "));
  PC_PORT.println(g_containerOffset);
  
  // Now perform hardware tare (same as boot)
  PC_PORT.print(F("[LoadCell] Performing hardware TARE..."));
  g_loadcell.set_scale();           
  g_loadcell.tare(15);              
  g_loadcell.set_scale(LOADCELL_CALIB_FACTOR);
  
  // Reset all weight variables
  g_loadCellZero = 0.0f;
  g_previousWeight = 0.0f;
  g_currentWeight = 0.0f;
  g_stableWeight = 0.0f;
  g_testWeight = 0.0f;
  g_lastRawWeight = 0.0f;
  g_foodCount = 0;
  g_testMeasureCount = 0;
  
  PC_PORT.println(F(" Done! Container TARE complete."));
  
  // 영점 조정 완료 알림
  buzzer_beep(150);
}

static void lidServo_attachIfNeeded() {
  if (!g_lidServoAttached) {
    
    g_lidServo.attach(LID_SERVO_PIN, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US);
    g_lidServoAttached = true;
  }
}

static void lidServo_detach() {
  if (g_lidServoAttached) {
    g_lidServo.detach();
    g_lidServoAttached = false;

  }
}

// ==================== Buzzer ====================
static void buzzer_beep(uint16_t durationMs) {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, HIGH);
  delay(durationMs);
  digitalWrite(BUZZER_PIN, LOW);
}

static void buzzer_setupComplete() {
  // Short beep: 100ms ON
  buzzer_beep(100);
}

static void lidServo_smoothMove(int fromDeg, int toDeg) {
  if (fromDeg == toDeg) {
    g_lidServo.write(toDeg);
    g_lidServoAngle = toDeg;
    delay(SERVO_HOLD_TIME_MS); 
    return;
  }
  
  int dir = (toDeg > fromDeg) ? 1 : -1;
  for (int a = fromDeg; a != toDeg; a += dir * SERVO_STEP_DEG) {
    g_lidServo.write(a);
    delay(SERVO_STEP_DELAY_MS);
  }

  g_lidServo.write(toDeg);
  g_lidServoAngle = toDeg;
  delay(SERVO_HOLD_TIME_MS); 
}

static void lidServo_writeAngle(int angle) {
  angle = constrain(angle, 0, 180);
  lidServo_attachIfNeeded();
  if (g_lidServoAngle != angle) {
    int currentAngle = (g_lidServoAngle < 0) ? angle : g_lidServoAngle;
    lidServo_smoothMove(currentAngle, angle);
  }
}

static void lidServo_open() {
  lidServo_writeAngle(LID_SERVO_OPEN_ANGLE);
  g_lidIsOpen = true;
}

static void lidServo_close() {
  lidServo_writeAngle(LID_SERVO_CLOSED_ANGLE);
  g_lidIsOpen = false;

  delay(500); 
  lidServo_detach();
}

static void lidServo_init() {
  lidServo_attachIfNeeded();
  
  g_lidServo.write(LID_SERVO_CLOSED_ANGLE);
  g_lidServoAngle = LID_SERVO_CLOSED_ANGLE;
  delay(3000); 
  g_lidIsOpen = false;

  lidServo_detach();
}

#define RS485_SERIAL      Serial1
#define RS485_BAUD        57600
#define RS485_DE_RE_PIN   5

static const uint8_t RS485_SOF0 = 0xAA;
static const uint8_t RS485_SOF1 = 0x55;
static const uint16_t RS485_TURNAROUND_US = 250;
static const uint16_t RS485_COMMAND_INTERVAL_MS = 1000;
static const size_t RS485_RX_PAYLOAD_MAX = 64;
static const uint8_t SEQ_WINDOW_SIZE = 16;

// Nano V2: 아래 enum들은 더 이상 사용되지 않음 (Nano가 자체 relay 제어)
/*
enum RelaySlot : uint8_t {
  RELAY_SLOT_MOTOR = 0,
  RELAY_SLOT_HEATER,
  RELAY_SLOT_PAD_HEATER,
  RELAY_SLOT_FAN,
  RELAY_SLOT_UV,
  RELAY_SLOT_COUNT
};

enum RelayIntentReason : uint8_t {
  RELAY_REASON_IDLE    = 0x00,
  RELAY_REASON_PROCESS = 0x01,
  RELAY_REASON_MANUAL  = 0x02,
  RELAY_REASON_SAFETY  = 0x03,
  RELAY_REASON_DIAG    = 0x04
};

static const uint8_t RELAY_STATE_ON_BIT = 0x80;
static const uint8_t RELAY_REASON_MASK  = 0x0F;
*/

enum Rs485FrameType : uint8_t {
  RS485_TYPE_COMMAND = 0x10,
  RS485_TYPE_STATUS  = 0x81
};

// 새 명령 타입 (Nano V2 프로토콜)
enum CommandType : uint8_t {
  CMD_TIME_SYNC = 0x01,  // Unix time 동기화
  CMD_START     = 0x02,  // 모터 시작 (durationMs 포함)
  CMD_STOP      = 0x03,  // 모터 중지
  CMD_ADD_TIME  = 0x04,  // 모터 시간 추가 (addMs 포함)
  CMD_ALL_OFF   = 0x05   // 긴급: 모든 릴레이 끄기
};

// 시간 동기화 명령 (4 bytes)
struct __attribute__((packed)) CmdTimeSync {
  uint32_t unixTimeSeconds;
};

// 모터 시작 명령 (4 bytes)
struct __attribute__((packed)) CmdStart {
  uint32_t durationMs;
};

// 모터 중지 명령 (0 bytes)
// No payload

// 시간 추가 명령 (4 bytes)
struct __attribute__((packed)) CmdAddTime {
  uint32_t addMs;
};

// 통합 명령 페이로드 (최대 5 bytes: 1 type + 4 data)
struct __attribute__((packed)) MegaCommandPayload {
  uint8_t commandType;  // CommandType enum
  union {
    CmdTimeSync timeSync;
    CmdStart start;
    CmdAddTime addTime;
    uint8_t raw[4];  // 최대 4 bytes
  };
};

// Nano V2 상태 페이로드 (15 bytes)
struct __attribute__((packed)) NanoStatusPayload {
  uint8_t motorRunning;      // 0 = OFF, 1 = ON
  uint32_t motorRemainingMs; // 남은 시간 (밀리초)
  uint8_t padHeaterTemp;     // PadHeater NTC 온도 (0-255°C)
  uint8_t heaterTemp;        // Heater NTC 온도 (0-255°C)
  uint8_t relayStateMask;    // Bit0=motor, Bit1=heater, Bit2=padheater, Bit3=fan, Bit4=UV
  uint16_t faultFlags;       // 에러 플래그
  uint32_t uptimeMs;         // Nano 가동 시간
  uint8_t padding;           // 정렬용 (1 byte)
};

struct NanoStatus {
  uint8_t motorRunning;      // 0 = OFF, 1 = ON
  uint32_t motorRemainingMs; // 남은 시간
  uint8_t padHeaterTemp;     // PadHeater NTC 온도
  uint8_t heaterTemp;        // Heater NTC 온도
  uint8_t relayStateMask;    // Relay 상태 비트마스크
  uint16_t faultFlags;       // 에러 플래그
  unsigned long lastRxMillis;// 마지막 수신 시각
};

static NanoStatus g_nanoStatus = {};
static bool g_rs485Ready = false;
static uint8_t g_rs485TxSeq = 0;
static unsigned long g_lastCommandSendMs = 0;
static unsigned long g_lastTimeSyncMs = 0;  // 마지막 TIME_SYNC 전송 시각

static uint8_t g_rs485RxState = 0;
static uint8_t g_rs485RxLen = 0;
static uint8_t g_rs485RxType = 0;
static uint8_t g_rs485RxSeq = 0;
static uint8_t g_rs485RxPayload[RS485_RX_PAYLOAD_MAX];
static uint8_t g_rs485RxIndex = 0;
static uint8_t g_rs485ExpectedRxSeq = 0;
static uint32_t g_rs485RxPacketCount = 0;
static uint32_t g_rs485CrcErrorCount = 0;
static uint32_t g_rs485SeqErrorCount = 0;

static inline void rs485EnterTransmitMode() { digitalWrite(RS485_DE_RE_PIN, HIGH); }
static inline void rs485EnterReceiveMode()  { digitalWrite(RS485_DE_RE_PIN, LOW); }

// CRC-8 polynomial: 0x07 (matching .bak version)
static uint8_t rs485_crc8(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0x00;  // Init value 0x00 (matching .bak, was 0xFF)
  for (uint8_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; ++j) {
      if (crc & 0x80) {
        crc = (crc << 1) ^ 0x07;  // Polynomial 0x07 (matching .bak, was 0x31)
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

static uint8_t rs485_computeFrameCrc(uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len) {
  uint8_t header[2] = {type, seq};
  uint8_t crc = rs485_crc8(header, 2);
  if (len > 0 && payload != nullptr) {
    for (uint8_t i = 0; i < len; ++i) {
      crc ^= payload[i];
      for (uint8_t j = 0; j < 8; ++j) {
        if (crc & 0x80) {
          crc = (crc << 1) ^ 0x07;  // Consistent 0x07 (matching .bak)
        } else {
          crc <<= 1;
        }
      }
    }
  }
  return crc;
}

static bool rs485_isSeqValid(uint8_t received) {
  uint8_t diff = (received - g_rs485ExpectedRxSeq) & 0xFF;
  return diff < SEQ_WINDOW_SIZE;
}

static uint32_t rs485_nowUnix() {
  if (g_timeInitialized) {
    unsigned long elapsedMs = millis() - g_lastKnownEpochMillis;
    return g_lastKnownEpoch + (elapsedMs / 1000UL);
  }
  if (g_lastKnownEpoch != 0u) {
    return g_lastKnownEpoch;
  }
  return millis() / 1000UL;
}

// ========== 새 명령 전송 함수 ==========

static void rs485_sendTimeSync() {
  MegaCommandPayload cmd;
  cmd.commandType = CMD_TIME_SYNC;
  cmd.timeSync.unixTimeSeconds = rs485_nowUnix();
  
  rs485_sendFrame(RS485_TYPE_COMMAND,
                  reinterpret_cast<const uint8_t*>(&cmd),
                  sizeof(cmd));
  g_lastTimeSyncMs = millis();
  
  PC_PORT.print(F("[RS485] CMD_TIME_SYNC sent: "));
  PC_PORT.println(cmd.timeSync.unixTimeSeconds);
}

static void rs485_sendStart(uint32_t durationMs) {
  MegaCommandPayload cmd;
  cmd.commandType = CMD_START;
  cmd.start.durationMs = durationMs;
  
  rs485_sendFrame(RS485_TYPE_COMMAND,
                  reinterpret_cast<const uint8_t*>(&cmd),
                  sizeof(cmd));
  
  PC_PORT.print(F("[RS485] CMD_START sent: "));
  PC_PORT.print(durationMs);
  PC_PORT.println(F("ms"));
}

static void rs485_sendStop() {
  MegaCommandPayload cmd;
  cmd.commandType = CMD_STOP;
  
  rs485_sendFrame(RS485_TYPE_COMMAND,
                  reinterpret_cast<const uint8_t*>(&cmd),
                  sizeof(cmd));  // 전체 페이로드 전송 (5 bytes)
  
  PC_PORT.println(F("[RS485] CMD_STOP sent"));
}

static void rs485_sendAddTime(uint32_t addMs) {
  MegaCommandPayload cmd;
  cmd.commandType = CMD_ADD_TIME;
  cmd.addTime.addMs = addMs;
  
  rs485_sendFrame(RS485_TYPE_COMMAND,
                  reinterpret_cast<const uint8_t*>(&cmd),
                  sizeof(cmd));
  
  PC_PORT.print(F("[RS485] CMD_ADD_TIME sent: "));
  PC_PORT.print(addMs);
  PC_PORT.println(F("ms"));
}

static void rs485_sendAllOff() {
  MegaCommandPayload cmd;
  cmd.commandType = CMD_ALL_OFF;
  
  rs485_sendFrame(RS485_TYPE_COMMAND,
                  reinterpret_cast<const uint8_t*>(&cmd),
                  sizeof(cmd));  // 전체 페이로드 전송 (5 bytes)
  
  PC_PORT.println(F("[RS485] CMD_ALL_OFF sent (Emergency)"));
}

// ========== 기존 함수 삭제/대체 ==========

static void rs485_handleStatusFrame(const uint8_t* data, uint8_t len) {
  if (len != sizeof(NanoStatusPayload)) {
    PC_PORT.print(F("[RS485] Invalid status frame length: "));
    PC_PORT.print(len);
    PC_PORT.print(F(" (expected "));
    PC_PORT.print(sizeof(NanoStatusPayload));
    PC_PORT.println(F(")"));
    return;
  }
  NanoStatusPayload payload;
  memcpy(&payload, data, sizeof(payload));

  // Update Nano status
  g_nanoStatus.motorRunning = payload.motorRunning;
  g_nanoStatus.motorRemainingMs = payload.motorRemainingMs;
  g_nanoStatus.padHeaterTemp = payload.padHeaterTemp;
  g_nanoStatus.heaterTemp = payload.heaterTemp;
  g_nanoStatus.relayStateMask = payload.relayStateMask;
  g_nanoStatus.faultFlags = payload.faultFlags;
  g_nanoStatus.lastRxMillis = millis();
  
  // Update current temp for display/logging (use higher temperature)
  uint8_t maxTemp = max(payload.padHeaterTemp, payload.heaterTemp);
  uint8_t prevTemp = g_currentTemp;
  g_currentTemp = maxTemp;
  
  // Debug temperature change - DISABLED (too noisy)
  // if (prevTemp != g_currentTemp) {
  //   PC_PORT.print(F("[TEMP] Updated: "));
  //   PC_PORT.print(prevTemp);
  //   PC_PORT.print(F("°C -> "));
  //   PC_PORT.print(g_currentTemp);
  //   PC_PORT.print(F("°C (PadHeater:"));
  //   PC_PORT.print(payload.padHeaterTemp);
  //   PC_PORT.print(F("°C, Heater:"));
  //   PC_PORT.print(payload.heaterTemp);
  //   PC_PORT.println(F("°C)"));
  // }
  
  // Periodic sensor status (every 10 seconds)
  static unsigned long lastSensorDebug = 0;
  unsigned long now = millis();
  if (now - lastSensorDebug > 10000) {
    PC_PORT.print(F("[STATUS] Motor:"));
    PC_PORT.print(payload.motorRunning ? F("ON") : F("OFF"));
    PC_PORT.print(F(" | Remain:"));
    PC_PORT.print(payload.motorRemainingMs);
    PC_PORT.print(F("ms | PadTemp:"));
    PC_PORT.print(payload.padHeaterTemp);
    PC_PORT.print(F("°C | HeaterTemp:"));
    PC_PORT.print(payload.heaterTemp);
    PC_PORT.print(F("°C | Relays:0x"));
    PC_PORT.print(payload.relayStateMask, HEX);
    PC_PORT.print(F(" | Faults:0x"));
    PC_PORT.println(payload.faultFlags, HEX);
    lastSensorDebug = now;
  }
}

static void rs485_dispatchFrame(uint8_t type, uint8_t seq, const uint8_t* payload, uint8_t len) {
  g_rs485RxPacketCount++;

  // SEQ validation
  if (!rs485_isSeqValid(seq)) {
    g_rs485SeqErrorCount++;
    PC_PORT.print(F("[RS485] SEQ error! Received:"));
    PC_PORT.print(seq);
    PC_PORT.print(F(" Expected:"));
    PC_PORT.println(g_rs485ExpectedRxSeq);
  }
  g_rs485ExpectedRxSeq = seq + 1;

  switch (type) {
    case RS485_TYPE_STATUS:
      rs485_handleStatusFrame(payload, len);
      break;
    default:
      PC_PORT.print(F("[RS485] Unknown frame type: 0x"));
      PC_PORT.println(type, HEX);
      break;
  }
}

static void rs485_sendFrame(uint8_t type, const uint8_t* payload, uint8_t len) {
  if (!g_rs485Ready || len > RS485_RX_PAYLOAD_MAX) return;

  uint8_t crc = rs485_computeFrameCrc(type, g_rs485TxSeq, payload, len);

  PC_PORT.print(F("[RS485] TX: Type=0x"));
  PC_PORT.print(type, HEX);
  PC_PORT.print(F(" Len="));
  PC_PORT.print(len);
  PC_PORT.print(F(" Seq="));
  PC_PORT.print(g_rs485TxSeq);
  PC_PORT.print(F(" CRC=0x"));
  if (crc < 0x10) PC_PORT.print('0');
  PC_PORT.println(crc, HEX);

  rs485EnterTransmitMode();
  delayMicroseconds(RS485_TURNAROUND_US);
  RS485_SERIAL.write(RS485_SOF0);
  RS485_SERIAL.write(RS485_SOF1);
  RS485_SERIAL.write(len);
  RS485_SERIAL.write(type);
  RS485_SERIAL.write(g_rs485TxSeq);
  if (len > 0) {
    RS485_SERIAL.write(payload, len);
  }
  RS485_SERIAL.write(crc);
  RS485_SERIAL.flush();
  rs485EnterReceiveMode();
  g_rs485TxSeq++;
}

// 구 rs485_publishState 함수 삭제됨 - Nano V2는 자율 제어, 명령만 전송

static void rs485_poll() {
  if (!g_rs485Ready) return;
  while (RS485_SERIAL.available()) {
    uint8_t b = static_cast<uint8_t>(RS485_SERIAL.read());
    switch (g_rs485RxState) {
      case 0:
        g_rs485RxState = (b == RS485_SOF0) ? 1 : 0;
        break;
      case 1:
        if (b == RS485_SOF1) {
          g_rs485RxState = 2;
        } else if (b != RS485_SOF0) {
          g_rs485RxState = 0;
        }
        break;
      case 2:
        g_rs485RxLen = b;
        g_rs485RxIndex = 0;
        g_rs485RxState = 3;
        break;
      case 3:
        g_rs485RxType = b;
        g_rs485RxState = 4;
        break;
      case 4:
        g_rs485RxSeq = b;
        g_rs485RxState = (g_rs485RxLen > 0) ? 5 : 6;
        break;
      case 5:
        if (g_rs485RxIndex < RS485_RX_PAYLOAD_MAX) {
          g_rs485RxPayload[g_rs485RxIndex++] = b;
        } else {
          g_rs485RxIndex++;
        }
        if (g_rs485RxIndex >= g_rs485RxLen) {
          g_rs485RxState = 6;
        }
        break;
      case 6: {
        bool lengthOk = (g_rs485RxLen <= RS485_RX_PAYLOAD_MAX);
        if (lengthOk) {
          uint8_t expectedCrc = rs485_computeFrameCrc(g_rs485RxType, g_rs485RxSeq,
                                                       g_rs485RxPayload, g_rs485RxLen);
          if (expectedCrc == b) {
            // PC_PORT.print(F("[RS485] RX OK: Type=0x"));
            // PC_PORT.print(g_rs485RxType, HEX);
            // PC_PORT.print(F(" Len="));
            // PC_PORT.print(g_rs485RxLen);
            // PC_PORT.print(F(" Seq="));
            // PC_PORT.println(g_rs485RxSeq);
            rs485_dispatchFrame(g_rs485RxType, g_rs485RxSeq, g_rs485RxPayload, g_rs485RxLen);
          } else {
            g_rs485CrcErrorCount++;
            // Silently ignore CRC errors (RS485 noise is normal)
            // PC_PORT.print(F("[RS485] CRC error! Expected:0x"));
            // if (expectedCrc < 0x10) PC_PORT.print('0');
            // PC_PORT.print(expectedCrc, HEX);
            // PC_PORT.print(F(" Got:0x"));
            // if (b < 0x10) PC_PORT.print('0');
            // PC_PORT.println(b, HEX);
            
            // If received byte is SOF0, likely next frame already started
            if (b == RS485_SOF0) {
              g_rs485RxState = 1;  // Resync to SOF1 state
              break;
            }
          }
        } else {
          PC_PORT.print(F("[RS485] Length overflow: "));
          PC_PORT.println(g_rs485RxLen);
        }
        g_rs485RxState = 0;
        break;
      }
    }
  }
}

static void rs485_init() {
  pinMode(RS485_DE_RE_PIN, OUTPUT);
  rs485EnterReceiveMode();
  RS485_SERIAL.begin(RS485_BAUD);
  while (RS485_SERIAL.available()) RS485_SERIAL.read();
  g_rs485Ready = true;
  // Nano V2: 삭제된 변수들 제거
  g_nanoStatus = {};
  g_rs485TxSeq = 0;
  g_lastCommandSendMs = millis();
  g_lastTimeSyncMs = 0;  // TIME_SYNC 타이머 초기화
}

static void motor_applyRelay(bool turnOn) {
  // Nano V2: Relay 제어 삭제, START/STOP 명령으로 대체
  // 이 함수는 더 이상 직접 relay를 제어하지 않음
}

static void motor_hw_start() {
  // Nano에 START 명령 전송 (duration은 process_measured에서 계산)
  // 실제 duration은 motor_start()에서 설정
  PC_PORT.println(F("[MOTOR_HW] START command will be sent by motor_start()"));
}

static void motor_hw_stop() {
  // Nano에 STOP 명령 전송
  rs485_sendStop();
  PC_PORT.println(F("[MOTOR_HW] STOP command sent to Nano"));
}

static void motor_cycleEnterPhase(bool onPhase) {
  // Nano V2: 사이클 관리 삭제 (Nano가 자체 관리)
  // Mega는 더 이상 ON/OFF 사이클을 관리하지 않음
}

static void heater_control() {
  // Nano V2: 히터 제어 삭제 (Nano가 NTC 기반 자체 제어)
  // Mega는 더 이상 온도 기반 히터 제어를 하지 않음
  // 온도 표시만 업데이트
}

static void motor_start(uint32_t durationMs) {
  // 6시간 MAX 제한
  if (durationMs > MOTOR_MAX_DURATION_MS) {
    PC_PORT.print(F("[MOTOR] Duration limited to 6 hours (was "));
    PC_PORT.print(durationMs / 1000);
    PC_PORT.println(F("s)"));
    durationMs = MOTOR_MAX_DURATION_MS;
  }
  
  g_motorState = MOTOR_RUNNING;
  g_motorDurationMs = durationMs;  
  g_motorStartTime = millis();
  
  // Nano에 START 명령 전송 (Nano가 자체 사이클 관리)
  rs485_sendStart(durationMs);
  
  uint32_t totalSec = durationMs / 1000UL;
  char timeBuf[12];
  formatSecondsToHMS(totalSec, timeBuf, sizeof(timeBuf));
  PC_PORT.print(F("[MOTOR] START sent to Nano: "));
  PC_PORT.print(timeBuf);
  PC_PORT.print(F(" ("));
  PC_PORT.print(durationMs);
  PC_PORT.println(F("ms)"));
}

static void motor_stop() {
  g_motorState = MOTOR_STOPPED;
  g_motorDurationMs = 0;
  g_motorSavedMs = 0;  
  
  // Nano에 STOP 명령 전송
  motor_hw_stop();  // 내부에서 rs485_sendStop() 호출
  
  PC_PORT.println(F("[MOTOR] STOP sent to Nano"));
}

static void motor_resume() {
  if (g_motorSavedMs > 0) {
    motor_start(g_motorSavedMs);
    g_motorSavedMs = 0;  

  }
}

static void motor_pause() {
  if (g_motorState == MOTOR_RUNNING) {
    
    g_motorSavedMs = motor_getRemainingMs();
    
    g_motorState = MOTOR_STOPPED;
    motor_hw_stop();
    
    uint32_t savedSec = (g_motorSavedMs + 999UL) / 1000UL;
    char timeBuf[12];
    formatSecondsToHMS(savedSec, timeBuf, sizeof(timeBuf));

  }
}

static void motor_addTime(uint32_t additionalMs) {
  
  if (g_motorSavedMs > 0) {
    uint32_t totalTime = g_motorSavedMs + additionalMs;
    
    // 6시간 MAX 제한
    if (totalTime > MOTOR_MAX_DURATION_MS) {
      PC_PORT.print(F("[MOTOR_ADD] Total limited to 6 hours (was "));
      PC_PORT.print(totalTime / 1000);
      PC_PORT.println(F("s)"));
      totalTime = MOTOR_MAX_DURATION_MS;
    }
    
    g_motorSavedMs = 0;
    motor_start(totalTime);  // 내부에서 rs485_sendStart() 호출
    
    uint32_t totalSec = totalTime / 1000UL;
    char totalBuf[12];
    formatSecondsToHMS(totalSec, totalBuf, sizeof(totalBuf));
    PC_PORT.print(F("[MOTOR_ADD] Resumed with total: "));
    PC_PORT.println(totalBuf);
    return;
  }
  
  if (g_motorState == MOTOR_RUNNING) {
    // Nano에 ADD_TIME 명령 전송
    rs485_sendAddTime(additionalMs);
    
    // Mega 내부 상태도 업데이트 (표시용)
    unsigned long elapsed = millis() - g_motorStartTime;
    uint32_t remaining = 0;
    
    if (elapsed < g_motorDurationMs) {
      remaining = g_motorDurationMs - elapsed;
    }

    uint32_t newTotal = remaining + additionalMs;
    
    // 6시간 MAX 제한
    if (newTotal > MOTOR_MAX_DURATION_MS) {
      PC_PORT.print(F("[MOTOR_ADD] Total limited to 6 hours (was "));
      PC_PORT.print(newTotal / 1000);
      PC_PORT.println(F("s)"));
      newTotal = MOTOR_MAX_DURATION_MS;
    }
    
    g_motorDurationMs = newTotal;
    g_motorStartTime = millis();  
    
    uint32_t additionalSec = additionalMs / 1000UL;
    char addBuf[12];
    formatSecondsToHMS(additionalSec, addBuf, sizeof(addBuf));
    PC_PORT.print(F("[MOTOR_ADD] Added: "));
    PC_PORT.println(addBuf);
  } else {
    // 모터 정지 상태에서 추가 → START로 처리
    motor_start(additionalMs);
  }
}

static uint32_t motor_getRemainingMs() {
  
  if (g_motorSavedMs > 0) {
    return g_motorSavedMs;
  }
  
  if (g_motorState != MOTOR_RUNNING) {
    return 0;
  }
  
  unsigned long elapsed = millis() - g_motorStartTime;
  if (elapsed >= g_motorDurationMs) {
    return 0;
  }
  
  return g_motorDurationMs - elapsed;
}

static void motor_handleTimeout() {
  if (g_motorState != MOTOR_RUNNING) {
    return;
  }
  if (motor_getRemainingMs() > 0) {
    return;
  }

  // Send PROCESSING_COMPLETED event immediately before transitioning to IDLE
  if (g_lastDiagResult == DIAG_SUCCESS) {
    PC_PORT.println(F("[MOTOR_TIMEOUT] Sending PROCESSING_COMPLETED event"));
    backendPostSensorEvent("PROCESSING_COMPLETED");
  }

  motor_stop();

  // Reset cycle start weight (cycle ended)
  g_cycleStartWeight = 0.0f;
  PC_PORT.println(F("[CYCLE] End - reset start weight"));

  g_processState = STATE_IDLE;
  updateSensorStatus();
  sendJsonData("MOTOR_TIMEOUT", false);
}

static void motor_cycleService() {
  // Nano V2: 사이클 관리 삭제 (Nano가 60s ON/OFF 자체 관리)
  // Mega는 motor timeout만 확인
  if (g_motorState != MOTOR_RUNNING) {
    return;
  }
  motor_handleTimeout();
}

// Nano에 TIME_SYNC 주기적 전송 (60초마다)
static void rs485_periodicTimeSync() {
  if (!g_rs485Ready) return;
  
  unsigned long now = millis();
  if ((now - g_lastTimeSyncMs) >= 60000UL) {  // 60초마다
    rs485_sendTimeSync();
  }
}

static void formatSecondsToHMS(uint32_t totalSeconds, char* out, size_t outSize) {
  if (outSize == 0) {
    return;
  }
  uint32_t hours = totalSeconds / 3600UL;
  uint32_t minutes = (totalSeconds % 3600UL) / 60UL;
  uint32_t seconds = totalSeconds % 60UL;
  snprintf(out, outSize, "%02lu:%02lu:%02lu",
           static_cast<unsigned long>(hours),
           static_cast<unsigned long>(minutes),
           static_cast<unsigned long>(seconds));
}

static uint32_t weight_to_motor_time(float weightGrams) {
  // 100g -> 60분 (3600초)
  uint32_t calculatedMs = (uint32_t)((weightGrams / 100.0f) * 3600.0f * 1000.0f);
  
  // 6시간(21600000ms) MAX 제한 없음 - 계산된 시간 그대로 반환
  // 단, motor_addTime에서 total이 6시간을 초과하면 6시간으로 제한
  return calculatedMs;
}

static void sendJsonData(const char* eventType, bool captureFlag) {
  const char* evt = (eventType && eventType[0]) ? eventType : "UNKNOWN";
  uint32_t remainingMs = motor_getRemainingMs();
  uint32_t remainingSec = remainingMs / 1000UL;

  char weightBuf[16];
  dtostrf(g_currentWeight, 0, 1, weightBuf);
  char* weightTrim = weightBuf;
  while (*weightTrim == ' ') {
    weightTrim++;
  }

  char json[256];
  int written = snprintf(json, sizeof(json),
    "{\"eventType\":\"%s\",\"processState\":%d,\"motorState\":%d,"
    "\"currentWeight\":%s,\"foodCount\":%lu,\"captureEvent\":%d,"
    "\"motorRemainingMs\":%lu,\"motorRemainingSec\":%lu}",
    evt,
    static_cast<int>(g_processState),
    static_cast<int>(g_motorState),
    weightTrim,
    static_cast<unsigned long>(g_foodCount),
    captureFlag ? 1 : 0,
    static_cast<unsigned long>(remainingMs),
    static_cast<unsigned long>(remainingSec));

  if (written < 0 || written >= static_cast<int>(sizeof(json))) {
    json[sizeof(json) - 2] = '}';
    json[sizeof(json) - 1] = '\0';
  }

}

static bool syncTimeFromServer(bool initial) {
  if (g_lastDiagResult != DIAG_SUCCESS) {

    return false;
    syncTimeFromServer(false);
  }

  DateTimeParts utc{};
  uint32_t epoch = 0u;
  if (!backendFetchServerTime(utc, epoch)) {

    return false;
  }

  nexRtcSet(utc);
  g_lastKnownEpoch = epoch;
  g_lastKnownEpochMillis = millis();
  g_timeInitialized = true;

  g_rtcTime.year = (utc.year >= 2000u) ? static_cast<uint8_t>(utc.year - 2000u) : static_cast<uint8_t>(utc.year);
  g_rtcTime.month = utc.month;
  g_rtcTime.day = utc.day;
  g_rtcTime.hour = utc.hour;
  g_rtcTime.minute = utc.minute;
  g_rtcTime.second = utc.second;

  char buf[40];
  snprintf(buf, sizeof(buf), "%04u-%02u-%02u %02u:%02u:%02u",
           static_cast<unsigned>(utc.year),
           static_cast<unsigned>(utc.month),
           static_cast<unsigned>(utc.day),
           static_cast<unsigned>(utc.hour),
           static_cast<unsigned>(utc.minute),
           static_cast<unsigned>(utc.second));

  if (!uiHoldShouldDefer(UI_REFRESH_TIME)) {
    char timeBuf[32];
    snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u:%02u",
             static_cast<unsigned>(g_rtcTime.hour),
             static_cast<unsigned>(g_rtcTime.minute),
             static_cast<unsigned>(g_rtcTime.second));
    nexSetText("t1", timeBuf);
  }
  return true;
}

static void process_enterInput() {
  PC_PORT.println(F("[ENTER_INPUT] Starting process_enterInput()"));

  // Pause motor BEFORE opening lid (safety first)
  if (g_motorState == MOTOR_RUNNING) {
    motor_pause();
  }

  // Then open lid
  if (!g_lidIsOpen) {
    lidServo_open();
  }

  g_processState = STATE_INPUT;
  g_captureEvent = 1;

  sendJsonData("INPUT", true);

  g_processState = STATE_MEASURING;
  g_measuringStartTime = millis();
  g_testMeasureCount++;

  updateSensorStatus();

  PC_PORT.print(F("[ENTER_INPUT] State set to MEASURING, timeout in "));
  PC_PORT.print(MEASURING_TIMEOUT_MS / 1000);
  PC_PORT.println(F("s"));

  // 투입 버튼: 뚜껑 열림 완료 알림
  buzzer_beep(100);

  PC_PORT.println(F("[ENTER_INPUT] Completed process_enterInput()"));
}

static void process_measured() {

  if (g_lidIsOpen) {
    lidServo_close();
  }

  if (!uiHoldShouldDefer(UI_REFRESH_SENSOR)) {
    nexSetText("t2", "WAIT 3s");
  }
  delay(3000);

  float measuredWeight = loadcell_read();

  if (g_testMode) {
    if (g_testMeasureCount % 2 == 0) {
      g_currentWeight = g_previousWeight + 100.0f;
      // rs485_publishState 제거 - Nano V2는 자율 제어
    } else {
      g_currentWeight = g_previousWeight;
    }
  } else {
    g_currentWeight = measuredWeight - g_loadCellZero;
  }
  updateLoadCellDisplay();
  
  float weightDiff = g_currentWeight - g_previousWeight;

  PC_PORT.print(F("[START] PrevWeight: "));
  PC_PORT.print(g_previousWeight, 1);
  PC_PORT.print(F("g | CurWeight: "));
  PC_PORT.print(g_currentWeight, 1);
  PC_PORT.print(F("g | Added: "));
  PC_PORT.print(weightDiff, 1);
  PC_PORT.println(F("g"));

  // 작동 버튼: 3s 대기 + 무게 측정 완료 알림
  buzzer_beep(100);

  if (weightDiff > 5.0f) {
    
    g_foodCount++;
    g_captureEvent = 1;
    g_previousWeight = g_currentWeight;

    sendJsonData("MEASURED", true);

    // Send FOOD_INPUT_AFTER event and start processing
    if (g_lastDiagResult == DIAG_SUCCESS) {
      PC_PORT.println(F("[START] Sending FOOD_INPUT_AFTER event"));

      // Send unified sensor event
      backendPostSensorEvent("FOOD_INPUT_AFTER");

      // Trigger camera capture after food input
      backendPostCameraCapture("FOOD_INPUT_AFTER");
    }

    g_processState = STATE_MIXING;
    updateSensorStatus();

    uint32_t additionalTime = weight_to_motor_time(weightDiff);
    
    PC_PORT.print(F("[START] AddedTime: "));
    PC_PORT.print(additionalTime / 1000);
    PC_PORT.print(F("s ("));
    PC_PORT.print(weightDiff, 1);
    PC_PORT.println(F("g)"));
    motor_addTime(additionalTime);

    // Save current weight at cycle start for moisture loss detection
    g_cycleStartWeight = g_currentWeight;
    PC_PORT.print(F("[CYCLE] Start weight: "));
    PC_PORT.print(g_cycleStartWeight, 1);
    PC_PORT.println(F("g"));

    sendJsonData("MIXING", true);
    
  } else {

    g_captureEvent = 0;

    sendJsonData("NO_CHANGE", false);

    if (g_motorSavedMs > 0) {
      g_processState = STATE_MIXING;
      motor_resume();
      updateSensorStatus();
    } else {
      g_processState = STATE_IDLE;
      updateSensorStatus();
    }
  }
}

static void on_b0_press() {
  uint32_t prevRemainMs = motor_getRemainingMs();
  float prevWeight = g_currentWeight;

  PC_PORT.print(F("[INPUT] PrevWeight: "));
  PC_PORT.print(prevWeight, 1);
  PC_PORT.print(F("g | PrevRemain: "));
  PC_PORT.print(prevRemainMs / 1000);
  PC_PORT.println(F("s"));

  // Send HTTP requests BEFORE opening lid (ensure stable transmission)
  if (g_lastDiagResult == DIAG_SUCCESS) {
    PC_PORT.println(F("[INPUT] Sending FOOD_INPUT_BEFORE event"));

    // Send unified sensor event
    backendPostSensorEvent("FOOD_INPUT_BEFORE");

    // Trigger camera capture before food input
    backendPostCameraCapture("FOOD_INPUT_BEFORE");
  } else {
    PC_PORT.println(F("[INPUT] Skipped - Network not ready"));
  }

  // Then open lid after HTTP transmission completes
  process_enterInput();
}

static void on_b1_press() {
  PC_PORT.println("[Button] b1 pressed - Manual start / Close lid");
  if (g_lidIsOpen) {
    lidServo_close();
  }
  
  if (g_processState == STATE_MEASURING) {
    process_measured();
  } else {

  }
}

static void on_b2_press() {
  PC_PORT.println("[Button] b2 pressed - Sensor period update");
  nexGetStringQ("t3.txt", [](const char* expr, const char* s, void* ctx) {
    uint32_t newPeriod = atoi(s);
    if (newPeriod > 0 && newPeriod <= 3600) {
      g_sensorPeriodSec = newPeriod;

      if (g_timerSensorData >= 0) {
        if (!timerUpdateInterval(g_timerSensorData, g_sensorPeriodSec * 1000UL)) {

        } else {

        }
      }
      
      char buf[32];
      snprintf(buf, sizeof(buf), "%lu", g_sensorPeriodSec);
      if (!uiHoldShouldDefer(UI_REFRESH_SENSOR_PERIOD)) {
        nexSetText("t3", buf);
      }
    } else {

      char buf[32];
      snprintf(buf, sizeof(buf), "%lu", g_sensorPeriodSec);
      if (!uiHoldShouldDefer(UI_REFRESH_SENSOR_PERIOD)) {
        nexSetText("t3", buf);
      }
    }
  }, nullptr);
}

static void on_bt0_touch() {
  PC_PORT.println("[Button] bt0 touched");
  
  // 현재 모터 상태에 따라 토글
  if (g_motorState == MOTOR_RUNNING) {
    PC_PORT.println("[Button] Motor is RUNNING, calling motor_pause()");
    motor_pause();
    g_processState = STATE_IDLE;
    updateSensorStatus();
    sendJsonData("MOTOR_PAUSE", false);
    updateMotorStatus();
    buzzer_beep(100);  // 일시중지 완료 알림
  } else {
    // 재개 시도
    uint32_t remainingMs = motor_getRemainingMs();
    if (remainingMs == 0 && g_motorSavedMs == 0) {
      PC_PORT.println("[Button] No saved time to resume, ignoring");
      return;
    }
    
    PC_PORT.print("[Button] Resuming motor with savedMs: ");
    PC_PORT.println(g_motorSavedMs);
    motor_resume();
    g_processState = STATE_MIXING;
    updateSensorStatus();
    sendJsonData("MOTOR_RESUME", false);
    updateMotorStatus();
    buzzer_beep(100);  // 재개 완료 알림
  }
}

static void on_b4_press() {
  PC_PORT.println("[Button] b4 pressed - Container Tare (save empty container as zero)");
  
  // Unified tare logic: set container as new zero point
  loadcell_setContainerTare();
  
  updateLoadCellDisplay();
  sendJsonData("TARE", false);
}

static void on_b5_press() {
  PC_PORT.println("[Button] b5 pressed - Manual network reconnection (1 attempt)");

  // 오프라인 모드였다면 플래그 해제
  if (g_offlineMode) {
    PC_PORT.println("[Button] Exiting offline mode, attempting reconnection...");
    g_offlineMode = false;
  }

  // 1회 재연결 시도
  g_lastDiagResult = runSmartDiagnosis(nexSetText);
  updateNetworkStatus();

  if (g_lastDiagResult == DIAG_SUCCESS) {
    PC_PORT.println("[Button] ✓ Network reconnected successfully!");
    char timestamp[32];
    generateIso8601Timestamp(timestamp, sizeof(timestamp));
    backendPostHeartbeat(DEVICE_ID, timestamp, -45, "1.0.3");
    syncTimeFromServer(true);
  } else {
    PC_PORT.println("[Button] ✗ Network reconnection failed - staying in offline mode");
    g_offlineMode = true;  // 실패 시 다시 오프라인 모드
  }
}

static void onPageChanged(uint8_t newPage) {
  // g_currentPage는 이미 업데이트됨 - 페이지 체크 함수들이 정상 작동
  if (newPage==0) {
    updateNetworkStatus();
    updateTimeDisplay();
    updateSensorStatus();
    updateMotorStatus();
    updateLoadCellDisplay();
  } else if (newPage==1) {
    // Page 1: 센서 상세 화면 - 즉시 데이터 표시
    updatePage1SensorDisplay_internal();
  }
}

static void updateNetworkStatus() {
  if (uiHoldShouldDefer(UI_REFRESH_NETWORK)) return;
  char buf[32];
  switch (g_lastDiagResult) {
    case DIAG_SUCCESS:
      snprintf(buf, sizeof(buf), "NET: ONLINE");
      break;
    case DIAG_PARTIAL_FAIL:
      snprintf(buf, sizeof(buf), "NET: SRV FAIL");
      break;
    case DIAG_CRITICAL_FAIL:
      snprintf(buf, sizeof(buf), "NET: ERROR");
      break;
  }
  nexSetText("t0", buf);
}

static void updateTimeDisplay() {
  if (uiHoldShouldDefer(UI_REFRESH_TIME)) return;
  bool ok = rtc_readTime(g_rtcTime);
  if (!ok) {
    nexSetText("t1", "--:--:--");
    return;
  }

  uint8_t kstHour = g_rtcTime.hour;
  uint8_t kstMinute = g_rtcTime.minute;
  uint8_t kstSecond = g_rtcTime.second;
  uint8_t kstDay = g_rtcTime.day;
  uint8_t kstMonth = g_rtcTime.month;
  uint8_t kstYear = g_rtcTime.year;

  kstHour += 9;
  if (kstHour >= 24) {
    kstHour -= 24;
    kstDay++;
    
    uint8_t daysInCurMonth = daysInMonth(2000u + kstYear, kstMonth);
    if (kstDay > daysInCurMonth) {
      kstDay = 1;
      kstMonth++;
      if (kstMonth > 12) {
        kstMonth = 1;
        kstYear++;
      }
    }
  }
  
  char buf[32];
  snprintf(buf, sizeof(buf), "%02d:%02d:%02d", 
           kstHour, kstMinute, kstSecond);
  nexSetText("t1", buf);
}

static void updateSensorStatus() {
  if (uiHoldShouldDefer(UI_REFRESH_SENSOR)) return;
  const char* status;
  switch (g_processState) {
    case STATE_IDLE:      status = (g_motorSavedMs > 0) ? "PAUSE" : "IDLE"; break;
    case STATE_INPUT:     status = "INPUT"; break;
    case STATE_MEASURING: status = "MEASURING"; break;
    case STATE_MIXING:    status = "MIXING"; break;
    default:              status = "UNKNOWN"; break;
  }
  nexSetText("t2", status);
}

static void updateMotorStatus() {
  if (uiHoldShouldDefer(UI_REFRESH_MOTOR)) return;
  char buf[32];
  if (g_motorState == MOTOR_RUNNING) {
    uint32_t remainingSec = motor_getRemainingMs() / 1000UL;
    char timeBuf[12];
    formatSecondsToHMS(remainingSec, timeBuf, sizeof(timeBuf));
    snprintf(buf, sizeof(buf), "RUN %s", timeBuf);
  } else if (g_motorSavedMs > 0) {
    uint32_t savedSec = (g_motorSavedMs + 999UL) / 1000UL;
    char timeBuf[12];
    formatSecondsToHMS(savedSec, timeBuf, sizeof(timeBuf));
    snprintf(buf, sizeof(buf), "PAUSE %s", timeBuf);
    // rs485_publishState 제거 - Nano V2 자율 제어
  } else {
    snprintf(buf, sizeof(buf), "STOPPED");
  }
  nexSetText("t4", buf);
}

static void updateLoadCellDisplay() {
  if (uiHoldShouldDefer(UI_REFRESH_LOAD)) return;
  char numBuf[16];
  dtostrf(g_stableWeight, 0, 1, numBuf); // Page 0: stable weight
  char buf[20];
  snprintf(buf, sizeof(buf), "%sg", numBuf);
  nexSetText("t5", buf);
}

// Page 1: Sensor detail display
static void onTimer_Page1Update() {
  // 센서 값 실시간 업데이트 (페이지 상관없이 항상 실행)
  g_lastTemperature = sht20_readTemperature();
  g_lastHumidity = sht20_readHumidity();
  uint16_t rawVoc = sgp40_readVOC();
  g_lastVocReading = rawVoc;
  g_lastVocScaled = convertVocToServerScale(rawVoc);
  
  // UI 갱신 - 항상 실행 (Nextion이 페이지 체크)
  updatePage1SensorDisplay_internal();
}

static void updatePage1SensorDisplay_internal() {
  char buf[32];
  char numBuf[16];
  
  // t10: SHT20 Temperature
  dtostrf(g_lastTemperature, 0, 1, numBuf);
  snprintf(buf, sizeof(buf), "%s°C", numBuf);
  nexSetText("t10", buf);
  
  // t11: SHT20 Humidity
  dtostrf(g_lastHumidity, 0, 1, numBuf);
  snprintf(buf, sizeof(buf), "%s%%", numBuf);
  nexSetText("t11", buf);
  
  // t12: Net Weight excluding container (g_testWeight)
  dtostrf(g_testWeight, 0, 1, numBuf);
  snprintf(buf, sizeof(buf), "%sg", numBuf);
  nexSetText("t12", buf);
  
  // t13: Gas (VOC 보정값)
  snprintf(buf, sizeof(buf), "%u", g_lastVocScaled);
  nexSetText("t13", buf);
  
  // t14: PadHeater Temp
  snprintf(buf, sizeof(buf), "%u°C", (unsigned int)g_nanoStatus.padHeaterTemp);
  nexSetText("t14", buf);
  
  // t15: Heater Temp
  snprintf(buf, sizeof(buf), "%u°C", (unsigned int)g_nanoStatus.heaterTemp);
  nexSetText("t15", buf);
  
  // t16: Relay Status (M=Motor, H=Heater, P=PadHeater, F=Fan, U=UV)
  // Bit0=Motor, Bit1=Heater, Bit2=PadHeater, Bit3=Fan, Bit4=UV
  uint8_t mask = g_nanoStatus.relayStateMask;
  snprintf(buf, sizeof(buf), "M:%c H:%c P:%c F:%c U:%c",
    (mask & 0x01) ? 'O' : '-',  // Motor
    (mask & 0x02) ? 'O' : '-',  // Heater
    (mask & 0x04) ? 'O' : '-',  // PadHeater
    (mask & 0x08) ? 'O' : '-',  // Fan
    (mask & 0x10) ? 'O' : '-'); // UV
  nexSetText("t16", buf);
}

static void uiHoldRunPending(uint16_t mask) {
  PC_PORT.print(F("[UI_HOLD] Running pending updates, mask: 0x"));
  PC_PORT.println(mask, HEX);

  if (mask & UI_REFRESH_NETWORK)      updateNetworkStatus();
  if (mask & UI_REFRESH_TIME)         updateTimeDisplay();
  if (mask & UI_REFRESH_SENSOR)       updateSensorStatus();
  if (mask & UI_REFRESH_MOTOR)        updateMotorStatus();
  if (mask & UI_REFRESH_LOAD)         updateLoadCellDisplay();
  if (mask & UI_REFRESH_SENSOR_PERIOD) {
    char buf[32];
    snprintf(buf, sizeof(buf), "%lu", g_sensorPeriodSec);
    if (!uiHoldShouldDefer(UI_REFRESH_SENSOR_PERIOD)) {
      nexSetText("t3", buf);
    }
  }

  PC_PORT.println(F("[UI_HOLD] Pending updates completed"));
}

static void onTimer_BackendHeartbeat() {
  static bool skipLogged = false;
  
  // 부팅 완료 후에는 자동 재시도 안 함 (b5 버튼으로만 재시도)
  if (g_bootPhaseComplete && (g_lastDiagResult != DIAG_SUCCESS || g_offlineMode)) {
    if (!skipLogged) {
      PC_PORT.println(F("[Heartbeat] Skipped - Network not ready (Press b5 to retry)"));
      skipLogged = true;
    }
    return;
  }
  
  // 부팅 단계에서만 자동 재시도 (부팅 후 5분 이내)
  if (!g_bootPhaseComplete && (g_lastDiagResult != DIAG_SUCCESS || g_offlineMode)) {
    static unsigned long lastRetryAttempt = 0;
    unsigned long currentTime = millis();
    
    // 60초마다 재시도 (부팅 단계에서만)
    if (currentTime - lastRetryAttempt >= 60000UL) {
      lastRetryAttempt = currentTime;
      PC_PORT.println(F("[Network] Boot phase auto-retry (60s interval)"));
      
      // DHCP 갱신 + 네트워크 진단
      g_lastDiagResult = runSmartDiagnosis(nexSetText);
      updateNetworkStatus();
      
      // 성공 시 오프라인 모드 해제
      if (g_lastDiagResult == DIAG_SUCCESS) {
        if (g_offlineMode) {
          PC_PORT.println(F("[Network] ✓ Recovered from OFFLINE mode!"));
          g_offlineMode = false;
        }
        skipLogged = false;
        
        // 즉시 Heartbeat 전송
        char timestamp[32];
        generateIso8601Timestamp(timestamp, sizeof(timestamp));
        int wifiSignal = -45;
        backendPostHeartbeat(DEVICE_ID, timestamp, wifiSignal, "1.0.3");
        return;
      } else {
        PC_PORT.println(F("[Network] ✗ Boot retry failed, will retry in 60s"));
      }
    }
    
    if (!skipLogged) {
      PC_PORT.println(F("[Heartbeat] Skipped - Network not ready (Boot phase)"));
      skipLogged = true;
    }
    return;
  }
  
  // 네트워크 정상 - Heartbeat 전송
  skipLogged = false;

  char timestamp[32];
  generateIso8601Timestamp(timestamp, sizeof(timestamp));

  int wifiSignal = -45;  
  
  backendPostHeartbeat(DEVICE_ID, timestamp, wifiSignal, "1.0.3");
}

static void onTimer_SlowUi() {
  updateNetworkStatus();
  updateLoadCellDisplay();
}

static void onTimer_LoadCellDisplay() {
  if (!g_testMode) {
    float weight = loadcell_read(); // 항상 읽기
    g_currentWeight = weight;
    g_stableWeight = weight; // 간단하게 동일 값 저장
  }
  
  updateLoadCellDisplay();
}

static void onTimer_UpdateTime() {
  updateTimeDisplay();
}

static void onTimer_UpdateStatus() {
  motor_handleTimeout(); // 항상 실행 (로직 처리)
  updateMotorStatus();
  updateSensorStatus();
  
  // 온도 제어 (1초마다 체크)
  heater_control();

  if (g_processState == STATE_MEASURING) {
    if (millis() - g_measuringStartTime > MEASURING_TIMEOUT_MS) {

      g_processState = STATE_IDLE;
      if (!uiHoldShouldDefer(UI_REFRESH_SENSOR)) {
        nexSetText("t2", "TIMEOUT");
      }
    }
  }
}

static void onTimer_SensorData() {
  if (g_lastDiagResult != DIAG_SUCCESS) {
    static bool skipLogged = false;
    if (!skipLogged) {
      PC_PORT.println(F("[SensorData] Skipped - Network not ready"));
      skipLogged = true;
    }
    return;  
  }

  // Read SHT20 temperature & humidity (or use dummy if unavailable)
  float temperature = sht20_readTemperature();
  float humidity = sht20_readHumidity();

  float weight = g_currentWeight;

  uint16_t rawVoc = sgp40_readVOC();
  g_lastVocReading = rawVoc;
  uint16_t gas = convertVocToServerScale(rawVoc);  // 0-1000 범위로 변환
  g_lastVocScaled = gas;  // 보정값 저장

  // [SENSOR] 디버깅: gas, temp, humi, stable weight 한 줄로 출력
  PC_PORT.print(F("[SENSOR] Gas: "));
  PC_PORT.print(gas);
  PC_PORT.print(F(" (RAW: "));
  PC_PORT.print(rawVoc);
  PC_PORT.print(F(") | Temp: "));
  PC_PORT.print(temperature, 1);
  PC_PORT.print(F("°C | Humi: "));
  PC_PORT.print(humidity, 1);
  PC_PORT.print(F("% | Weight: "));
  PC_PORT.print(g_stableWeight, 2);
  PC_PORT.println(F("g"));

  const char* processingStatus;
  // Check for ERROR conditions first (sensor failures or Nano faults)
  if (g_nanoStatus.faultFlags != 0 || !g_sht20Available) {
    // Nano fault detected OR SHT20 sensor unavailable
    processingStatus = "ERROR";
  } else if (g_motorState == MOTOR_RUNNING) {
    // Motor running, always report PROCESSING regardless of process state
    processingStatus = "PROCESSING";
  } else {
    // Motor stopped, determine status based on process state
    switch (g_processState) {
      case STATE_IDLE:
        processingStatus = "IDLE";
        break;
      case STATE_INPUT:
      case STATE_MEASURING:
        // Input/Measuring without motor running = still IDLE (waiting for start)
        processingStatus = "IDLE";
        break;
      case STATE_MIXING:
        // Should not happen (mixing without motor), but default to PROCESSING
        processingStatus = "PROCESSING";
        break;
      default:
        processingStatus = "IDLE";
        break;
    }
  }

  // Send sensor data with validity flags (SHT20 provides both temp & humidity)
  backendPostSensorData(DEVICE_ID, temperature, humidity, weight, gas, processingStatus,
                        g_sht20Available, g_sht20Available);

  // Update Page 1 sensor display - 항상 실행
  updatePage1SensorDisplay_internal();
}

static void onTimer_PeriodicDiagnosis() {
  // DISABLED: 자동 재연결 비활성화 (오프라인 모드에서는 b5 버튼으로만 재연결)
  // 네트워크가 연결되어 있으면 유지, 끊어지면 오프라인 모드 유지
  return;

  /* DISABLED CODE:
  if (g_lastDiagResult == DIAG_SUCCESS) {
    return;
  }

  g_lastDiagResult = runSmartDiagnosis(nexSetText);
  updateNetworkStatus();
  if (g_lastDiagResult == DIAG_SUCCESS) {
    syncTimeFromServer(false);
  }
  */
}

static void onTimer_TimeSync() {
  syncTimeFromServer(false);
}

void setup() {
  PC_PORT.begin(115200);
  NEXTION_PORT.begin(NEXTION_BAUD);
  delay(60);
  while (NEXTION_PORT.available()) NEXTION_PORT.read();

  PC_PORT.println("========================================");
  PC_PORT.println("  Mega2560 + Nextion + ENC28J60");
  PC_PORT.println("  Smart Diagnosis + Motor Control");
  PC_PORT.println("========================================");
  PC_PORT.println();

  lidServo_init();

  rs485_init();
  // Nano V2: 부팅 시 긴급 릴레이 전체 OFF (안전 초기화)
  delay(100);  // RS485 안정화 대기
  rs485_sendAllOff();
  delay(50);   // Nano 처리 시간 확보
  
  // Nano V2: 초기 TIME_SYNC 전송 (시간 동기화)
  rs485_sendTimeSync();

  g_onPageChanged = onPageChanged;
  nexSendCmd("sendme");

  registerComponent(2, "b0", NULL, on_b0_press, NULL);
  registerComponent(5, "b1", NULL, on_b1_press, NULL);
  registerComponent(8, "b2", NULL, on_b2_press, NULL);
  registerComponent(11, "b4", NULL, on_b4_press, NULL);
  registerComponent(12, "b5", NULL, on_b5_press, NULL);
  registerComponent(17, "bt0", NULL, on_bt0_touch, NULL);     

  for (int i = 0; i < MAX_COMPONENTS; i++) {
    if (g_components[i].used) {

    }
  }

  nexSetText("t0", "INIT");
  nexSetText("t1", "00:00:00");
  nexSetText("t2", "IDLE");
  nexSetText("t3", "60");
  nexSetText("t4", "STOPPED");
  nexSetText("t5", "0.0g");

  initNetworkModule(NULL);
  printNetInfoToSerial();

  timerAdd(1000, true, onTimer_UpdateTime);         
  timerAdd(500, true, onTimer_UpdateStatus);        
  g_timerSlowUi = timerAdd(10000, true, onTimer_SlowUi); 
  if (g_timerSlowUi < 0) {

  }
  timerAdd(5000, true, onTimer_LoadCellDisplay);    
  g_timerSensorData = timerAdd(g_sensorPeriodSec * 1000UL, true, onTimer_SensorData); 
  if (g_timerSensorData < 0) {
    // Timer 추가 실패 처리 (필요시)
  } else {
    // Timer 추가 성공
  }
  g_timerPage1Update = timerAdd(2000, true, onTimer_Page1Update);  // Page 1 센서 2초 갱신
  timerAdd(60000, true, onTimer_PeriodicDiagnosis);

  // Backend heartbeat - every 60 seconds
  g_timerBackendHeartbeat = timerAdd(BACKEND_HEARTBEAT_INTERVAL_DEFAULT_MS, true, onTimer_BackendHeartbeat);
  if (g_timerBackendHeartbeat < 0) {
    PC_PORT.println(F("[SETUP] Failed to register heartbeat timer"));
  } else {
    PC_PORT.println(F("[SETUP] Heartbeat timer registered (60s interval)"));
  }
  g_timerTimeSync = timerAdd(TIME_SYNC_INTERVAL_MS, true, onTimer_TimeSync);
  if (g_timerTimeSync < 0) {

  } else {

  }

  // 최초 부팅 시 네트워크 연결 시도 (최대 5분)
  PC_PORT.println(F("[SETUP] Starting initial network connection (max 5 minutes)"));
  unsigned long bootStartTime = millis();
  const unsigned long MAX_BOOT_NETWORK_TIMEOUT = 5UL * 60UL * 1000UL;  // 5분
  int attemptCount = 0;

  while ((millis() - bootStartTime) < MAX_BOOT_NETWORK_TIMEOUT) {
    attemptCount++;
    PC_PORT.print(F("[SETUP] Network attempt #"));
    PC_PORT.print(attemptCount);
    PC_PORT.print(F(" (elapsed: "));
    PC_PORT.print((millis() - bootStartTime) / 1000);
    PC_PORT.println(F("s)"));

    g_lastDiagResult = runSmartDiagnosis(nexSetText);
    updateNetworkStatus();

    if (g_lastDiagResult == DIAG_SUCCESS) {
      PC_PORT.println(F("[SETUP] ✓ Network connected successfully!"));
      char timestamp[32];
      generateIso8601Timestamp(timestamp, sizeof(timestamp));
      backendPostHeartbeat(DEVICE_ID, timestamp, -45, "1.0.3");
      break;  // 성공 시 즉시 종료
    }

    PC_PORT.println(F("[SETUP] Network connection failed, retrying..."));
    delay(3000);  // 3초 대기 후 재시도
  }

  // 5분 내 연결 실패 시 오프라인 모드 진입 (b5 버튼으로만 재시도)
  if (g_lastDiagResult != DIAG_SUCCESS) {
    g_offlineMode = true;
    PC_PORT.println(F("[SETUP] ✗ Network connection timeout (5 min) - entering OFFLINE mode"));
    PC_PORT.println(F("[SETUP] Auto-retry disabled after boot phase"));
    PC_PORT.println(F("[SETUP] Press b5 button to retry network connection"));
    nexSetText("t0", "OFFLINE");
    nexSetText("t1", "PRESS b5");
  }
  
  // 부팅 단계 완료 플래그 설정 (5분 경과 후)
  g_bootPhaseComplete = true;
  PC_PORT.println(F("[SETUP] Boot phase completed - auto-retry disabled"));
  PC_PORT.println(F("[SETUP] Use b5 button for manual network retry"));

  PC_PORT.print(F("[SETUP] Network diagnosis result: "));
  PC_PORT.println(g_lastDiagResult == DIAG_SUCCESS ? "SUCCESS" :
                   g_lastDiagResult == DIAG_PARTIAL_FAIL ? "PARTIAL_FAIL" : "CRITICAL_FAIL");

  Wire.begin();
  PC_PORT.println("[I2C] Initializing I2C...");

  delay(100);
  
  // Initialize SHT20 temperature & humidity sensor
  sht20_init();
  
  // Initialize SGP40 VOC sensor
  Wire.beginTransmission(SGP40_I2C_ADDRESS);
  uint8_t error = Wire.endTransmission();
  if (error == 0) {
    PC_PORT.println("[SGP40] Sensor detected successfully!");
  } else {
    PC_PORT.print("[SGP40] Sensor NOT detected! Error code: ");
    PC_PORT.println(error);
  }

  if (!g_testMode) {
    PC_PORT.println("[LoadCell] Initializing HX711...");
    g_loadcell.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);

    delay(500);

    g_loadcell.set_scale(LOADCELL_CALIB_FACTOR);
    PC_PORT.println("[LoadCell] HX711 ready!");
  } else {
    PC_PORT.println("[LoadCell] TEST MODE - Skipping HX711 init");
  }

  // Load container offset from EEPROM (if exists)
  long savedOffset = 0;
  if (eeprom_loadContainerOffset(savedOffset)) {
    // ✅ EEPROM 값 존재 → 신뢰하고 사용
    g_containerOffset = savedOffset;
    PC_PORT.print(F("[SETUP] Container offset restored: "));
    PC_PORT.println(g_containerOffset);

    if (!g_testMode) {
      // HX711 영점을 EEPROM 값으로 설정
      g_loadcell.set_scale();
      g_loadcell.set_offset(savedOffset);  // ← EEPROM 값으로 영점 설정
      g_loadcell.set_scale(LOADCELL_CALIB_FACTOR);

      // 무게 변수 초기화
      g_loadCellZero = 0.0f;
      g_previousWeight = 0.0f;
      g_currentWeight = 0.0f;
      g_stableWeight = 0.0f;
      g_testWeight = 0.0f;
      g_lastRawWeight = 0.0f;
      g_foodCount = 0;
      g_testMeasureCount = 0;

      // 현재 무게 확인
      float bootWeight = g_loadcell.get_units(10);
      PC_PORT.print(F("[SETUP] Current weight: "));
      PC_PORT.print(bootWeight, 1);
      PC_PORT.println(F("g"));

      if (abs(bootWeight) > 100.0f) {
        // 100g 이상 차이 → 경고
        PC_PORT.println(F("[WARNING] *** Significant weight on loadcell! ***"));
        PC_PORT.println(F("[WARNING] Items detected - please remove and press b4"));
        buzzer_beep(300);
        delay(200);
        buzzer_beep(300);
      } else {
        // 정상 범위
        PC_PORT.println(F("[SETUP] LoadCell ready (container offset applied)"));
      }
    } else {
      PC_PORT.println(F("[SETUP] Test mode - EEPROM offset loaded but not applied"));
    }

  } else {
    // ❌ EEPROM 값 없음 → 첫 부팅
    g_containerOffset = 0;
    PC_PORT.println(F("[SETUP] No saved container offset - First boot"));

    if (!g_testMode) {
      // tare 실행 (현재 상태를 0으로)
      loadcell_tare();
      PC_PORT.println(F("[SETUP] Temporary tare applied"));
      PC_PORT.println(F("[SETUP] *** IMPORTANT: Press b4 to save container offset ***"));
      buzzer_beep(500);
    } else {
      PC_PORT.println(F("[SETUP] Test mode - Skipping boot tare"));
    }
  }

  
  // Reset timer nextDue to trigger immediately after setup
  if (g_timerSensorData >= 0) {
    g_timers[g_timerSensorData].nextDue = millis();
  }
  if (g_timerBackendHeartbeat >= 0) {
    g_timers[g_timerBackendHeartbeat].nextDue = millis();
  }
  
  PC_PORT.println();
  PC_PORT.println("========================================");
  PC_PORT.println("  Setup Complete! System Ready.");
  PC_PORT.println("========================================");
  PC_PORT.print(F("  Timers: SensorData="));
  PC_PORT.print(g_timerSensorData);
  PC_PORT.print(F(", Heartbeat="));
  PC_PORT.print(g_timerBackendHeartbeat);
  PC_PORT.print(F(", TimeSync="));
  PC_PORT.println(g_timerTimeSync);
  PC_PORT.println();
  
  // Buzzer: Setup complete notification
  buzzer_setupComplete();

}

static void processSerialCommands() {
  if (Serial.available()) {
    char cmd = Serial.read();
    switch (cmd) {
      case 't':
        // Tare loadcell (temperature test moved to Nano)
        loadcell_tare();
        break;
      case 'c':

        loadcell_calibrate();
        break;
      case 'r':

        loadcell_showRaw();
        break;
      case 'w': {

        float weight = loadcell_read();

        break;
      }
      case 'm':

        g_testMode = !g_testMode;

        break;
      case 'h':

        break;
      default:
        if (cmd != '\n' && cmd != '\r') {

        }
        break;
    }
  }
}

void loop() {
  pollNextion();
  getq_startNextIfIdle();
  timerPoll();
  motor_cycleService();
  rs485_poll();
  rs485_periodicTimeSync();  // Nano에 TIME_SYNC 주기적 전송 (60초마다)

  processSerialCommands();
  
  maintainDHCP();
  delay(5);
}
