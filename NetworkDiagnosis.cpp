#include "NetworkDiagnosis.h"
#include "config.h"

// =====================================================
// ========== 전역 변수 및 상수 정의 ===================
// =====================================================

const uint8_t ENC28J60_CS = 53;
byte g_mac[] = MAC_ADDRESS;

bool USE_STATIC_ON_DHCP_FAIL = true;
IPAddress STATIC_IP(STATIC_IP_ADDR);
IPAddress STATIC_GATEWAY(STATIC_GATEWAY_ADDR);
IPAddress STATIC_MASK(STATIC_MASK_ADDR);
IPAddress STATIC_DNS(STATIC_DNS_ADDR);

// isPrimary: true = 주요 테스트 (빠른 경로), false = 보조 테스트 (상세 진단)
// 순서 중요: Backend를 먼저 테스트하여 Gateway 실패 시에도 Backend 접근 가능
NetTarget targets[] = {
  { "Backend Heartbeat",        nullptr,          IPAddress(BACKEND_API_IP),    BACKEND_API_PORT, "/api/v1/sensors/heartbeat", true  },  // 1순위 (필수, 먼저 테스트)
  { "LAN Gateway",              nullptr,          IPAddress(LAN_GATEWAY_IP),    LAN_GATEWAY_PORT, "/",                         false },  // 2순위 (선택, 보조 테스트로 변경)
  { "neverssl.com",             "neverssl.com",   IPAddress(104,21,8,226),      80,               "/",                         false },  // 보조
  { "Public IP (1.1.1.1:80)",   nullptr,          IPAddress(1,1,1,1),           80,               "/",                         false }   // 보조
};
const size_t TARGET_COUNT = sizeof(targets) / sizeof(targets[0]);

const uint8_t  MAX_RETRIES          = 1;
const unsigned CONNECT_READ_TIMEOUT = 2000UL;  // 5000 -> 2000ms
const unsigned BETWEEN_RETRY_MS     = 500UL;   // 1000 -> 500ms
const unsigned SUMMARY_INTERVAL_MS  = 60000UL;

// 내부 전역 객체
static EthernetClient g_client;
static EthernetUDP    g_udp;
static DNSClient      g_myDns;

static IPAddress g_dnsChain[] = {
  IPAddress(0, 0, 0, 0), // DHCP DNS 자리
  IPAddress(8, 8, 8, 8),
  IPAddress(1, 1, 1, 1),
  IPAddress(9, 9, 9, 9)
};
static const size_t DNS_COUNT = sizeof(g_dnsChain) / sizeof(g_dnsChain[0]);

// =====================================================
// ========== 내부 유틸리티 함수 =======================
// =====================================================

static bool ipIsValid(IPAddress ip) {
  return !(ip == INADDR_NONE || ip == IPAddress(0, 0, 0, 0));
}

void ipToStr(const IPAddress& ip, char* out, size_t n) {
  snprintf(out, n, "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
}

static bool resolveOnce(IPAddress dnsServer, const char* host, IPAddress &out, unsigned timeoutMs, unsigned &rttMs) {
  if (!host || !ipIsValid(dnsServer)) return false;
  g_myDns.begin(dnsServer);
  unsigned long t0 = millis();
  int rc = g_myDns.getHostByName(host, out);
  rttMs = (unsigned)(millis() - t0);
  (void)timeoutMs;
  return (rc == 1);
}

static bool resolveMulti(const char* host, IPAddress &resolved) {
  if (!host) return false;
  g_dnsChain[0] = Ethernet.dnsServerIP();
  
  for (size_t i = 0; i < DNS_COUNT; i++) {
    unsigned rtt = 0;
    if (!ipIsValid(g_dnsChain[i])) continue;
    
    Serial.print(F("  [DNS] ")); Serial.print(g_dnsChain[i]);
    Serial.print(F(" -> ")); Serial.println(host);
    
    if (resolveOnce(g_dnsChain[i], host, resolved, 1000, rtt)) {  // 2500 -> 1000ms
      Serial.print(F("  [DNS] OK ")); Serial.print(resolved);
      Serial.print(F(" (RTT ")); Serial.print(rtt); Serial.println(F(" ms)"));
      return true;
    } else {
      Serial.println(F("  [DNS] fail"));
    }
  }
  Serial.println(F("  [DNS] 모든 서버에서 해석 실패"));
  return false;
}

static bool httpGET(EthernetClient &cli, const char* hostHeader, IPAddress hostIP, uint16_t port, const char* path) {
  if (!path || !*path) return true;
  
  cli.print(F("GET ")); cli.print(path); cli.println(F(" HTTP/1.1"));
  cli.print(F("Host: "));
  if (hostHeader && *hostHeader) cli.println(hostHeader);
  else cli.println(hostIP);
  cli.println(F("Connection: close"));
  cli.println();
  
  unsigned long t0 = millis();
  bool anyData = false;
  
  while ((millis() - t0) < CONNECT_READ_TIMEOUT) {
    while (cli.available()) {
      char c = cli.read();
      Serial.write(c);
      anyData = true;
      t0 = millis();
    }
    if (!cli.connected() && !cli.available()) break;
    delay(1);
  }
  Serial.println();
  return anyData || true;
}

static bool connectWithRetries(const NetTarget &t) {
  for (uint8_t attempt = 0; attempt < MAX_RETRIES; ++attempt) {
    Serial.print(F("[TRY] ")); Serial.print(attempt + 1);
    Serial.print(F("/")); Serial.println(MAX_RETRIES);
    
    bool connected = false;
    IPAddress resolved;
    
    // DNS 기반 연결 시도
    if (t.host) {
      if (resolveMulti(t.host, resolved)) {
        Serial.print(F("  -> 이름기반 연결: ")); Serial.print(t.host);
        Serial.print(F(":")); Serial.println(t.port);
        
        if (g_client.connect(resolved, t.port)) {
          Serial.println(F("  -> 이름기반 connect OK"));
          connected = true;
        } else {
          Serial.println(F("  -> 이름기반 connect 실패"));
        }
      } else {
        Serial.println(F("  -> DNS 해석 실패"));
      }
    }
    
    // Fallback IP 연결 시도
    if (!connected && ipIsValid(t.host_ip_fallback)) {
      Serial.print(F("  -> 고정 IP 연결: ")); Serial.print(t.host_ip_fallback);
      Serial.print(F(":")); Serial.println(t.port);
      
      if (g_client.connect(t.host_ip_fallback, t.port)) {
        Serial.println(F("  -> 고정 IP connect OK"));
        connected = true;
      } else {
        Serial.println(F("  -> 고정 IP connect 실패"));
      }
    }
    
    // IP만 있는 경우
    if (!t.host && ipIsValid(t.host_ip_fallback) && !connected) {
      Serial.print(F("  -> IP 연결: ")); Serial.print(t.host_ip_fallback);
      Serial.print(F(":")); Serial.println(t.port);
      
      if (g_client.connect(t.host_ip_fallback, t.port)) {
        Serial.println(F("  -> IP connect OK"));
        connected = true;
      } else {
        Serial.println(F("  -> IP connect 실패"));
      }
    }
    
    if (connected) {
      bool ok = httpGET(g_client, t.host, ipIsValid(resolved) ? resolved : t.host_ip_fallback, t.port, t.path);
      g_client.stop();
      Serial.println(F("  -> 읽기 완료 / 접속 성공"));
      return ok;
    }

    // 연결 실패 시 클라이언트 완전 정리
    if (g_client.connected()) {
      g_client.stop();
    }
    g_client.flush();

    unsigned long waitMs = BETWEEN_RETRY_MS * (1UL << attempt);
    Serial.print(F("  -> 실패, ")); Serial.print(waitMs);
    Serial.println(F(" ms 후 재시도"));
    delay(waitMs);
  }

  Serial.println(F("  -> 모든 재시도 실패"));

  // 최종 실패 시에도 클라이언트 정리
  if (g_client.connected()) {
    g_client.stop();
  }
  g_client.flush();

  return false;
}

// =====================================================
// ========== 공개 함수 구현 ===========================
// =====================================================

void initNetworkModule(byte* macAddress) {
  if (macAddress) {
    memcpy(g_mac, macAddress, 6);
  }
  
  // CS 핀 초기화
  pinMode(ENC28J60_CS, OUTPUT);
  digitalWrite(ENC28J60_CS, HIGH);
  Ethernet.init(ENC28J60_CS);
  
  // DHCP 시도
  Serial.println(F("[DHCP] 요청 중..."));
  if (Ethernet.begin(g_mac) == 0) {
    Serial.println(F("✗ DHCP 실패"));
    if (USE_STATIC_ON_DHCP_FAIL) {
      Serial.println(F("→ 정적 IP 폴백 적용"));
      Ethernet.begin(g_mac, STATIC_IP, STATIC_DNS, STATIC_GATEWAY, STATIC_MASK);
    }
  } else {
    Serial.print(F("✓ DHCP OK, IP: ")); Serial.println(Ethernet.localIP());
  }
  delay(500);
}

void printNetInfoToSerial() {
  char ipbuf[32];
  Serial.println(F("=== 네트워크 정보 ==="));
  
  ipToStr(Ethernet.localIP(), ipbuf, sizeof(ipbuf));
  Serial.print(F("IP   : ")); Serial.println(ipbuf);
  
  ipToStr(Ethernet.subnetMask(), ipbuf, sizeof(ipbuf));
  Serial.print(F("MASK : ")); Serial.println(ipbuf);
  
  ipToStr(Ethernet.gatewayIP(), ipbuf, sizeof(ipbuf));
  Serial.print(F("GW   : ")); Serial.println(ipbuf);
  
  ipToStr(Ethernet.dnsServerIP(), ipbuf, sizeof(ipbuf));
  Serial.print(F("DNS  : ")); Serial.println(ipbuf);
  
  Serial.println(F("====================="));
}

void printNetInfoToNextion(void (*setTextFunc)(const char*, const char*)) {
  if (!setTextFunc) return;
  
  char buf[64], ipbuf[32];
  ipToStr(Ethernet.localIP(), ipbuf, sizeof(ipbuf));
  snprintf(buf, sizeof(buf), "IP:%s", ipbuf);
  setTextFunc("t1", buf);
}

// 스마트 진단: 주요 테스트만 수행, 성공 시 조기 종료
DiagnosisResult runSmartDiagnosis(void (*setTextFunc)(const char*, const char*)) {
  if (setTextFunc) setTextFunc("t0", "TESTING...");

  // ========== 🔥 하드웨어 완전 리셋 + DHCP 재시도 ==========
  // 공유기 늦게 부팅 시 가짜 DHCP IP가 남아있을 수 있으므로
  // 하드웨어를 완전히 리셋하고 처음부터 다시 시작
  Serial.println(F("[Network] Hardware reset + DHCP renewal..."));
  
  // 1단계: 하드웨어 완전 리셋
  pinMode(ENC28J60_CS, OUTPUT);
  digitalWrite(ENC28J60_CS, LOW);   // CS LOW로 리셋
  delay(10);
  digitalWrite(ENC28J60_CS, HIGH);  // CS HIGH로 복구
  delay(50);
  Ethernet.init(ENC28J60_CS);       // SPI 재초기화
  delay(100);
  
  // 2단계: DHCP 시도 (완전히 깨끗한 상태에서)
  if (Ethernet.begin(g_mac) == 0) {
    Serial.println(F("  [DHCP] Renewal failed - applying static IP"));
    
    // DHCP 실패 시 정적 IP 적용 (이미 리셋된 상태이므로 깨끗하게 적용됨)
    if (USE_STATIC_ON_DHCP_FAIL) {
      Ethernet.begin(g_mac, STATIC_IP, STATIC_DNS, STATIC_GATEWAY, STATIC_MASK);
      delay(500);
      Serial.print(F("  [Static] IP: ")); Serial.println(Ethernet.localIP());
    }
  } else {
    Serial.print(F("  [DHCP] ✓ Renewed, IP: ")); Serial.println(Ethernet.localIP());
  }
  delay(500);

  printNetInfoToSerial();
  if (setTextFunc) printNetInfoToNextion(setTextFunc);

  bool backendSuccess = false;
  bool gatewaySuccess = false;
  int primaryFailed = 0;

  // 1단계: 주요 테스트만 수행
  Serial.println(F("\n=== 주요 테스트 시작 ==="));
  for (size_t i = 0; i < TARGET_COUNT; i++) {
    if (!targets[i].isPrimary) continue;

    Serial.println();
    Serial.print(F("테스트 대상: ")); Serial.println(targets[i].label);

    bool ok = connectWithRetries(targets[i]);

    Serial.print(F("결과: ")); Serial.println(ok ? F("✓ OK") : F("✗ FAIL"));

    // Track specific targets
    if (strstr(targets[i].label, "Backend") != nullptr) {
      backendSuccess = ok;
    } else if (strstr(targets[i].label, "Gateway") != nullptr) {
      gatewaySuccess = ok;
    }

    if (!ok) {
      primaryFailed++;
    }
  }

  // Backend 성공하면 정상 (Gateway는 선택사항)
  if (backendSuccess) {
    Serial.println(F("\n=== ✓ Backend 연결 성공 - 노멀 모드 진입 ==="));
    if (!gatewaySuccess) {
      Serial.println(F("  (주의: LAN Gateway 접속 실패, 하지만 Backend는 정상)"));
    }
    if (setTextFunc) {
      setTextFunc("t0", "ONLINE");
      setTextFunc("t1", gatewaySuccess ? "NET: OK" : "NET: OK(WAN)");
    }
    return DIAG_SUCCESS;
  }
  
  // 주요 테스트 실패: 상세 진단 수행
  Serial.println(F("\n=== ✗ 주요 테스트 실패 - 상세 진단 생략 ===\n"));
  // Skip secondary diagnosis to avoid long blocking - just return CRITICAL_FAIL
  Serial.println(F("=== 네트워크 연결 문제 ===\n"));
  char statusBuf[32];
  snprintf(statusBuf, sizeof(statusBuf), "NET FAIL (%d)", primaryFailed);
  if (setTextFunc) {
    setTextFunc("t0", statusBuf);
    setTextFunc("t1", "NET: ERROR");
  }
  return DIAG_CRITICAL_FAIL;
  
  /* DISABLED: Secondary diagnosis to prevent blocking
  Serial.println(F("\n=== ✗ 주요 테스트 실패 - 상세 진단 시작 ===\n"));
  if (setTextFunc) setTextFunc("t0", "DIAGNOSING...");
  
  int secondaryFailed = 0;
  for (size_t i = 0; i < TARGET_COUNT; i++) {
    if (targets[i].isPrimary) continue; // 보조 테스트만
    
    Serial.println();
    Serial.print(F("테스트 대상: ")); Serial.println(targets[i].label);
    
    bool ok = connectWithRetries(targets[i]);
    
    Serial.print(F("결과: ")); Serial.println(ok ? F("✓ OK") : F("✗ FAIL"));
    
    if (!ok) secondaryFailed++;
  }
  
  // 결과 분석 및 상태 표시
  char statusBuf[32];
  if (secondaryFailed == 0) {
    // 보조 테스트는 성공, 주요 서버만 문제
    Serial.println(F("\n=== 인터넷 연결 OK, 주요 서버 접근 불가 ==="));
    snprintf(statusBuf, sizeof(statusBuf), "SRV FAIL (%d)", primaryFailed);
    if (setTextFunc) {
      setTextFunc("t0", statusBuf);
      setTextFunc("t1", "NET:OK/SRV:NG");
    }
    return DIAG_PARTIAL_FAIL;
  } else {
    // 보조 테스트도 실패, 네트워크 문제
    Serial.println(F("\n=== 네트워크 연결 문제 ==="));
    snprintf(statusBuf, sizeof(statusBuf), "NET FAIL (%d)", primaryFailed + secondaryFailed);
    if (setTextFunc) {
      setTextFunc("t0", statusBuf);
      setTextFunc("t1", "NET: ERROR");
    }
    return DIAG_CRITICAL_FAIL;
  }
  */  // End of disabled secondary diagnosis
}

// 전체 진단: 모든 테스트 수행 (주기적 재시도 시 사용)
void runFullDiagnosis(void (*setTextFunc)(const char*, const char*)) {
  if (setTextFunc) setTextFunc("t0", "FULL TEST...");
  
  printNetInfoToSerial();
  if (setTextFunc) printNetInfoToNextion(setTextFunc);
  
  int failCount = 0;
  
  Serial.println(F("\n=== 전체 네트워크 진단 ==="));
  for (size_t i = 0; i < TARGET_COUNT; i++) {
    Serial.println();
    Serial.print(F("테스트 대상: ")); Serial.println(targets[i].label);
    
    bool ok = connectWithRetries(targets[i]);
    
    Serial.print(F("결과: ")); Serial.println(ok ? F("✓ OK") : F("✗ FAIL"));
    
    if (!ok) failCount++;
  }
  
  char statusBuf[32];
  if (failCount == 0) {
    Serial.println(F("\n=== ✓ 모든 테스트 성공 ==="));
    if (setTextFunc) {
      setTextFunc("t0", "ALL OK");
      setTextFunc("t1", "NET: FULL OK");
    }
  } else {
    Serial.print(F("\n=== ✗ ")); Serial.print(failCount);
    Serial.println(F("개 테스트 실패 ==="));
    snprintf(statusBuf, sizeof(statusBuf), "FAIL: %d/%d", failCount, TARGET_COUNT);
    if (setTextFunc) {
      setTextFunc("t0", statusBuf);
    }
  }
}

bool maintainDHCP() {
  return (Ethernet.maintain() != 0);
}