/*
 * ============================================================================
 *  교육용 소화기 압력 알림 장치 - ESP8266 (NodeMCU) 펌웨어  v3.0 (TCS3200 색상 센서용)
 * ============================================================================
 *  이 프로그램이 하는 일 (쉽게)
 *   1) 압력계 유리를 검은 테이프로 가리고 녹색(정상) 구간만 창으로 남긴 뒤,
 *      그 안을 TCS3200 색상 센서가 0.2초마다 봅니다.
 *   2) 압력이 떨어져 빨간 바늘이 창(녹색 구간) 밖으로 나가면 색이 바뀌는 것을 감지합니다.
 *      (앱에서 '정상 상태'와 '저압 상태'를 한 번씩 기록해 두면 기준선을 자동으로 정합니다.)
 *   3) 바늘이 녹색 구간을 3초 이상 벗어나면 '점검 필요' 경보 (부족·과압 모두), 돌아오면 '정상 복귀' 알림.
 *   4) 2초마다 인터넷으로 상태를 보내고(앱 화면용), 경보가 생기면 휴대폰 푸시(ntfy)를 보냅니다.
 *
 *  준비
 *   - Arduino IDE > 보드 매니저: "esp8266 by ESP8266 Community" 설치
 *   - Arduino IDE > 라이브러리 매니저: "PubSubClient" (Nick O'Leary) 설치
 *   - 보드 선택: "NodeMCU 1.0 (ESP-12E Module)"
 *
 *  ★ 아래 "1. 내 정보 입력" 부분만 바꾸면 됩니다. 나머지는 건드리지 않아도 됩니다.
 * ============================================================================
 */

#include <ESP8266WiFi.h>
#include <ESP8266WiFiMulti.h>
#include <ESP8266HTTPClient.h>
#include <WiFiClientSecureBearSSL.h>
#include <PubSubClient.h>
#include <EEPROM.h>

#define FW_VERSION "3.0.4-TCS"

// ============================================================================
//  1. 내 정보 입력  ★ 여기만 수정하세요 ★
// ============================================================================

// (1) 와이파이 이름과 비밀번호. 휴대폰 핫스팟을 추천합니다. (2.4GHz만 됩니다)
static const char* WIFI_CREDENTIALS[][2] = {
  {"iPhone", "sshsshssh"},                  // ★ 예전 파일과 같은지 확인 (핫스팟 이름·비밀번호)
};

// (2) 장치 이름. 소화기 1번 장치는 EXT-01, 2번 장치는 EXT-02 로 서로 다르게!
static const char* DEVICE_ID   = "EXT-01";
static const char* DEVICE_NAME = "이공관 211-1 소화기 1번";

// (3) 우리 팀만의 비밀 주소. 영어/숫자로 아무도 못 맞힐 만큼 길게 바꾸세요.
//     앱 설정에도 똑같이 넣어야 합니다. 두 장치 모두 같은 값을 씁니다.
static const char* TOPIC_PREFIX = "kangnamPJMSSH";   // ★ 앱 설정의 비밀 주소와 대소문자까지 같아야 함

// (4) 휴대폰 알림 앱(ntfy)에서 구독할 이름. 이것도 남이 못 맞히게 바꾸세요.
static const char* NTFY_TOPIC = "kangnamPJMSSHAPP";   // ★ ntfy 앱 구독 이름과 대소문자까지 같아야 함

// (5) 앱 게이지 그림의 최대 눈금(MPa). 앱 그림에만 쓰이고 경보와는 상관없습니다.
//     반드시 MPa 단위로 적으세요. 우리 압력계는 "×10⁻¹ MPa" 눈금이라 15 = 1.5MPa → 1.50f
static const float GAUGE_MAX_MPA = 1.50f;

// (6) 절전 모드 (딥슬립)
//     0      = 항상 켜짐 (시연 모드: 바늘이 내려가면 몇 초 안에 알림)
//     1 이상 = 그 분(分)마다 깨어나 압력을 재서 보내고 다시 잠듦 (배터리 절약)
//     ※ 절전 모드를 쓰려면 보드의 D0 핀과 RST 핀을 점퍼선으로 이어야 깨어납니다.
//     ※ 보조배터리는 잠든 사이 저절로 꺼질 수 있으니 절전 모드에는 18650 배터리를 쓰세요.
//     ※ 보정은 0(항상 켜짐)으로 올려서 끝낸 뒤, 숫자를 바꿔 다시 올리는 것을 추천합니다.
static const uint16_t SLEEP_MINUTES = 0;

// ----------------------------------------------------------------------------
//  여기부터는 바꾸지 않아도 됩니다 (고급 설정)
// ----------------------------------------------------------------------------
static const char*    MQTT_HOST = "broker.hivemq.com";  // 무료 공개 중계 서버
static const uint16_t MQTT_PORT = 1883;
static const bool     NTFY_ENABLED = true;

static const float DEFAULT_LOW_MPA        = 0.70f;  // 녹색 구간 시작 (이보다 낮으면 '압력 부족')
static const float DEFAULT_HIGH_MPA       = 0.98f;  // 녹색 구간 끝   (이보다 높으면 '과압')
static const float DEFAULT_HYST_MPA       = 0.02f;  // 경계에서 경보가 깜빡이지 않게 두는 여유
static const float DEFAULT_RAPID_DROP_MPA = 0.10f;  // 10초 안에 이만큼 떨어지면 '급격한 압력 저하'
static const uint16_t DEFAULT_RAPID_WIN_S = 10;

static const uint32_t CONFIRM_MS = 3000;                   // 3초 이상 계속돼야 경보 확정 (흔들림 무시)
static const uint32_t REMIND_MS  = 10UL * 60UL * 1000UL;   // '경보 확인' 안 누르면 10분마다 다시 알림
static const uint32_t PUBLISH_MS = 2000;                   // 2초마다 앱으로 전송

// 절전 모드 세부 설정
static const uint16_t ALARM_SLEEP_MINUTES = 1;             // 경보 중에는 1분마다 깨어나 더 자주 확인
static const uint32_t FIRST_BOOT_AWAKE_MS = 60000;         // 처음 전원을 넣으면 1분은 깨어 있음 (확인·명령용)
static const uint32_t MAX_AWAKE_MS        = 30000;         // 한 번 깨어나면 최대 30초 안에 일을 끝내고 잠듦
static const uint32_t CMD_WINDOW_MS       = 3000;          // 보고한 뒤 앱 명령을 기다리는 시간

// 핀: TCS3200(GY-31) 색상 센서
//   VCC -> 3V, GND -> G, S0 -> D1, S1 -> D2, S2 -> D5, S3 -> D6, OUT -> D7, LED -> 연결 안 함(흰 LED 켜짐)
static const uint8_t PIN_S0 = D1, PIN_S1 = D2, PIN_S2 = D5, PIN_S3 = D6, PIN_TCS_OUT = D7;
static const uint8_t PIN_LED = LED_BUILTIN;   // 보드에 붙은 파란 LED (상태 표시)

// ============================================================================
//  2. 저장 공간 (전원을 꺼도 보정값이 남도록 EEPROM에 저장)
// ============================================================================
// 장치 상태 종류 (Arduino IDE가 함수 선언을 자동으로 위쪽에 넣기 때문에, 첫 함수보다 먼저 정의해야 함)
enum Status : uint8_t { ST_INIT, ST_UNCAL, ST_NORMAL, ST_LOW, ST_HIGH, ST_FAULT };

#define MAX_CAL 8
#define CFG_MAGIC 0x46495245UL
#define CFG_VERSION 3
#define NF 5   // TCS 값 5가지: 0 빨강, 1 초록, 2 파랑, 3 전체 밝기, 4 빨강 비율(%)

struct Config {
  uint32_t magic;
  uint16_t version;
  uint8_t  nCal;               // 보정점 개수
  uint8_t  reserved;
  float    calRaw[MAX_CAL];    // 보정점: 센서 숫자
  float    calMpa[MAX_CAL];    // 보정점: 그때의 압력
  float    lowMpa, highMpa, hystMpa;
  float    rapidDropMpa;
  uint16_t rapidWinS;
  uint8_t  tcsTaught;          // 1: 정상 상태 기록함, 2: 저압 상태 기록함 (3 = 둘 다)
  uint8_t  tcsFeat;            // 바늘 판단에 쓸 값 (차이가 가장 큰 것을 자동 선택)
  int8_t   tcsDir;             // 저압일 때 값이 커지면 +1, 작아지면 -1
  uint8_t  tcsSens;            // 민감도 %: 정상→저압 사이 몇 % 지점에서 경보할지 (0이면 50)
  float    tcsNorm[NF];        // 정상 상태(바늘이 녹색 창 안)에서 기록한 값
  float    tcsLow[NF];         // 저압 상태(바늘이 녹색 창 밖)에서 기록한 값
  float    tcsMid, tcsMargin;  // 판단 기준선과 여유
  uint32_t checksum;
};
static Config cfg;

static uint32_t cfgChecksum(const Config& c) {
  const uint8_t* p = (const uint8_t*)&c;
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < offsetof(Config, checksum); i++) { h ^= p[i]; h *= 16777619UL; }
  return h;
}

static void cfgDefaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic = CFG_MAGIC;
  cfg.version = CFG_VERSION;
  cfg.lowMpa = DEFAULT_LOW_MPA;
  cfg.highMpa = DEFAULT_HIGH_MPA;
  cfg.hystMpa = DEFAULT_HYST_MPA;
  cfg.rapidDropMpa = DEFAULT_RAPID_DROP_MPA;
  cfg.rapidWinS = DEFAULT_RAPID_WIN_S;
}

static void cfgSave() {
  cfg.checksum = cfgChecksum(cfg);
  EEPROM.put(0, cfg);
  EEPROM.commit();
}

static void cfgLoad() {
  EEPROM.begin(sizeof(Config) + 16);
  EEPROM.get(0, cfg);
  if (cfg.magic != CFG_MAGIC || cfg.version != CFG_VERSION || cfg.checksum != cfgChecksum(cfg) || cfg.nCal > MAX_CAL) {
    Serial.println(F("[저장값] 없음 -> 기본값으로 시작"));
    cfgDefaults();
    cfgSave();
  }
}

// ============================================================================
//  3. 상태 값
// ============================================================================
static const char* statusCode(Status s) {
  switch (s) {
    case ST_INIT: return "INIT";     case ST_UNCAL: return "UNCAL";  case ST_NORMAL: return "NORMAL";
    case ST_LOW:  return "LOW";      case ST_HIGH:  return "HIGH";   case ST_FAULT:  return "FAULT";
  }
  return "?";
}
static const char* statusKo(Status s) {
  switch (s) {
    case ST_INIT: return "시작 중";  case ST_UNCAL: return "보정 필요"; case ST_NORMAL: return "정상";
    case ST_LOW:  return "점검 필요"; case ST_HIGH:  return "과압";      case ST_FAULT:  return "센서 이상";
  }
  return "?";
}

static Status   official = ST_INIT;      // 확정된 상태
static Status   pendingSt = ST_INIT;     // 확정 대기 중인 상태
static uint32_t pendingSince = 0;
static bool     acked = false;           // 앱에서 '경보 확인'을 눌렀는지
static uint32_t lastPushSec = 0;         // 마지막 푸시 시각 (잠든 시간까지 포함한 초)

// ---- 절전 모드용: 잠들어도 지워지지 않는 RTC 메모리에 저장하는 값 ----
#define RTC_MAGIC 0x534C5031UL           // 'SLP1'
struct RtcState {
  uint32_t magic;
  uint8_t  official;                     // 지난번에 알린 상태
  uint8_t  acked;
  uint16_t reserved;
  float    lastPressure;                 // 지난번에 잰 압력
  uint32_t clockSec;                     // 처음 켠 뒤 흐른 시간(초, 잠든 시간 포함)
  uint32_t lastPushSec;
  uint32_t cycles;                       // 깨어난 횟수
};
static RtcState rtc;
static const bool SLEEP_MODE = SLEEP_MINUTES > 0;
static bool     wokeFromSleep = false;   // 이번 시작이 '잠에서 깨어남'인지
static Status   statusAtBoot = ST_INIT;  // 깨어났을 때의 (지난번) 상태
static float    prevPressure = NAN;      // 지난번 깨어났을 때 압력
static bool     crossChecked = false;    // 지난번 대비 급강하 검사 했는지
static uint32_t settledPublishMs = 0;    // 상태가 확정된 뒤 보고한 시각
static uint32_t lastCmdMs = 0;
static uint32_t nextReportSec = 0;       // 다음 보고까지 남은 시간 (앱 표시용)
static bool     mqttEverConnected = false;

static uint32_t nowSec() { return rtc.clockSec + millis() / 1000; }

static float    rawFilt = NAN;           // 센서 숫자 (잡음 제거 후)
static bool     sensorFault = false;
static float    pressure = NAN;          // 계산된 압력 (MPa)

#define HIST_LEN 64                      // 1초마다 압력 기록 (급강하 감지용)
static float    hist[HIST_LEN];
static uint16_t histIdx = 0, histCount = 0;
static uint32_t lastRapidAlertMs = 0;

static ESP8266WiFiMulti wifiMulti;
static WiFiClient       netClient;
static PubSubClient     mqtt(netClient);
static char tState[96], tAlert[96], tOnline[96], tCmd[96], tResp[96];
static String pendingCmd;

static bool     pushPending = false;
static String   pushTitle, pushMsg, pushTags;
static uint8_t  pushPrio = 3, pushTries = 0;
static uint32_t pushNextTry = 0;

static String jsonEscape(const String& s) {
  String o; o.reserve(s.length() + 8);
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n') o += "\\n";
    else if ((uint8_t)c < 0x20) o += ' ';
    else o += c;
  }
  return o;
}
static String fmtMpa(float v) { return isnan(v) ? String("--") : String(v, 2); }

// ============================================================================
//  4. 압력센서 읽기
// ============================================================================
static float medianOf5(float* a) {
  float b[5]; memcpy(b, a, sizeof(b));
  for (int i = 1; i < 5; i++) { float k = b[i]; int j = i - 1; while (j >= 0 && b[j] > k) { b[j + 1] = b[j]; j--; } b[j + 1] = k; }
  return b[2];
}

// TCS3200: 필터 하나(빨강/초록/파랑/전체)를 골라 빛의 세기를 잰다 (숫자가 클수록 밝음)
static float tcsReadCh(bool s2, bool s3) {
  digitalWrite(PIN_S2, s2 ? HIGH : LOW);
  digitalWrite(PIN_S3, s3 ? HIGH : LOW);
  delay(3);
  unsigned long sum = 0;
  for (uint8_t i = 0; i < 4; i++) {
    unsigned long t = pulseIn(PIN_TCS_OUT, LOW, 20000UL);
    if (t == 0) return 0;                       // 신호 없음 (선 빠짐 등)
    sum += t;
  }
  return 100000.0f / ((float)sum / 4.0f);
}

static float featFilt[NF], featLast[NF];
static bool  featInit = false;
static float sig = NAN;                         // 0 = 정상 위치에서 기록한 값, 100 = 저압 위치에서 기록한 값

static bool tcsTaughtBoth() { return (cfg.tcsTaught & 3) == 3; }

// 0.2초마다: 네 가지 빛 세기를 읽어 부드럽게 평균
static void tcsSample() {
  static uint8_t faultCnt = 0;
  float r = tcsReadCh(false, false), g = tcsReadCh(true, true), b = tcsReadCh(false, true), c = tcsReadCh(true, false);
  if (r <= 0 || g <= 0 || b <= 0 || c <= 0) {
    if (faultCnt < 255) faultCnt++;
    sensorFault = faultCnt >= 3;
    return;
  }
  faultCnt = 0; sensorFault = false;
  float sum = r + g + b;
  float v[NF] = { r, g, b, c, 100.0f * r / sum };
  for (int i = 0; i < NF; i++) {
    featLast[i] = v[i];
    featFilt[i] = featInit ? featFilt[i] * 0.6f + v[i] * 0.4f : v[i];
  }
  featInit = true;
  uint8_t f = tcsTaughtBoth() ? cfg.tcsFeat : 4;
  rawFilt = featFilt[f];
  if (tcsTaughtBoth() && fabsf(cfg.tcsLow[f] - cfg.tcsNorm[f]) > 1e-6f)
    sig = 100.0f * (featFilt[f] - cfg.tcsNorm[f]) / (cfg.tcsLow[f] - cfg.tcsNorm[f]);
  else sig = NAN;
}

static const char* featName(uint8_t i) {
  switch (i) { case 0: return "빨강"; case 1: return "초록"; case 2: return "파랑"; case 3: return "전체 밝기"; default: return "빨강 비율"; }
}
static String featText(const float* v) {
  return String("빨강 ") + String(v[0], 1) + " / 초록 " + String(v[1], 1) + " / 파랑 " + String(v[2], 1) +
         " / 전체 " + String(v[3], 1) + " / 빨강비율 " + String(v[4], 1) + "%";
}

// 2초 동안 10번 읽어 평균을 기록
static bool tcsCapture(float* out) {
  float acc[NF] = {0}; uint8_t n = 0;
  for (uint8_t k = 0; k < 10; k++) {
    tcsSample();
    if (!sensorFault && featInit) { for (int i = 0; i < NF; i++) acc[i] += featLast[i]; n++; }
    mqtt.loop();
    delay(150);
  }
  if (n < 5) return false;
  for (int i = 0; i < NF; i++) out[i] = acc[i] / n;
  return true;
}

// 두 상태를 다 기록하면, 차이가 가장 큰 값을 골라 기준선을 정한다
static String tcsLearn() {
  float best = -1; uint8_t bi = 4;
  for (uint8_t i = 0; i < NF; i++) {
    float a = cfg.tcsNorm[i], b = cfg.tcsLow[i];
    float rel = fabsf(b - a) / fmaxf(1e-3f, (fabsf(a) + fabsf(b)) / 2.0f);
    if (rel > best) { best = rel; bi = i; }
  }
  cfg.tcsFeat = bi;
  cfg.tcsDir = cfg.tcsLow[bi] >= cfg.tcsNorm[bi] ? 1 : -1;
  cfg.tcsMid = (cfg.tcsNorm[bi] + cfg.tcsLow[bi]) / 2.0f;
  cfg.tcsMargin = 0.15f * fabsf(cfg.tcsLow[bi] - cfg.tcsNorm[bi]);
  String r = String("학습 완료: 기준 = ") + featName(bi) + " (정상 " + String(cfg.tcsNorm[bi], 1) + " / 저압 " +
             String(cfg.tcsLow[bi], 1) + ", 차이 " + String(best * 100, 0) + "%)";
  if (best < 0.05f) r += "\n 주의: 차이가 5%보다 작습니다. 창 위치, 빛이 새는지, 바늘이 창에 들어갔다 나가는지 확인하고 다시 기록하세요.";
  return r;
}

// ============================================================================
//  5. 보정: 숫자(raw) -> 압력(MPa)
// ============================================================================
static void calSort() {
  for (int i = 1; i < cfg.nCal; i++) {
    float kr = cfg.calRaw[i], km = cfg.calMpa[i]; int j = i - 1;
    while (j >= 0 && cfg.calRaw[j] > kr) { cfg.calRaw[j + 1] = cfg.calRaw[j]; cfg.calMpa[j + 1] = cfg.calMpa[j]; j--; }
    cfg.calRaw[j + 1] = kr; cfg.calMpa[j + 1] = km;
  }
}

static bool calMonotonic() {
  if (cfg.nCal < 3) return true;
  int dir = 0;
  for (int i = 1; i < cfg.nCal; i++) {
    float d = cfg.calMpa[i] - cfg.calMpa[i - 1];
    int s = d > 0 ? 1 : (d < 0 ? -1 : 0);
    if (s == 0) return false;
    if (dir == 0) dir = s; else if (s != dir) return false;
  }
  return true;
}

// 가장 가까운 두 보정점을 직선으로 이어서 압력을 계산
static float rawToMpa(float raw) {
  if (cfg.nCal < 2 || isnan(raw)) return NAN;
  int i = 0;
  if (raw <= cfg.calRaw[0]) i = 0;
  else if (raw >= cfg.calRaw[cfg.nCal - 1]) i = cfg.nCal - 2;
  else { while (i < cfg.nCal - 2 && raw > cfg.calRaw[i + 1]) i++; }
  float r0 = cfg.calRaw[i], r1 = cfg.calRaw[i + 1], p0 = cfg.calMpa[i], p1 = cfg.calMpa[i + 1];
  if (fabsf(r1 - r0) < 1e-3f) return p0;
  return p0 + (raw - r0) * (p1 - p0) / (r1 - r0);
}

// ============================================================================
//  6. 알림 보내기 (앱 + 휴대폰 푸시)
// ============================================================================
static void queuePush(const String& title, const String& msg, uint8_t prio, const char* tags) {
  if (!NTFY_ENABLED) return;
  pushTitle = title; pushMsg = msg; pushPrio = prio; pushTags = tags;
  pushPending = true; pushTries = 0; pushNextTry = 0;
  lastPushSec = nowSec();
}

static void pushLoop() {
  if (!pushPending || WiFi.status() != WL_CONNECTED) return;
  if ((int32_t)(millis() - pushNextTry) < 0) return;
  String body = String("{\"topic\":\"") + NTFY_TOPIC + "\",\"title\":\"" + jsonEscape(pushTitle) +
                "\",\"message\":\"" + jsonEscape(pushMsg) + "\",\"priority\":" + pushPrio +
                ",\"tags\":[\"" + pushTags + "\"]}";
  BearSSL::WiFiClientSecure client;
  client.setInsecure();               // 시연용으로 인증서 확인 생략
  client.setTimeout(8000);
  HTTPClient https;
  int code = -1;
  if (https.begin(client, "https://ntfy.sh/")) {
    https.addHeader("Content-Type", "application/json");
    code = https.POST(body);
    https.end();
  }
  Serial.printf("[푸시] 결과 %d (200이면 성공)\n", code);
  if (code >= 200 && code < 300) { pushPending = false; return; }
  if (++pushTries >= 3) { pushPending = false; Serial.println(F("[푸시] 3번 실패 - 포기")); return; }
  pushNextTry = millis() + 5000UL * pushTries;
}

static void publishAlert(const char* type, const String& msg) {
  String j = String("{\"id\":\"") + DEVICE_ID + "\",\"name\":\"" + jsonEscape(DEVICE_NAME) +
             "\",\"type\":\"" + type + "\",\"p\":" + (isnan(pressure) ? String("null") : String(pressure, 3)) +
             ",\"msg\":\"" + jsonEscape(msg) + "\"}";
  if (mqtt.connected()) mqtt.publish(tAlert, j.c_str(), false);
  Serial.printf("[알림] %s : %s\n", type, msg.c_str());
}

static String rangeText() { return String("정상 ") + fmtMpa(cfg.lowMpa) + "~" + fmtMpa(cfg.highMpa) + " MPa"; }

static void onStatusChange(Status from, Status to) {
  acked = false;
  String head = String("[") + DEVICE_ID + "] ";
  String msg;
  switch (to) {
    case ST_LOW:
      msg = "압력계 바늘이 녹색(정상) 구간을 벗어났습니다. 압력이 부족하거나 과한지 점검하세요.";
      publishAlert("LOW", msg);
      queuePush(head + "점검 필요 경보", String(DEVICE_NAME) + "\n" + msg, 5, "rotating_light");
      break;
    case ST_HIGH:
      msg = String("과압: ") + fmtMpa(pressure) + " MPa (" + rangeText() + "). 압력을 낮추세요.";
      publishAlert("HIGH", msg);
      queuePush(head + "과압 경보", String(DEVICE_NAME) + "\n" + msg, 5, "warning");
      break;
    case ST_FAULT:
      msg = "색상 센서(TCS3200) 신호가 없습니다. 센서 선 연결을 확인하세요.";
      publishAlert("FAULT", msg);
      queuePush(head + "센서 이상", String(DEVICE_NAME) + "\n" + msg, 4, "wrench");
      break;
    case ST_NORMAL:
      if (from == ST_LOW || from == ST_HIGH || from == ST_FAULT) {
        msg = "바늘이 녹색(정상) 구간으로 돌아왔습니다.";
        queuePush(head + "정상 복귀", String(DEVICE_NAME) + "\n" + msg, 3, "white_check_mark");
      } else {
        msg = "정상: 바늘이 녹색 구간 안에 있습니다.";
      }
      publishAlert("NORMAL", msg);
      break;
    case ST_UNCAL:
      publishAlert("UNCAL", "아직 기준을 기록하지 않았습니다. 앱의 '보정·관리'에서 정상/저압 상태를 기록하세요.");
      break;
    default: break;
  }
}

// ============================================================================
//  7. 상태 판단
// ============================================================================
// 경보 기준선: 정상 값에서 저압 값 쪽으로 '민감도 %'만큼 간 지점 (민감도 50 = 딱 중간)
static uint8_t tcsSensPct() { return (cfg.tcsSens >= 5 && cfg.tcsSens <= 95) ? cfg.tcsSens : 50; }
static float tcsLine() {
  uint8_t f = cfg.tcsFeat;
  return cfg.tcsNorm[f] + (cfg.tcsLow[f] - cfg.tcsNorm[f]) * tcsSensPct() / 100.0f;
}

static Status classify() {
  if (sensorFault || !featInit) return ST_FAULT;
  if (!tcsTaughtBoth()) return ST_UNCAL;
  // 기준선보다 '저압 쪽'으로 얼마나 넘어갔는지 (여유만큼 넘어가야 판단이 바뀜 -> 깜빡임 방지)
  float diff = fabsf(cfg.tcsLow[cfg.tcsFeat] - cfg.tcsNorm[cfg.tcsFeat]);
  float margin = 0.08f * diff;                       // 깜빡임 방지 여유
  float d = (featFilt[cfg.tcsFeat] - tcsLine()) * cfg.tcsDir;
  if (official == ST_LOW) return d > -margin ? ST_LOW : ST_NORMAL;
  return d > margin ? ST_LOW : ST_NORMAL;
}

static void evaluate() {
  pressure = NAN;                                  // TCS 버전은 압력 숫자를 재지 않음 (바늘 위치만 판단)
  Status cand = classify();
  uint32_t now = millis();
  if (cand == official) { pendingSt = cand; pendingSince = now; return; }
  if (cand != pendingSt) { pendingSt = cand; pendingSince = now; return; }
  if (now - pendingSince >= CONFIRM_MS) {          // 3초 이상 계속되면 확정
    Status from = official;
    official = cand;
    onStatusChange(from, official);
  }
}

static void everySecond() {
  // 급격한 압력 저하 (소화기를 사용했거나 크게 샐 때)
  if (!isnan(pressure) && official != ST_FAULT) {
    hist[histIdx] = pressure; histIdx = (histIdx + 1) % HIST_LEN;
    if (histCount < HIST_LEN) histCount++;
    uint16_t w = cfg.rapidWinS; if (w >= HIST_LEN) w = HIST_LEN - 1;
    if (histCount > w) {
      float past = hist[(histIdx + HIST_LEN - 1 - w) % HIST_LEN];
      float drop = past - pressure;
      if (drop >= cfg.rapidDropMpa && millis() - lastRapidAlertMs > 30000) {
        lastRapidAlertMs = millis();
        String msg = String("급격한 압력 저하: ") + w + "초 동안 " + fmtMpa(drop) + " MPa 감소 (" +
                     fmtMpa(past) + " -> " + fmtMpa(pressure) + "). 소화기 사용 또는 누설 의심.";
        publishAlert("RAPID_DROP", msg);
        queuePush(String("[") + DEVICE_ID + "] 급격한 압력 저하", String(DEVICE_NAME) + "\n" + msg, 5, "chart_with_downwards_trend");
      }
    }
  } else histCount = 0;

  // 경보를 아무도 확인 안 하면 10분마다 다시 알림
  if ((official == ST_LOW || official == ST_HIGH || official == ST_FAULT) && !acked && nowSec() - lastPushSec > REMIND_MS / 1000) {
    String msg = String("경보가 계속되고 있습니다 (") + statusKo(official) + ").";
    publishAlert("REMIND", msg);
    queuePush(String("[") + DEVICE_ID + "] 경보 계속", String(DEVICE_NAME) + "\n" + msg, 4, "bell");
  }
}

// ============================================================================
//  8. 명령어 (시리얼 모니터 또는 앱에서 보냄)
// ============================================================================
static String helpText() {
  return F(
    "명령어 목록 (TCS3200 버전)\n"
    " status            지금 상태 보기\n"
    " raw               색상 센서 값 보기\n"
    " tcs normal        지금(바늘이 녹색 구간)을 '정상 상태'로 기록\n"
    " tcs low           지금(압력을 빼서 바늘이 녹색 밖)을 '저압 상태'로 기록\n"
    " tcs show          기록한 값 보기\n"
    " tcs sens 30       민감도 바꾸기 (신호가 30%를 넘으면 경보, 기본 50)\n"
    " tcs clear         기록 지우기\n"
    " ack               경보 확인 (다시 알림 멈춤)\n"
    " test              시험용 알림 보내기\n"
    " reset             모든 설정 처음으로\n"
    " reboot            다시 켜기");
}

static String tcsShowText() {
  String s = String("기록 상태: 정상 ") + ((cfg.tcsTaught & 1) ? "O" : "X") + ", 저압 " + ((cfg.tcsTaught & 2) ? "O" : "X");
  if (cfg.tcsTaught & 1) s += String("\n 정상: ") + featText(cfg.tcsNorm);
  if (cfg.tcsTaught & 2) s += String("\n 저압: ") + featText(cfg.tcsLow);
  if (tcsTaughtBoth()) s += String("\n 판단 기준: ") + featName(cfg.tcsFeat) + "  기준선 " + String(tcsLine(), 1) +
                            "  (민감도 " + tcsSensPct() + "%: 신호가 " + tcsSensPct() + "% 넘으면 경보)" +
                            "\n 지금 " + featName(cfg.tcsFeat) + " " + String(featFilt[cfg.tcsFeat], 1) + "  신호 " + (isnan(sig) ? String("--") : String(sig, 0) + "%");
  return s;
}

static String calListText() {
  String s = String("보정점 ") + cfg.nCal + "개";
  for (int i = 0; i < cfg.nCal; i++) s += String("\n #") + i + "  숫자=" + String(cfg.calRaw[i], 1) + "  ->  " + String(cfg.calMpa[i], 2) + " MPa";
  if (!calMonotonic()) s += "\n 주의: 압력이 오르는데 숫자가 오르락내리락합니다. 연결이 헐겁거나 미끄러지는지 확인하세요.";
  return s;
}

static String statusText() {
  return String(DEVICE_ID) + "  상태=" + statusKo(official) + "  신호=" + (isnan(sig) ? String("--") : String(sig, 0) + "%") +
         "  (0%=정상 위치, 100%=저압 위치)  기록=" + (tcsTaughtBoth() ? "완료" : "필요") + "  와이파이=" +
         (WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String("끊김")) + "  서버=" + (mqtt.connected() ? "연결" : "끊김");
}

static String handleCommand(String line) {
  line.trim();
  String lc = line; lc.toLowerCase();
  if (lc.length() == 0) return "";
  if (lc == "help" || lc == "?") return helpText();
  if (lc == "status") return statusText();
  if (lc == "raw") return sensorFault || !featInit ? String("센서 신호 없음 (선 확인)") : String("지금: ") + featText(featFilt) + "  신호=" + (isnan(sig) ? String("--") : String(sig, 0) + "%");
  if (lc == "tcs normal" || lc == "tcs low") {
    bool low = lc == "tcs low";
    float v[NF];
    if (!tcsCapture(v)) return "센서 신호가 없어 기록하지 못했습니다. TCS3200 선을 확인하세요.";
    for (int i = 0; i < NF; i++) { if (low) cfg.tcsLow[i] = v[i]; else cfg.tcsNorm[i] = v[i]; }
    cfg.tcsTaught |= low ? 2 : 1;
    String r = String(low ? "저압 상태 기록: " : "정상 상태 기록: ") + featText(v);
    if (tcsTaughtBoth()) r += String("\n") + tcsLearn();
    else r += low ? "\n이제 바늘이 녹색 구간에 있을 때 '정상 상태 기록'을 누르세요." : "\n이제 공기를 빼서 바늘이 녹색 구간 밖(0 쪽)으로 내려갔을 때 '저압 상태 기록'을 누르세요.";
    cfgSave();
    return r;
  }
  if (lc == "tcs show") return tcsShowText();
  if (lc.startsWith("tcs sens")) {
    String a = lc.substring(8); a.trim();
    int v = a.toInt();
    if (v < 5 || v > 95) return String("민감도는 5~95 사이로 입력하세요 (예: tcs sens 30). 지금 민감도 ") + tcsSensPct() + "%";
    cfg.tcsSens = (uint8_t)v; cfgSave();
    return String("민감도를 ") + v + "%로 바꿨습니다. 이제 신호가 " + v + "%를 넘으면(3초 유지) 경보합니다. 숫자가 작을수록 민감해요.\n" + tcsShowText();
  }
  if (lc == "tcs clear") { cfg.tcsTaught = 0; cfgSave(); return "기록을 지웠습니다. 정상/저압 상태를 다시 기록하세요."; }
  if (lc.startsWith("cal") || lc.startsWith("th ")) return "TCS3200 버전에서는 'tcs normal'(정상 상태 기록)과 'tcs low'(저압 상태 기록)를 씁니다.";

  if (lc.startsWith("cal add")) {
    String arg = lc.substring(7); arg.trim();
    float mpa = arg.toFloat();
    if (arg.length() == 0 || mpa < 0 || mpa > 5) return "쓰는 법: cal add 0.70";
    if (sensorFault || isnan(rawFilt)) return "센서 이상 상태라 보정할 수 없습니다. 선을 확인하세요.";
    if (cfg.nCal >= MAX_CAL) return "보정점은 8개까지입니다. cal clear 로 지우고 다시 하세요.";
    float r = rawFilt;
    for (int i = 0; i < cfg.nCal; i++) {
      if (fabsf(cfg.calRaw[i] - r) < 3.0f && fabsf(cfg.calMpa[i] - mpa) > 0.02f)
        return String("거부: 압력이 다른데 숫자(") + String(r, 1) + ")가 #" + i + "번 보정점과 거의 같습니다. "
               "압력이 실제로 바뀌었는지, 센서 연결부에서 공기가 새지 않는지 확인하세요.";
      if (fabsf(cfg.calMpa[i] - mpa) < 0.005f) { cfg.calRaw[i] = r; calSort(); cfgSave(); return String("보정점 갱신: ") + String(mpa, 2) + " MPa = 숫자 " + String(r, 1) + "\n" + calListText(); }
    }
    cfg.calRaw[cfg.nCal] = r; cfg.calMpa[cfg.nCal] = mpa; cfg.nCal++;
    calSort(); cfgSave();
    return String("보정점 추가: ") + String(mpa, 2) + " MPa = 숫자 " + String(r, 1) + "\n" + calListText();
  }
  if (lc == "cal list") return calListText();
  if (lc.startsWith("cal del")) {
    int k = lc.substring(7).toInt();
    if (k < 0 || k >= cfg.nCal) return "번호가 없습니다. cal list 로 번호를 확인하세요.";
    for (int i = k; i < cfg.nCal - 1; i++) { cfg.calRaw[i] = cfg.calRaw[i + 1]; cfg.calMpa[i] = cfg.calMpa[i + 1]; }
    cfg.nCal--; cfgSave();
    return calListText();
  }
  if (lc == "cal clear") { cfg.nCal = 0; cfgSave(); return "보정점을 모두 지웠습니다."; }
  if (lc.startsWith("th ")) {
    float a = NAN, b = NAN;
    if (sscanf(lc.c_str() + 3, "%f %f", &a, &b) != 2 || !(a < b)) return "쓰는 법: th 0.70 0.98";
    cfg.lowMpa = a; cfg.highMpa = b; cfgSave();
    return String("정상 범위: ") + rangeText();
  }
  if (lc == "ack") { acked = true; publishAlert("ACK", "경보 확인됨 - 다시 알림 멈춤"); return "경보 확인 처리했습니다."; }
  if (lc == "test") {
    String msg = String("시험 알림입니다. 지금 상태: ") + statusKo(official);
    publishAlert("TEST", msg);
    queuePush(String("[") + DEVICE_ID + "] 시험 알림", String(DEVICE_NAME) + "\n" + msg, 3, "test_tube");
    return "시험 알림을 보냈습니다.";
  }
  if (lc == "reset") { cfgDefaults(); cfgSave(); official = ST_INIT; return "설정을 처음 상태로 되돌렸습니다."; }
  if (lc == "reboot") { Serial.println(F("다시 켭니다...")); delay(300); ESP.restart(); }
  return String("모르는 명령입니다: ") + line + "  (help 를 입력해 보세요)";
}

static void respond(const String& s) {
  if (s.length() == 0) return;
  Serial.println(s);
  if (mqtt.connected()) mqtt.publish(tResp, s.c_str(), false);
}

static void serialLoop() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { if (buf.length()) { Serial.printf("> %s 입력 받음\n", buf.c_str()); respond(handleCommand(buf)); buf = ""; } }
    else if (buf.length() < 80) buf += c;
  }
}

// ============================================================================
//  9. 인터넷 연결 (와이파이 + MQTT 중계 서버)
// ============================================================================
static void mqttCallback(char* topic, byte* payload, unsigned int len) {
  (void)topic;
  String s; s.reserve(len);
  for (unsigned int i = 0; i < len && i < 80; i++) s += (char)payload[i];
  pendingCmd = s;                    // 실제 처리는 loop()에서
}

static void publishState() {
  if (!mqtt.connected()) return;
  String j; j.reserve(360);
  j += "{\"id\":\""; j += DEVICE_ID;
  j += "\",\"name\":\""; j += jsonEscape(DEVICE_NAME);
  j += "\",\"p\":"; j += isnan(pressure) ? String("null") : String(pressure, 3);
  j += ",\"raw\":"; j += isnan(rawFilt) ? String("null") : String(rawFilt, 1);
  j += ",\"kind\":\"tcs\",\"sig\":"; j += isnan(sig) ? String("null") : String(sig, 1);
  j += ",\"taught\":"; j += cfg.tcsTaught;
  j += ",\"sens\":"; j += tcsSensPct();
  j += ",\"st\":\""; j += statusCode(official);
  j += "\",\"low\":"; j += String(cfg.lowMpa, 3);
  j += ",\"high\":"; j += String(cfg.highMpa, 3);
  j += ",\"max\":"; j += String(GAUGE_MAX_MPA, 2);
  j += ",\"cal\":"; j += cfg.nCal;
  j += ",\"ack\":"; j += acked ? 1 : 0;
  j += ",\"rssi\":"; j += WiFi.RSSI();
  j += ",\"up\":"; j += millis() / 1000;
  j += ",\"mode\":\""; j += SLEEP_MODE ? "sleep" : "live";
  j += "\",\"next\":"; j += nextReportSec;
  j += ",\"fw\":\"" FW_VERSION "\"}";
  bool ok = mqtt.publish(tState, j.c_str(), true);   // retained: 앱을 새로 열어도 최신값 표시
  // 절전 모드: 상태가 확정된 뒤 한 번 보고했으면 그 시각을 기억 (이후 잠들 준비)
  if (ok && SLEEP_MODE && settledPublishMs == 0 && official != ST_INIT && pendingSt == official &&
      millis() > CONFIRM_MS + 1500)
    settledPublishMs = millis();
}

static void mqttConnect() {
  String cid = String("ext-") + DEVICE_ID + "-" + String(ESP.getChipId(), HEX);
  Serial.print(F("[서버] 접속 시도... "));
  // 전원이 갑자기 꺼지면 서버가 대신 "0"(연결 끊김)을 알려줌.
  // 절전 모드에서는 세션을 유지해서, 자는 동안 앱이 보낸 명령을 깨어났을 때 받을 수 있게 함.
  bool cleanSession = !SLEEP_MODE;
  if (mqtt.connect(cid.c_str(), NULL, NULL, tOnline, 1, true, "0", cleanSession)) {
    Serial.println(F("성공"));
    mqttEverConnected = true;
    mqtt.publish(tOnline, "1", true);
    mqtt.subscribe(tCmd, 1);
    publishState();
  } else {
    Serial.printf("실패 (코드 %d)\n", mqtt.state());
  }
}

static void networkLoop() {
  static uint32_t lastWifiTry = 0, lastMqttTry = 0;
  static bool wasConnected = false;
  uint32_t now = millis();
  if (WiFi.status() != WL_CONNECTED) {
    if (wasConnected) { Serial.println(F("[와이파이] 끊김")); wasConnected = false; }
    if (now - lastWifiTry > 15000 || lastWifiTry == 0) {
      lastWifiTry = now;
      Serial.println(F("[와이파이] 접속 시도..."));
      wifiMulti.run(2000);
    }
    return;
  }
  if (!wasConnected) {
    wasConnected = true;
    Serial.printf("[와이파이] 연결됨: %s\n", WiFi.SSID().c_str());
  }
  if (!mqtt.connected()) {
    if (now - lastMqttTry > 5000 || lastMqttTry == 0) { lastMqttTry = now; mqttConnect(); }
  } else mqtt.loop();
}

// 보드 파란 LED로 상태 표시 (LOW = 켜짐)
static void ledLoop() {
  uint32_t t = millis();
  bool on;
  if (WiFi.status() != WL_CONNECTED || !mqtt.connected()) on = (t % 1000) < 500;          // 1초 깜빡: 인터넷 연결 중
  else switch (official) {
    case ST_NORMAL: on = (t % 3000) < 60; break;                                         // 3초에 한 번 반짝: 정상
    case ST_LOW: case ST_HIGH: on = (t % 200) < 100; break;                               // 빠르게 깜빡: 경보
    case ST_FAULT: { uint32_t m = t % 1500; on = m < 100 || (m > 250 && m < 350); break; } // 두 번씩: 센서 이상
    default: on = (t % 2000) < 1000; break;                                              // 느리게: 보정 필요
  }
  digitalWrite(PIN_LED, on ? LOW : HIGH);
}

// ============================================================================
//  9-2. 절전 모드 (딥슬립)
// ============================================================================
static void rtcLoad() {
  rst_info* ri = ESP.getResetInfoPtr();
  wokeFromSleep = ri && ri->reason == REASON_DEEP_SLEEP_AWAKE;
  ESP.rtcUserMemoryRead(0, (uint32_t*)&rtc, sizeof(rtc));
  if (!wokeFromSleep || rtc.magic != RTC_MAGIC || rtc.official > ST_FAULT) {
    // 처음 켰거나 RESET 버튼을 누른 경우: 새로 시작
    memset(&rtc, 0, sizeof(rtc));
    rtc.magic = RTC_MAGIC;
    rtc.official = ST_INIT;
    rtc.lastPressure = NAN;
    wokeFromSleep = false;
  }
  rtc.cycles++;
  if (wokeFromSleep) {
    official = pendingSt = statusAtBoot = (Status)rtc.official;   // 지난번 상태에서 이어서 판단
    acked = rtc.acked;
    lastPushSec = rtc.lastPushSec;
    prevPressure = rtc.lastPressure;
  }
}

static void rtcSave(uint32_t sleepSec) {
  // 이번에 바뀐 상태를 알리지 못했으면(와이파이 실패 등) 지난 상태로 저장해서 다음에 다시 알림
  bool undelivered = pushPending || (official != statusAtBoot && !mqttEverConnected);
  rtc.official = undelivered ? (uint8_t)statusAtBoot : (uint8_t)official;
  rtc.acked = acked;
  rtc.lastPushSec = lastPushSec;
  if (!isnan(pressure) && official != ST_FAULT) rtc.lastPressure = pressure;
  rtc.clockSec += millis() / 1000 + sleepSec;
  ESP.rtcUserMemoryWrite(0, (uint32_t*)&rtc, sizeof(rtc));
}

static uint16_t plannedSleepMinutes() {
  bool alarm = official == ST_LOW || official == ST_HIGH || official == ST_FAULT;
  uint16_t m = alarm ? ALARM_SLEEP_MINUTES : SLEEP_MINUTES;
  return m < SLEEP_MINUTES ? m : SLEEP_MINUTES;
}

// 지난번 깨어났을 때보다 압력이 크게 줄었으면 알림 (자는 동안 사용·누설)
static void crossWakeCheck() {
  if (crossChecked || !wokeFromSleep) return;
  if (official == ST_INIT || pendingSt != official || millis() < CONFIRM_MS + 1500) return;
  crossChecked = true;
  if (isnan(prevPressure) || isnan(pressure) || official == ST_FAULT || cfg.nCal < 2) return;
  float drop = prevPressure - pressure;
  if (drop >= cfg.rapidDropMpa) {
    String msg = String("지난 측정(약 ") + SLEEP_MINUTES + "분 전)보다 " + fmtMpa(drop) + " MPa 감소 (" +
                 fmtMpa(prevPressure) + " -> " + fmtMpa(pressure) + "). 소화기 사용 또는 누설 의심.";
    publishAlert("RAPID_DROP", msg);
    queuePush(String("[") + DEVICE_ID + "] 압력 감소 감지", String(DEVICE_NAME) + "\n" + msg, 5, "chart_with_downwards_trend");
  }
}

static bool readyToSleep() {
  uint32_t now = millis();
  uint32_t limit = wokeFromSleep ? MAX_AWAKE_MS : FIRST_BOOT_AWAKE_MS;
  if (now > limit) return true;                         // 시간 초과 (와이파이가 안 될 때도 배터리 보호)
  if (!wokeFromSleep) return false;                     // 처음 켰을 때는 1분 동안 깨어 있음
  if (official == ST_INIT || pendingSt != official) return false;   // 아직 측정·판정 중
  if (pushPending) return false;                        // 휴대폰 알림 보내는 중
  if (settledPublishMs == 0) return false;              // 앱에 아직 보고 안 함
  if (now - settledPublishMs < CMD_WINDOW_MS) return false;   // 앱 명령 기다리는 중
  if (now - lastCmdMs < CMD_WINDOW_MS) return false;
  return true;
}

static void goToSleep() {
  uint16_t mins = plannedSleepMinutes();
  uint32_t sec = (uint32_t)mins * 60UL;
  uint32_t maxSec = (uint32_t)(ESP.deepSleepMax() / 1000000ULL);   // ESP8266은 한 번에 약 3시간까지만 잘 수 있음
  if (sec > maxSec) { sec = maxSec; mins = sec / 60; }
  nextReportSec = sec;
  if (mqtt.connected()) {
    publishState();                                     // 마지막 상태 + "몇 초 뒤 다시 옴"
    mqtt.publish(tOnline, "sleep", true);               // 앱에게: 끊긴 게 아니라 자는 중
    mqtt.loop();
    delay(100);
    mqtt.disconnect();                                  // 정상 종료 (연결 끊김 경보가 안 울리게)
  }
  rtcSave(sec);
  Serial.printf("[절전] %u분 동안 잠듭니다. (D0-RST 점퍼선이 있어야 깨어납니다)\n", mins);
  Serial.flush();
  digitalWrite(PIN_LED, HIGH);
  WiFi.disconnect(true);
  delay(10);
  ESP.deepSleep((uint64_t)sec * 1000000ULL);
}

static void sleepLoop() {
  crossWakeCheck();
  nextReportSec = (uint32_t)plannedSleepMinutes() * 60UL;
  if (readyToSleep()) goToSleep();
}

// ============================================================================
// 10. 시작 / 반복
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.printf("=== 소화기 압력 알림 장치 %s (%s) ===\n", FW_VERSION, DEVICE_ID);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  pinMode(PIN_S0, OUTPUT); pinMode(PIN_S1, OUTPUT); pinMode(PIN_S2, OUTPUT); pinMode(PIN_S3, OUTPUT);
  pinMode(PIN_TCS_OUT, INPUT);
  digitalWrite(PIN_S0, HIGH); digitalWrite(PIN_S1, LOW);   // 출력 속도 20%
  cfgLoad();
  rtcLoad();
  if (SLEEP_MODE) {
    Serial.printf("[절전 모드] %u분마다 깨어남 (%s, %lu번째)\n", SLEEP_MINUTES,
                  wokeFromSleep ? "잠에서 깨어남" : "처음 켜짐 - 1분간 깨어 있음", (unsigned long)rtc.cycles);
  }

  snprintf(tState,  sizeof(tState),  "%s/ext/%s/state",  TOPIC_PREFIX, DEVICE_ID);
  snprintf(tAlert,  sizeof(tAlert),  "%s/ext/%s/alert",  TOPIC_PREFIX, DEVICE_ID);
  snprintf(tOnline, sizeof(tOnline), "%s/ext/%s/online", TOPIC_PREFIX, DEVICE_ID);
  snprintf(tCmd,    sizeof(tCmd),    "%s/ext/%s/cmd",    TOPIC_PREFIX, DEVICE_ID);
  snprintf(tResp,   sizeof(tResp),   "%s/ext/%s/resp",   TOPIC_PREFIX, DEVICE_ID);

  WiFi.mode(WIFI_STA);
  for (auto& c : WIFI_CREDENTIALS) wifiMulti.addAP(c[0], c[1]);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(mqttCallback);
  mqtt.setBufferSize(768);
  mqtt.setKeepAlive(30);
  mqtt.setSocketTimeout(5);

  Serial.println(tcsShowText());
  Serial.println(F("help 를 입력하면 명령어 목록이 나옵니다."));
}

void loop() {
  static uint32_t tSample = 0, tEval = 0, tSec = 0, tPub = 0;
  static Status lastPublished = ST_INIT;
  uint32_t now = millis();

  if (now - tSample >= 200) { tSample = now; tcsSample(); }     // 0.2초마다 색상 센서 읽기
  if (now - tEval >= 500)   { tEval = now; evaluate(); }
  if (now - tSec >= 1000)   { tSec = now; everySecond(); }

  networkLoop();
  if (pendingCmd.length()) { String c = pendingCmd; pendingCmd = ""; lastCmdMs = millis(); respond(handleCommand(c)); }
  serialLoop();

  if (now - tPub >= PUBLISH_MS || official != lastPublished) { tPub = now; lastPublished = official; publishState(); }
  pushLoop();
  ledLoop();
  if (SLEEP_MODE) sleepLoop();
}
