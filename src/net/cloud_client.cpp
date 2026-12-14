#include "cloud_client.h"
#include "../log/dev_log.h"

#include <HTTPClient.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <esp_system.h>
#include <string.h>
#include <time.h>

#include "OTA_Manager.h"
#include "cloud_certs.h"
#include "cloud_core.h"
#include "hw/config.h"
#include "io/current_sensor.h"
#include "io/relay.h"
#include "io/relay_core.h"
#include "schedule.h"
#include "wg_tunnel.h"

using namespace evse_cloud;

extern int g_chargeMode;
extern uint32_t g_manualStopAlertUntilMs;
extern uint32_t g_manualStopAutoResumeAtMs;

namespace {

constexpr const char* kPrefsNs = "evsecloud";
constexpr const char* kDefaultUrl = "https://sarj.rotosis.com";
constexpr uint32_t kOnlineWindowMs = 15000;   // sunucunun "cevrimici" esigiyle ayni

// NVS'deki ayar (anahtar dahil). Yalnizca bu dosyada; disari asla kopyalanmaz.
struct Config {
  bool on = true;
  char code[17] = "";            // bos = varsayilan (MAC son 6 hane)
  char url[kUrlMax] = "";        // bos = varsayilan
  char secret[kSecretLen + 1] = "";
};

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

Config s_cfg;                    // s_mux ile korunur
uint32_t s_cfgGen = 0;           // ayar degisince artar (gorev baglantiyi yeniler)
volatile bool s_requireStart = false;
char s_macCode[7] = "";

// Ana dongu -> gorev
Telemetry s_tel;
bool s_telValid = false;

// Gorev <-> ana dongu komut yuvasi
bool s_cmdPending = false;
bool s_cmdDone = false;
int64_t s_cmdId = 0;
CmdType s_cmdType = CmdType::None;
bool s_cmdOk = false;
CalibCmd s_cmdCalib;             // type == Calib
uint32_t s_cmdLogSince = 0;      // type == Log

// Uzaktan bakim (fw 1.1.76+). s_mux ile korunur.
// Yeniden baslatma: 0 yok, 1 kabul edildi (ack bekleniyor), 2 baslat (ana dongu guvenli anda yapar).
uint8_t s_rebootState = 0;
uint32_t s_rebootArmedAtMs = 0;
// Bekleyen eylem: Reboot ya da Ota (fw 1.1.77: OTA kurulumu ayni guvenli akisla tetiklenir)
CmdType s_rebootKind = CmdType::Reboot;
// Ana dongu -> gorev: son CP olcumu (cloud_set_cp)
bool s_cpValid = false;
float s_cpHigh = 0, s_cpLow = 0, s_adcHigh = 0, s_adcLow = 0;
// Ana dongu -> gorev: OTA durumu kopyasi (OTA_Manager yalniz ana dongude okunur)
char s_otaSt[41] = "";
char s_otaErr[81] = "";
char s_otaRv[25] = "";
bool s_logResendPending = false;
uint32_t s_logResendFrom = 0;
// Tani (cloud_init'te bir kez)
const char* s_rstName = "UNKNOWN";
uint32_t s_bootId = 0;

// Gorev -> ana dongu: sunucu seans bildirimi (her gecerli yoklamada bir kez tuketilir)
bool s_verdictPending = false;
SessionVerdict s_verdict = SessionVerdict::Unknown;
int64_t s_verdictSid = 0;
// Fis cikis sayaci (ana dongu artirir) ve sunucuya "A" bildirilmis son sayac (gorev yazar).
// Esit degilse fis cikip takilmis ama sunucu A'yi henuz gormemistir: "aktif seans" eski takmaya aittir.
uint32_t s_unplugGen = 0;        // yalnizca ana dongu yazar
uint32_t s_telUnplugGen = 0;     // s_mux; s_tel ile birlikte
uint32_t s_aReportedGen = 0;     // s_mux

// Gorev -> herkes (durum)
bool s_everOk = false;
uint32_t s_lastOkMs = 0;
int s_lastHttp = 0;
uint32_t s_failures = 0;
const char* s_phase = "ayar_yok";
int64_t s_lastCmdId = 0;
bool s_lastCmdOk = false;
CmdType s_lastCmdType = CmdType::None;

// Yalnizca ana dongu
SafeGate s_gate;
bool s_prevPermit = true;   // ilk turda izin yoksa da role guvenle birakilsin
bool s_softStop = false;
uint32_t s_softStopAtMs = 0;
bool s_cloudStopLatched = false;
volatile bool s_paused = false;

void setPhase(const char* p) {
  portENTER_CRITICAL(&s_mux);
  s_phase = p;
  portEXIT_CRITICAL(&s_mux);
}

void ensureMacCode() {
  if (s_macCode[0]) return;
  uint8_t mac[6] = {0};
  WiFi.macAddress(mac);
  snprintf(s_macCode, sizeof(s_macCode), "%02X%02X%02X", mac[3], mac[4], mac[5]);
}

// Kilit altinda cagrilir.
const char* effCode(const Config& c) { return c.code[0] ? c.code : s_macCode; }
const char* effUrl(const Config& c) { return c.url[0] ? c.url : kDefaultUrl; }
bool isActive(const Config& c) {
  return c.on && valid_secret(c.secret) && valid_station_code(effCode(c));
}

bool activeNow() {
  portENTER_CRITICAL(&s_mux);
  bool a = isActive(s_cfg);
  portEXIT_CRITICAL(&s_mux);
  return a;
}

// PWM bu turda kapatilir (cloud_loop false doner / STOP modu). Kontaktoru role modulu acar
// (relay_update_auto -> relay_core::off_decision): akim ~0 olunca, arac C/D'de kaldiysa en gec
// kSoftStopMaxWaitMs sonra. Burasi yalniz yedektir: o sure + B zaman asimi + pay sonra hala
// kapaliysa kosulsuz birakir.
static_assert(evse_relay::kOffSoftStopTimeoutMs == kSoftStopMaxWaitMs,
              "role yumusak durdurma suresi bulut ile ayni olmali");
constexpr uint32_t kSoftStopBackupMs = kSoftStopMaxWaitMs + evse_relay::kOffLoadTimeoutBMs + 500;

void beginSoftStop(uint32_t nowMs) {
  if (s_softStop) return;
  s_softStop = true;
  s_softStopAtMs = nowMs;
}

void serviceSoftStop(char st, uint32_t nowMs) {
  if (!s_softStop) return;
  uint32_t el = (uint32_t)(nowMs - s_softStopAtMs);
  bool drawing = (st == 'C' || st == 'D');
  if (drawing && el < kSoftStopMaxWaitMs) return;
  if (!relay_contacts_open()) {
    if (el < kSoftStopBackupMs) return;  // role modulu akim sifirlaninca acacak
    relay_force_off_now();
    LogOut.printf("[GATE] Guvenli durdurma: role YEDEK yoldan birakildi (%lu ms, durum=%c)\n", (unsigned long)el, st);
  } else {
    LogOut.printf("[GATE] Guvenli durdurma tamam: kontaktor acik (%lu ms, durum=%c)\n", (unsigned long)el, st);
  }
  s_softStop = false;
}

// Komutu mevcut sarj kontrol yoluna cevirir (g_chargeMode + guvenli mod kapisi). Donus = ackOk.
// Ana dongu baglaminda calisir (role/PWM/sensor erisimi guvenli).
bool applyCommand(CmdType type, const CalibCmd& calib, uint32_t logSince, char st, bool require, uint32_t nowMs) {
  switch (type) {
    case CmdType::Calib: {
#if CURRENT_SENSORS_ENABLED
      if (!calib.valid) {
        LogOut.println("[CLOUD] Uzaktan kalibrasyon REDDEDILDI: gecersiz/aralik disi deger");
        return false;
      }
      float c[kCalibFields];
      current_sensor_get_calibration(&c[0], &c[1], &c[2], &c[3], &c[4], &c[5]);
      float old[kCalibFields];
      memcpy(old, c, sizeof(c));
      for (int i = 0; i < kCalibFields; ++i)
        if (calib.has[i]) c[i] = calib.v[i];
      current_sensor_set_calibration(c[0], c[1], c[2], c[3], c[4], c[5]);  // NVS'ye de yazar
      LogOut.printf("[CLOUD] Uzaktan kalibrasyon uygulandi: ical %.3f/%.3f/%.3f (onceki %.3f/%.3f/%.3f), "
                    "ofset %.3f/%.3f/%.3f (onceki %.3f/%.3f/%.3f)\n",
                    c[0], c[1], c[2], old[0], old[1], old[2], c[3], c[4], c[5], old[3], old[4], old[5]);
      return true;
#else
      (void)calib;
      LogOut.println("[CLOUD] Uzaktan kalibrasyon REDDEDILDI: bu kartta akim sensoru yok");
      return false;
#endif
    }
    case CmdType::Reboot:
    case CmdType::Ota: {
      const char* what = (type == CmdType::Ota) ? "yazilim guncelleme (OTA)" : "yeniden baslatma";
      bool open = relay_contacts_open();
      if (!reboot_allowed(st, open, nowMs)) {
        LogOut.printf("[CLOUD] Uzaktan %s REDDEDILDI (durum=%c, kontaktor=%s, acik kalma=%lu sn)\n", what, st,
                      open ? "acik" : "KAPALI", (unsigned long)(nowMs / 1000UL));
        return false;
      }
      portENTER_CRITICAL(&s_mux);
      s_rebootState = 1;
      s_rebootKind = type;
      s_rebootArmedAtMs = nowMs;
      portEXIT_CRITICAL(&s_mux);
      LogOut.printf("[CLOUD] Uzaktan %s kabul edildi; onay sunucuya gidince guvenli anda baslatilacak\n", what);
      return true;
    }
    case CmdType::Log: {
      portENTER_CRITICAL(&s_mux);
      s_logResendPending = true;
      s_logResendFrom = logSince;
      portEXIT_CRITICAL(&s_mux);
      LogOut.printf("[CLOUD] Log istegi: %lu sirasindan sonrasi yeniden gonderilecek\n", (unsigned long)logSince);
      return true;
    }
    case CmdType::Start: {
      // Zamanlayici yasakli araliktaysa da kabul edilir: izin saklanir, aralik bitince baslar.
      bool ok = s_gate.on_start(st, require);
      if (ok) {
        // Panel AUTO ile ayni: manuel/bulut STOP kilidini kaldir.
        if (g_chargeMode == 2) g_chargeMode = 0;
        g_manualStopAlertUntilMs = 0;
        g_manualStopAutoResumeAtMs = 0;
        s_cloudStopLatched = false;
      }
      return ok;
    }
    case CmdType::Stop: {
      s_gate.on_stop();
      // Panel STOP ile ayni mod (2), ancak 60 sn sonra kendiliginden AUTO'ya donmez:
      // arac ayrilinca (A) AUTO'ya doner. requireCloudStart acikken izin de kalkar.
      g_chargeMode = 2;
      g_manualStopAutoResumeAtMs = 0;
      s_cloudStopLatched = true;
      beginSoftStop(nowMs);
      return true;
    }
    default:
      return false;  // set_limit ve bilinmeyen komutlar desteklenmiyor
  }
}

void rmKey(Preferences& p, const char* key) {
  if (p.isKey(key)) p.remove(key);
}

// Donus: NVS'ye yazildi ve geri okununca ayni (yeniden baslatma bunu sart kosar: ayni komut tekrar uygulanmasin).
bool persistLast(int64_t id, bool ok) {
  Preferences p;
  if (!p.begin(kPrefsNs, false)) return false;
  p.putLong64("lastId", id);
  p.putBool("lastOk", ok);
  p.putBool("hasLast", true);
  bool good = p.getLong64("lastId", 0) == id && p.getBool("hasLast", false) && p.getBool("lastOk", !ok) == ok;
  p.end();
  return good;
}

CommandTracker s_tracker;  // yalnizca bulut gorevi
int64_t s_rebootAckId = 0;          // yalnizca bulut gorevi: ack'i beklenen reboot komutu
uint32_t s_rebootAckWaitMs = 0;
constexpr uint32_t kRebootAckWaitMaxMs = 60000;  // ack teslim edilemezse (baglanti yok) en cok bu kadar beklenir

// Ana dongunun uyguladigi komutun sonucunu al (gorev baglami).
void collectAppliedResult() {
  bool done = false;
  int64_t id = 0;
  bool ok = false;
  CmdType type = CmdType::None;
  portENTER_CRITICAL(&s_mux);
  if (s_cmdPending && s_cmdDone) {
    done = true;
    id = s_cmdId;
    ok = s_cmdOk;
    type = s_cmdType;
    s_cmdPending = false;
    s_cmdDone = false;
    s_lastCmdId = id;
    s_lastCmdOk = ok;
    s_lastCmdType = type;
  }
  portEXIT_CRITICAL(&s_mux);
  if (!done) return;
  s_tracker.on_applied(id, ok);
  bool persisted = persistLast(id, ok);
  LogOut.printf("[CLOUD] Komut id=%lld tip=%s uygulandi, ok=%d%s\n", (long long)id, cmd_type_name(type), ok ? 1 : 0,
                persisted ? "" : " (NVS kaydi DOGRULANAMADI)");
  if ((type == CmdType::Reboot || type == CmdType::Ota) && ok) {
    if (persisted) {
      s_rebootAckId = id;
      s_rebootAckWaitMs = millis();
    } else {
      // Kayit yoksa yeniden baslama sonrasi ayni komut tekrar uygulanabilir: dongu riski, baslatma.
      portENTER_CRITICAL(&s_mux);
      s_rebootState = 0;
      portEXIT_CRITICAL(&s_mux);
      LogOut.println("[CLOUD] Uzaktan yeniden baslatma IPTAL: komut kimligi NVS'ye yazilamadi");
    }
  }
}

// Reboot ack'i sunucuya ulasti (ya da teslim edilemeden bekleme doldu): ana donguye "baslat" de.
void rebootAckProgress(bool deliveredNow, int64_t deliveredId) {
  if (s_rebootAckId == 0) return;
  bool timeout = (uint32_t)(millis() - s_rebootAckWaitMs) >= kRebootAckWaitMaxMs;
  if (!(deliveredNow && deliveredId == s_rebootAckId) && !timeout) return;
  s_rebootAckId = 0;
  portENTER_CRITICAL(&s_mux);
  if (s_rebootState == 1) s_rebootState = 2;
  portEXIT_CRITICAL(&s_mux);
}

const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO";
    default: return "UNKNOWN";
  }
}

void handleCommand(const PollResponse& r) {
  CommandTracker::Decision d = s_tracker.on_command(r.cmdId);
  if (d == CommandTracker::Decision::Apply) {
    portENTER_CRITICAL(&s_mux);
    s_cmdPending = true;
    s_cmdDone = false;
    s_cmdId = r.cmdId;
    s_cmdType = r.type;
    s_cmdCalib = r.calib;
    s_cmdLogSince = r.logSince;
    portEXIT_CRITICAL(&s_mux);
    LogOut.printf("[CLOUD] Komut alindi id=%lld tip=%s\n", (long long)r.cmdId, cmd_type_name(r.type));
  } else if (d == CommandTracker::Decision::ReAck) {
    LogOut.printf("[CLOUD] Komut id=%lld tekrar geldi: uygulanmadi, yeniden onaylanacak\n", (long long)r.cmdId);
  }
}

void cloudTask(void*) {
  static WiFiClientSecure client;
  static HTTPClient http;
  client.setCACert(kCloudRootCAs);              // dogrulama zorunlu; setInsecure YOK
  client.setHandshakeTimeout(6);                // sn
  http.setReuse(true);                           // keep-alive
  http.setConnectTimeout(4000);
  http.setTimeout(4000);

  static Config cfg;          // gorev kopyasi (anahtar dahil); her tur yenilenir
  static char url[kUrlMax + 24];
  // Govde: temel alanlar (~450) + tani (~130) + log parcasi (<= kLogFragMax). Sunucu siniri 32 KB.
  constexpr size_t kLogFragMax = 1200;
  static char body[2560];
  static char extra[512 + kLogFragMax];
  static char logRaw[kLogFragMax + 256];
  uint32_t logSent = 0;  // sunucuya teslim edilmis son log satiri (her acilista 0: tampon bastan gider)
  uint32_t usedGen = 0xFFFFFFFFu;
  int lastLoggedHttp = 0;

  for (;;) {
    bool active;
    uint32_t gen;
    portENTER_CRITICAL(&s_mux);
    cfg = s_cfg;
    gen = s_cfgGen;
    active = isActive(cfg);
    if (!cfg.code[0]) memcpy(cfg.code, s_macCode, sizeof(s_macCode));
    portEXIT_CRITICAL(&s_mux);

    if (gen != usedGen) {
      // Ayar degisti: eski baglantiyi kapat, oturum durumunu sifirla.
      bool first = (usedGen == 0xFFFFFFFFu);
      usedGen = gen;
      if (client.connected()) client.stop();
      if (!first) {
        // Istasyon kodu degistiyse NVS'deki komut gecmisi silinmistir; RAM'deki takip de yenilenir.
        Preferences p;
        bool hasLast = false, lastOk = false;
        int64_t lastId = 0;
        if (p.begin(kPrefsNs, true)) {
          hasLast = p.getBool("hasLast", false);
          lastId = p.getLong64("lastId", 0);
          lastOk = p.getBool("lastOk", false);
          p.end();
        }
        s_tracker = CommandTracker();
        s_tracker.restore(hasLast, lastId, lastOk);
      }
      portENTER_CRITICAL(&s_mux);
      s_everOk = false;
      s_failures = 0;
      s_lastHttp = 0;
      portEXIT_CRITICAL(&s_mux);
      lastLoggedHttp = 0;
    }
    if (!active) {
      memset(cfg.secret, 0, sizeof(cfg.secret));
      setPhase(cfg.on ? "ayar_yok" : "kapali");
      if (client.connected()) client.stop();
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    bool staOk = (WiFi.status() == WL_CONNECTED && WiFi.localIP()[0] != 0);
    if (!staOk) {
      setPhase("wifi_yok");
      rebootAckProgress(false, 0);  // kabul edilmis reboot: ack teslim edilemese de bekleme dolunca baslar
      if (client.connected()) client.stop();
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }
    // NTP schedule.cpp tarafindan baslatilir; saat gelmeden TLS denenmez.
    if ((int64_t)time(nullptr) < evse_sched::kMinValidEpoch) {
      setPhase("saat_bekleniyor");
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    collectAppliedResult();

    Telemetry t;
    bool telValid;
    uint32_t telGen;
    portENTER_CRITICAL(&s_mux);
    t = s_tel;
    telValid = s_telValid;
    telGen = s_telUnplugGen;
    portEXIT_CRITICAL(&s_mux);
    if (!telValid) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    snprintf(url, sizeof(url), "%s/api/device/poll", effUrl(cfg));
    Ack ack = s_tracker.pending_ack();

    // Tani + yeni log satirlari (fw 1.1.76+; eski sunucu yok sayar)
    {
      bool resend = false;
      uint32_t from = 0;
      portENTER_CRITICAL(&s_mux);
      if (s_logResendPending) {
        resend = true;
        from = s_logResendFrom;
        s_logResendPending = false;
      }
      portEXIT_CRITICAL(&s_mux);
      if (resend) logSent = from;
    }
    Diag dg;
    dg.rst = s_rstName;
    dg.rssi = WiFi.RSSI();
    dg.rssiValid = true;
    dg.upSec = millis() / 1000UL;
    dg.bootId = s_bootId;
    // OTA durumu: ana dongude (cloud_set_cp) alinan kopya; OTA_Manager String'lerine gorevden dokunulmaz.
    char otaSt[sizeof(s_otaSt)], otaErr[sizeof(s_otaErr)], otaRv[sizeof(s_otaRv)];
    portENTER_CRITICAL(&s_mux);
    memcpy(otaSt, s_otaSt, sizeof(otaSt));
    memcpy(otaErr, s_otaErr, sizeof(otaErr));
    memcpy(otaRv, s_otaRv, sizeof(otaRv));
    portEXIT_CRITICAL(&s_mux);
    if (otaSt[0]) {
      dg.otaSt = otaSt;
      dg.otaErr = otaErr;
      dg.otaRv = otaRv;
    }
    portENTER_CRITICAL(&s_mux);
    dg.cpValid = s_cpValid;
    dg.cpHigh = s_cpHigh;
    dg.cpLow = s_cpLow;
    dg.adcHigh = s_adcHigh;
    dg.adcLow = s_adcLow;
    portEXIT_CRITICAL(&s_mux);
    // fw 1.1.79: otomatik tunel - cihazin ACIK anahtari + sunucu ayar ozeti + el sikisma durumu
    char wgPub[45] = "", wgH[17] = "";
    bool wgUp = false;
    wg_report(wgPub, sizeof(wgPub), wgH, sizeof(wgH), &wgUp);
    if (wgPub[0]) {
      dg.wgPub = wgPub;
      dg.wgH = wgH;
      dg.wgUp = wgUp;
    }
    int el = build_diag_json(extra, sizeof(extra), dg);
    if (el < 0) { el = 0; extra[0] = '\0'; }
    uint32_t logLast = logSent;
    {
      uint32_t rl = 0, fs = 0, ns = 0;
      size_t rn = devlog_read(logSent, logRaw, sizeof(logRaw), &rl, &fs, &ns);
      if (rn > 0) build_log_json(extra + el, sizeof(extra) - (size_t)el, logRaw, rn, 40, &logLast);
    }
    int len = build_poll_json(body, sizeof(body), cfg.code, cfg.secret, t, OTA_Manager::currentVersion(), ack, extra);
    if (len <= 0) {
      // Guvenlik payi: log parcasi sigmadiysa yalniz tani ile dene (yoklama hicbir zaman log yuzunden durmasin)
      extra[el] = '\0';
      logLast = logSent;
      len = build_poll_json(body, sizeof(body), cfg.code, cfg.secret, t, OTA_Manager::currentVersion(), ack, extra);
    }
    memset(cfg.secret, 0, sizeof(cfg.secret));
    if (len <= 0) {
      setPhase("hata");
      vTaskDelay(pdMS_TO_TICKS(kBackoffMaxMs));
      continue;
    }

    int code = -1;
    bool parsedOk = false;
    PollResponse resp;
    if (http.begin(client, url)) {
      http.addHeader("Content-Type", "application/json");
      code = http.POST(reinterpret_cast<uint8_t*>(body), (size_t)len);
      if (code > 0) {
        int size = http.getSize();
        if (size <= 1024) {
          String s = http.getString();   // her durumda oku: baglanti yeniden kullanilabilsin
          if (code == 200) parsedOk = parse_poll_response(s.c_str(), s.length(), resp) && resp.ok;
        }
      }
      http.end();
    }
    memset(body, 0, sizeof(body));  // gizli anahtar tamponda kalmasin
    if (code <= 0) client.stop();   // tasima hatasi: temiz kapat, sonraki turda yeniden baglan

    // Bu sirada ayar degistiyse yaniti yok say (eski istasyon/anahtar).
    bool stale;
    portENTER_CRITICAL(&s_mux);
    stale = (s_cfgGen != usedGen);
    portEXIT_CRITICAL(&s_mux);
    if (stale) continue;

    uint32_t nowMs = millis();
    if (parsedOk) {
      if (ack.has) s_tracker.on_ack_delivered(ack.id);
      logSent = logLast;  // bu yoklamadaki log satirlari teslim edildi
      // Sunucunun atadigi tunel ayari (cloud_core'da tam dogrulandi); degistiyse NVS'ye yazilir.
      if (resp.hasWg)
        wg_apply_server_config(resp.wgAddr, resp.wgPub, resp.wgEp, resp.wgPort, resp.wgAllow, resp.wgKa, resp.wgH);
      // Yalnizca bu yanitta gelen (sunucuda hala gecerli) komut uygulanir.
      if (resp.hasCmd) handleCommand(resp);
    }
    rebootAckProgress(parsedOk && ack.has, ack.id);
    // Sunucu seans bildirimi: yalnizca gecerli yanitta ve komut yarisi yokken (aksi Unknown = izne dokunma).
    SessionVerdict verdict = session_verdict(parsedOk, resp, s_tracker.in_flight());
    portENTER_CRITICAL(&s_mux);
    if (parsedOk && resp.hasCmd) s_verdictPending = false;  // eski bildirim yeni komutun onune gecmesin
    if (verdict != SessionVerdict::Unknown) {
      s_verdict = verdict;
      s_verdictSid = resp.sessionId;
      s_verdictPending = true;
    }
    if (parsedOk && t.state == 'A') s_aReportedGen = telGen;  // sunucu fis cikisini gordu (seansi kapatti)
    s_lastHttp = code;
    if (parsedOk) {
      s_everOk = true;
      s_lastOkMs = nowMs;
      s_failures = 0;
      s_phase = "bagli";
    } else {
      if (s_failures < 1000) s_failures++;
      s_phase = (code == 401 || code == 403) ? "anahtar_reddedildi" : "hata";
    }
    uint32_t failures = s_failures;
    portEXIT_CRITICAL(&s_mux);

    if (code != lastLoggedHttp) {
      lastLoggedHttp = code;
      LogOut.printf("[CLOUD] Yoklama HTTP %d%s\n", code, parsedOk ? "" : " (basarisiz)");
    }
    vTaskDelay(pdMS_TO_TICKS(backoff_delay_ms(failures)));
  }
}

}  // namespace

void cloud_init() {
  ensureMacCode();
  Config c;
  bool hasLast = false;
  int64_t lastId = 0;
  bool lastOk = false;
  bool req = false;
  Preferences p;
  if (p.begin(kPrefsNs, true)) {
    c.on = p.getBool("on", true);
    p.getString("code", c.code, sizeof(c.code));
    p.getString("url", c.url, sizeof(c.url));
    p.getString("secret", c.secret, sizeof(c.secret));
    req = p.getBool("reqStart", false);
    hasLast = p.getBool("hasLast", false);
    lastId = p.getLong64("lastId", 0);
    lastOk = p.getBool("lastOk", false);
    p.end();
  }
  // Bozuk kayitlar yok sayilir.
  if (c.code[0] && !valid_station_code(c.code)) c.code[0] = '\0';
  char tmp[kUrlMax];
  if (c.url[0] && !normalize_server_url(c.url, tmp)) c.url[0] = '\0';
  if (c.secret[0] && !valid_secret(c.secret)) memset(c.secret, 0, sizeof(c.secret));
  s_tracker.restore(hasLast, lastId, lastOk);
  s_requireStart = req;
  s_rstName = resetReasonName(esp_reset_reason());
  s_bootId = esp_random();
  if (s_bootId == 0) s_bootId = 1;

  portENTER_CRITICAL(&s_mux);
  s_cfg = c;
  s_cfgGen++;
  s_lastCmdId = hasLast ? lastId : 0;
  s_lastCmdOk = lastOk;
  bool active = isActive(s_cfg);
  portEXIT_CRITICAL(&s_mux);
  memset(c.secret, 0, sizeof(c.secret));

  BaseType_t ok = xTaskCreatePinnedToCore(cloudTask, "cloud", 10240, nullptr, 1, nullptr, 0);
  LogOut.printf("[CLOUD] Bulut gorevi %s; durum: %s (requireCloudStart=%d)\n",
                ok == pdPASS ? "basladi" : "BASLATILAMADI",
                active ? "etkin" : "Bulut ayari yapilmadi / kapali", req ? 1 : 0);
}

void cloud_on_vehicle_unplugged() {
  // Fis cikti (kararli A): bu seansa ait hicbir izin/kilit sonraki takmaya tasinmaz.
  s_gate.on_stop();          // bulut "start" onayi kalkar (requireCloudStart acikken yeni start gerekir)
  s_unplugGen++;             // sunucu A'yi gorene kadar "aktif seans" bildirimi izni geri yuklemez
  portENTER_CRITICAL(&s_mux);
  s_verdictPending = false;  // cikistan onceki bildirim yeni takmaya uygulanmaz
  portEXIT_CRITICAL(&s_mux);
  s_softStop = false;        // role zaten birakildi (main.cpp relay_force_off_now)
  s_cloudStopLatched = false;
  s_paused = false;
}

void cloud_set_cp(float cpHigh, float cpLow, float adcHigh, float adcLow) {
  static uint32_t lastOtaCopyMs = 0;
  uint32_t now = millis();
  if (lastOtaCopyMs == 0 || (uint32_t)(now - lastOtaCopyMs) >= 1000) {
    lastOtaCopyMs = now ? now : 1;
    char st[sizeof(s_otaSt)], er[sizeof(s_otaErr)], rv[sizeof(s_otaRv)];
    snprintf(st, sizeof(st), "%s", OTA_Manager::lastStatusText());
    snprintf(er, sizeof(er), "%s", OTA_Manager::lastErrorText());
    snprintf(rv, sizeof(rv), "%s", OTA_Manager::lastRemoteVersion());
    portENTER_CRITICAL(&s_mux);
    memcpy(s_otaSt, st, sizeof(st));
    memcpy(s_otaErr, er, sizeof(er));
    memcpy(s_otaRv, rv, sizeof(rv));
    portEXIT_CRITICAL(&s_mux);
  }
  portENTER_CRITICAL(&s_mux);
  s_cpHigh = cpHigh;
  s_cpLow = cpLow;
  s_adcHigh = adcHigh;
  s_adcLow = adcLow;
  s_cpValid = true;
  portEXIT_CRITICAL(&s_mux);
}

bool cloud_active() { return activeNow(); }
bool cloud_require_start() { return s_requireStart && activeNow(); }

bool cloud_apply_config(const CloudCfgChange& ch, const char** err) {
  const char* dummy;
  if (err == nullptr) err = &dummy;
  *err = "";
  ensureMacCode();

  Config next;
  portENTER_CRITICAL(&s_mux);
  next = s_cfg;
  portEXIT_CRITICAL(&s_mux);

  // 1) Dogrulama (hicbir sey yazilmadan)
  if (ch.code != nullptr) {
    if (ch.code[0] == '\0') {
      next.code[0] = '\0';
    } else if (!valid_station_code(ch.code)) {
      *err = "Istasyon kodu 3-16 karakter, yalnizca A-Z 0-9 _ - olmali";
      return false;
    } else {
      snprintf(next.code, sizeof(next.code), "%s", ch.code);
    }
  }
  if (ch.url != nullptr) {
    char norm[kUrlMax];
    if (ch.url[0] == '\0') {
      next.url[0] = '\0';
    } else if (!normalize_server_url(ch.url, norm)) {
      *err = "Sunucu adresi https:// ile baslamali ve gecerli olmali";
      return false;
    } else {
      snprintf(next.url, sizeof(next.url), "%s", strcmp(norm, kDefaultUrl) == 0 ? "" : norm);
    }
  }
  if (ch.clearSecret) {
    memset(next.secret, 0, sizeof(next.secret));
  } else if (ch.secret != nullptr && ch.secret[0] != '\0') {
    if (!valid_secret(ch.secret)) {
      memset(next.secret, 0, sizeof(next.secret));
      *err = "Gizli anahtar 43 karakter olmali (A-Z a-z 0-9 _ -)";
      return false;
    }
    memcpy(next.secret, ch.secret, kSecretLen);
    next.secret[kSecretLen] = '\0';
  }
  if (ch.on >= 0) next.on = (ch.on != 0);
  bool nextReq = (ch.requireStart >= 0) ? (ch.requireStart != 0) : s_requireStart;
  if (nextReq && !isActive(next)) {
    memset(next.secret, 0, sizeof(next.secret));
    *err = "Uygulamadan baslatma icin once bulut etkin olmali (kod + anahtar + acik)";
    return false;
  }

  // 2) NVS'ye yaz
  Preferences p;
  if (!p.begin(kPrefsNs, false)) {
    memset(next.secret, 0, sizeof(next.secret));
    *err = "NVS acilamadi";
    return false;
  }
  bool okW = true;
  okW &= p.putBool("on", next.on) > 0;
  if (next.code[0]) okW &= p.putString("code", next.code) > 0; else rmKey(p, "code");
  if (next.url[0]) okW &= p.putString("url", next.url) > 0; else rmKey(p, "url");
  if (next.secret[0]) okW &= p.putString("secret", next.secret) > 0; else rmKey(p, "secret");
  okW &= p.putBool("reqStart", nextReq) > 0;
  bool codeChanged;
  portENTER_CRITICAL(&s_mux);
  codeChanged = strcmp(effCode(s_cfg), effCode(next)) != 0;
  portEXIT_CRITICAL(&s_mux);
  if (codeChanged) {
    // Baska istasyon: eski komut kimligi bu istasyona ait degil.
    rmKey(p, "hasLast");
    rmKey(p, "lastId");
    rmKey(p, "lastOk");
  }
  p.end();
  if (!okW) {
    memset(next.secret, 0, sizeof(next.secret));
    *err = "NVS yazilamadi";
    return false;
  }

  // 3) Uygula
  portENTER_CRITICAL(&s_mux);
  s_cfg = next;
  s_cfgGen++;
  portEXIT_CRITICAL(&s_mux);
  s_requireStart = nextReq;
  bool active = isActive(next);
  memset(next.secret, 0, sizeof(next.secret));
  LogOut.printf("[CLOUD] Ayar kaydedildi: %s, kod=%s, requireCloudStart=%d%s\n",
                active ? "etkin" : "pasif", effCode(next), nextReq ? 1 : 0,
                codeChanged ? " (kod degisti; komut gecmisi sifirlandi)" : "");
  return true;
}

void cloud_status_json(char* out, size_t outLen) {
  if (out == nullptr || outLen == 0) return;
  ensureMacCode();
  portENTER_CRITICAL(&s_mux);
  bool on = s_cfg.on;
  bool secretSet = valid_secret(s_cfg.secret);
  bool active = isActive(s_cfg);
  char code[17];
  snprintf(code, sizeof(code), "%s", effCode(s_cfg));
  bool codeCustom = s_cfg.code[0] != '\0';
  char url[kUrlMax];
  snprintf(url, sizeof(url), "%s", effUrl(s_cfg));
  bool everOk = s_everOk;
  uint32_t lastOk = s_lastOkMs;
  int lastHttp = s_lastHttp;
  uint32_t failures = s_failures;
  const char* phase = s_phase;
  int64_t lastCmdId = s_lastCmdId;
  bool lastCmdOk = s_lastCmdOk;
  CmdType lastCmdType = s_lastCmdType;
  portEXIT_CRITICAL(&s_mux);
  uint32_t now = millis();
  bool online = active && everOk && (uint32_t)(now - lastOk) < kOnlineWindowMs;
  long ageSec = (active && everOk) ? (long)((now - lastOk) / 1000UL) : -1L;
  snprintf(out, outLen,
           "{\"enabled\":%s,\"on\":%s,\"secretSet\":%s,\"code\":\"%s\",\"codeDefault\":\"%s\",\"codeCustom\":%s,"
           "\"url\":\"%s\",\"ok\":%s,\"phase\":\"%s\",\"ageSec\":%ld,\"lastHttp\":%d,\"failures\":%lu,"
           "\"requireCloudStart\":%s,\"authorized\":%s,\"paused\":%s,\"lastCmdId\":%lld,\"lastCmdType\":\"%s\",\"lastCmdOk\":%s}",
           active ? "true" : "false", on ? "true" : "false", secretSet ? "true" : "false", code, s_macCode,
           codeCustom ? "true" : "false", url, online ? "true" : "false", phase, ageSec, lastHttp,
           (unsigned long)failures, (s_requireStart && active) ? "true" : "false",
           s_gate.authorized() ? "true" : "false", s_paused ? "true" : "false",
           (long long)lastCmdId, cmd_type_name(lastCmdType), lastCmdOk ? "true" : "false");
}

bool cloud_loop(const String& stableState, float ia, float ib, float ic,
                float powerW, float energyKWh, uint32_t chargeSeconds, bool schedBlocked) {
  char st = normalize_state(stableState.length() > 0 ? stableState[0] : 'F');
  uint32_t nowMs = millis();
  bool active = activeNow();
  bool require = active && s_requireStart;

  // 1) Bekleyen bulut komutu
  bool havePending = false;
  CmdType type = CmdType::None;
  CalibCmd calib;
  uint32_t logSince = 0;
  portENTER_CRITICAL(&s_mux);
  if (s_cmdPending && !s_cmdDone) {
    havePending = true;
    type = s_cmdType;
    calib = s_cmdCalib;
    logSince = s_cmdLogSince;
  }
  portEXIT_CRITICAL(&s_mux);
  if (havePending) {
    bool ok = applyCommand(type, calib, logSince, st, require, nowMs);
    portENTER_CRITICAL(&s_mux);
    s_cmdOk = ok;
    s_cmdDone = true;
    portEXIT_CRITICAL(&s_mux);
  }

  // 1b) Uzaktan yeniden baslatma (fw 1.1.76+): kabul edildi, onay (ack) sunucuya gitti (ya da 60 sn doldu).
  //     Yalnizca guvenli anda (C/D degil, kontaktor acik) yapilir; degilse ertelenir, 10 dk'da guvenli an
  //     olmazsa iptal edilir. Komut kimligi NVS'de: yeniden basladiktan sonra ayni komut tekrar uygulanmaz.
  {
    static bool s_deferLogged = false;
    uint8_t rb;
    uint32_t armedAt;
    CmdType kind;
    portENTER_CRITICAL(&s_mux);
    rb = s_rebootState;
    armedAt = s_rebootArmedAtMs;
    kind = s_rebootKind;
    portEXIT_CRITICAL(&s_mux);
    if (rb != 0) {
      bool open = relay_contacts_open();
      bool safe = reboot_allowed(st, open, kRebootMinUptimeMs);  // acik kalma suresi kabulde denetlendi
      uint32_t waited = (uint32_t)(nowMs - armedAt);
      if (rb == 2 && safe && kind == CmdType::Ota) {
        // Manifest kontrolu + (yeni surum varsa) kurulum OTA_Manager::loop'ta; sonuc diag.ota ile sunucuya gider.
        portENTER_CRITICAL(&s_mux);
        s_rebootState = 0;
        portEXIT_CRITICAL(&s_mux);
        s_deferLogged = false;
        LogOut.printf("[CLOUD] Uzaktan OTA: manifest kontrolu ve kurulum tetiklendi (durum=%c)\n", st);
        OTA_Manager::triggerInstallNow();
      } else if (rb == 2 && safe) {
        LogOut.printf("[CLOUD] Uzaktan yeniden baslatma simdi (durum=%c)\n", st);
        delay(200);  // seri/log tamponu bosalsin
        ESP.restart();
      } else if (waited >= kRebootDeferMaxMs) {
        portENTER_CRITICAL(&s_mux);
        s_rebootState = 0;
        portEXIT_CRITICAL(&s_mux);
        s_deferLogged = false;
        LogOut.printf("[CLOUD] Uzaktan yeniden baslatma IPTAL: 10 dk icinde guvenli an olmadi (durum=%c)\n", st);
      } else if (rb == 2 && !s_deferLogged) {
        s_deferLogged = true;
        LogOut.printf("[CLOUD] Uzaktan yeniden baslatma ERTELENDI: sarj/kontaktor (durum=%c, kontaktor=%s)\n", st,
                      open ? "acik" : "KAPALI");
      }
    }
  }

  // 2) Bulut STOP kilidi: arac ayrilinca AUTO'ya don; baska bir yoldan mod degistiyse kilit biter.
  if (s_cloudStopLatched) {
    if (g_chargeMode != 2) {
      s_cloudStopLatched = false;
    } else if (st == 'A') {
      g_chargeMode = 0;
      s_cloudStopLatched = false;
    }
  }

  // 3) Guvenli mod kapisi (baglanti kopmasi izni KALDIRMAZ) + zamanlayici
  bool localStop = (g_chargeMode == 2);

  // 3a) Sunucu seans bildirimi: yeniden baslama sonrasi izni geri yukle / kesin "seans yok"ta kaldir.
  bool haveVerdict = false;
  SessionVerdict verdict = SessionVerdict::Unknown;
  int64_t verdictSid = 0;
  bool unplugReported;
  portENTER_CRITICAL(&s_mux);
  if (s_verdictPending) {
    haveVerdict = true;
    verdict = s_verdict;
    verdictSid = s_verdictSid;
    s_verdictPending = false;
  }
  unplugReported = (s_aReportedGen == s_unplugGen);
  portEXIT_CRITICAL(&s_mux);
  if (haveVerdict) {
    SafeGate::SyncResult sr = s_gate.on_server_session(verdict, require, st, localStop, unplugReported);
    if (sr == SafeGate::SyncResult::Restored) {
      LogOut.printf("[GATE] Sunucuda aktif seans (id=%lld): sarj izni geri yuklendi (durum=%c)\n",
                    (long long)verdictSid, st);
    } else if (sr == SafeGate::SyncResult::Revoked) {
      LogOut.printf("[GATE] Sunucuda aktif seans yok: sarj izni kaldirildi (durum=%c)\n", st);
    }
  }

  bool gatePermit = s_gate.update(require, st, localStop);
  bool permit = gatePermit && !schedBlocked;
  if (s_prevPermit && !permit) {
    beginSoftStop(nowMs);
    LogOut.printf("[GATE] Sarj izni kalkti (durum=%c, %s)\n", st,
                  schedBlocked ? "planli sarj yasakli aralik" : "uygulamadan baslatma bekleniyor");
  }
  // Izin geri geldiyse ve STOP modu yoksa bekleyen birakma iptal (sarj kesintisiz surer).
  if (permit && !localStop) s_softStop = false;
  s_prevPermit = permit;
  serviceSoftStop(st, nowMs);

  // 4) Planli sarj nedeniyle bekleme: yetki var (bulut izni ya da AUTO), arac bagli, aralik yasakli.
  bool vehicle = (st == 'B' || st == 'C' || st == 'D');
  bool wouldCharge = require ? s_gate.authorized() : (g_chargeMode != 2);
  bool paused = schedBlocked && vehicle && wouldCharge;
  s_paused = paused;

  // 5) Telemetri (gorev bir sonraki yoklamada gonderir)
  if (active) {
    evse_sched::Eval se = sched_eval();
    portENTER_CRITICAL(&s_mux);
    s_tel.state = st;
    s_tel.ia = ia;
    s_tel.ib = ib;
    s_tel.ic = ic;
    s_tel.pW = powerW;
    s_tel.eKWh = energyKWh;
    s_tel.tSec = chargeSeconds;
    s_tel.paused = paused;
    s_tel.resumeInSec = paused ? se.nextChangeInSec : -1;
    s_tel.schedOn = se.enabled;
    s_tel.schedBlocked = schedBlocked;
    s_tel.schedTimeOk = se.timeValid;
    s_tel.schedNextChangeInSec = se.nextChangeInSec;
    s_tel.authWait = auth_wait(require, st, s_gate.authorized(), localStop);
    s_telUnplugGen = s_unplugGen;
    s_telValid = true;
    portEXIT_CRITICAL(&s_mux);
  }
  return permit;
}
