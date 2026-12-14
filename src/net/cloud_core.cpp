#include "cloud_core.h"
#include "wg_core.h"

#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace evse_cloud {

uint32_t backoff_delay_ms(uint32_t consecutiveFailures) {
  uint32_t d = kPollIntervalMs;
  for (uint32_t i = 0; i < consecutiveFailures && d < kBackoffMaxMs; ++i) d *= 2;
  return d > kBackoffMaxMs ? kBackoffMaxMs : d;
}

bool is_safe_token(const char* s) {
  if (s == nullptr) return false;
  size_t n = 0;
  for (; s[n] != '\0'; ++n) {
    char c = s[n];
    bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-';
    if (!ok || n >= 64) return false;
  }
  return n > 0;
}

bool valid_station_code(const char* s) {
  if (s == nullptr) return false;
  size_t n = strlen(s);
  if (n < 3 || n > 16) return false;
  for (size_t i = 0; i < n; ++i) {
    char c = s[i];
    if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
  }
  return true;
}

bool valid_secret(const char* s) {
  if (s == nullptr || strlen(s) != kSecretLen) return false;
  return is_safe_token(s);
}

bool normalize_server_url(const char* in, char out[kUrlMax]) {
  if (in == nullptr || out == nullptr) return false;
  out[0] = '\0';
  if (strncmp(in, "https://", 8) != 0) return false;
  size_t n = strlen(in);
  while (n > 8 && in[n - 1] == '/') --n;  // sondaki '/'
  if (n <= 8 || n >= kUrlMax) return false;
  // host[:port][/yol]
  size_t i = 8;
  size_t hostLen = 0;
  for (; i < n && in[i] != ':' && in[i] != '/'; ++i, ++hostLen) {
    char c = in[i];
    if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '-')) return false;
  }
  if (hostLen == 0 || in[8] == '.' || in[8] == '-') return false;
  if (i < n && in[i] == ':') {
    ++i;
    size_t digits = 0;
    unsigned long port = 0;
    for (; i < n && in[i] >= '0' && in[i] <= '9'; ++i, ++digits) port = port * 10 + (unsigned long)(in[i] - '0');
    if (digits == 0 || digits > 5 || port == 0 || port > 65535) return false;
  }
  for (; i < n; ++i) {
    char c = in[i];
    if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '-' ||
          c == '_' || c == '/' || c == '~')) return false;
  }
  memcpy(out, in, n);
  out[n] = '\0';
  return true;
}

char normalize_state(char c) {
  return (c >= 'A' && c <= 'F') ? c : 'F';
}

static float finiteOr0(float v) {
  return (isnan(v) || isinf(v)) ? 0.0f : v;
}

int build_poll_json(char* out, size_t outLen, const char* code, const char* secret,
                    const Telemetry& t, const char* fw, const Ack& ack) {
  return build_poll_json(out, outLen, code, secret, t, fw, ack, nullptr);
}

int build_poll_json(char* out, size_t outLen, const char* code, const char* secret,
                    const Telemetry& t, const char* fw, const Ack& ack, const char* extra) {
  if (out == nullptr || outLen == 0) return -1;
  out[0] = '\0';
  if (!is_safe_token(code) || !is_safe_token(secret)) return -1;

  // fw yalnizca surum karakterleri icerebilir; aksi halde "?" gonderilir.
  char fwSafe[24] = "?";
  if (fw != nullptr) {
    size_t i = 0;
    bool ok = fw[0] != '\0';
    for (; fw[i] != '\0' && i < sizeof(fwSafe) - 1; ++i) {
      char c = fw[i];
      if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '.' || c == '-' || c == '_' || c == '+')) {
        ok = false;
        break;
      }
      fwSafe[i] = c;
    }
    if (ok && fw[i] == '\0') fwSafe[i] = '\0';
    else { fwSafe[0] = '?'; fwSafe[1] = '\0'; }
  }

  int n = snprintf(out, outLen,
                   "{\"code\":\"%s\",\"secret\":\"%s\",\"state\":\"%c\","
                   "\"ia\":%.2f,\"ib\":%.2f,\"ic\":%.2f,\"pW\":%.1f,\"eKWh\":%.3f,"
                   "\"tSec\":%lu,\"fw\":\"%s\"",
                   code, secret, normalize_state(t.state),
                   finiteOr0(t.ia), finiteOr0(t.ib), finiteOr0(t.ic), finiteOr0(t.pW), finiteOr0(t.eKWh),
                   (unsigned long)t.tSec, fwSafe);
  if (n < 0 || (size_t)n >= outLen) { out[0] = '\0'; return -1; }
  // Planli sarj alanlari. Sunucu araligi 0..604800; bilinmeyen deger null gonderilir.
  char resume[16] = "null";
  char nextCh[16] = "null";
  if (t.paused && t.resumeInSec >= 0 && t.resumeInSec <= 604800) snprintf(resume, sizeof(resume), "%ld", (long)t.resumeInSec);
  if (t.schedNextChangeInSec >= 0 && t.schedNextChangeInSec <= 604800)
    snprintf(nextCh, sizeof(nextCh), "%ld", (long)t.schedNextChangeInSec);
  int k = snprintf(out + n, outLen - n, ",\"paused\":%s,\"pauseReason\":%s,\"resumeInSec\":%s,\"authWait\":%s",
                   t.paused ? "true" : "false", t.paused ? "\"schedule\"" : "null", resume,
                   t.authWait ? "true" : "false");
  if (k < 0 || (size_t)(n + k) >= outLen) { out[0] = '\0'; return -1; }
  n += k;
  k = snprintf(out + n, outLen - n, ",\"sched\":{\"on\":%s,\"blocked\":%s,\"timeOk\":%s,\"nextChangeInSec\":%s}",
               t.schedOn ? "true" : "false", t.schedBlocked ? "true" : "false",
               t.schedTimeOk ? "true" : "false", nextCh);
  if (k < 0 || (size_t)(n + k) >= outLen) { out[0] = '\0'; return -1; }
  n += k;
  if (extra != nullptr && extra[0] != '\0') {
    k = snprintf(out + n, outLen - n, "%s", extra);
    if (k < 0 || (size_t)(n + k) >= outLen) { out[0] = '\0'; return -1; }
    n += k;
  }
  int m;
  if (ack.has) {
    m = snprintf(out + n, outLen - n, ",\"ackId\":%lld,\"ackOk\":%s}", (long long)ack.id, ack.ok ? "true" : "false");
  } else {
    m = snprintf(out + n, outLen - n, "}");
  }
  if (m < 0 || (size_t)(n + m) >= outLen) { out[0] = '\0'; return -1; }
  return n + m;
}

// ---- Uzaktan bakim ----
static const char* const kCalibKeys[kCalibFields] = {"icalA", "icalB", "icalC", "ioffA", "ioffB", "ioffC"};

const char* calib_key(int idx) { return (idx >= 0 && idx < kCalibFields) ? kCalibKeys[idx] : ""; }

bool calib_in_range(int idx, float v) {
  if (idx < 0 || idx >= kCalibFields || isnan(v) || isinf(v)) return false;
  return idx < 3 ? (v >= kIcalMin && v <= kIcalMax) : (v >= kIoffMin && v <= kIoffMax);
}

bool reboot_allowed(char state, bool contactsOpen, uint32_t uptimeMs) {
  if (state == 'C' || state == 'D') return false;  // arac sarj istiyor/cekiyor
  if (!contactsOpen) return false;                 // kontaktor kapali: once sarj durmali
  return uptimeMs >= kRebootMinUptimeMs;
}

static void parse_calib(JsonVariantConst pl, CalibCmd& c) {
  c = CalibCmd();
  if (!pl.is<JsonObjectConst>()) return;
  int n = 0;
  for (JsonPairConst kv : pl.as<JsonObjectConst>()) {
    int idx = -1;
    for (int i = 0; i < kCalibFields; ++i)
      if (strcmp(kv.key().c_str(), kCalibKeys[i]) == 0) idx = i;
    JsonVariantConst v = kv.value();
    if (idx < 0 || c.has[idx] || !(v.is<float>() || v.is<long>() || v.is<int>())) return;  // bilinmeyen/yinelenen/sayi degil
    float f = v.as<float>();
    if (!calib_in_range(idx, f)) return;
    c.has[idx] = true;
    c.v[idx] = f;
    ++n;
  }
  c.valid = n > 0;
}

int build_diag_json(char* out, size_t cap, const Diag& d) {
  if (out == nullptr || cap == 0) return -1;
  out[0] = '\0';
  char rst[17] = "UNKNOWN";
  if (d.rst != nullptr && d.rst[0] != '\0') {
    size_t i = 0;
    bool ok = true;
    for (; d.rst[i] != '\0' && i < sizeof(rst) - 1; ++i) {
      char c = d.rst[i];
      if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) { ok = false; break; }
      rst[i] = c;
    }
    if (ok && d.rst[i] == '\0') rst[i] = '\0';
    else snprintf(rst, sizeof(rst), "UNKNOWN");
  }
  char rssi[8] = "null";
  if (d.rssiValid && d.rssi >= -127 && d.rssi <= 0) snprintf(rssi, sizeof(rssi), "%d", d.rssi);
  int n = snprintf(out, cap,
                   ",\"diag\":{\"rst\":\"%s\",\"rssi\":%s,\"up\":%lu,\"boot\":\"%08lx\",\"caps\":[\"calib\",\"reboot\",\"log\",\"ota\"]",
                   rst, rssi, (unsigned long)d.upSec, (unsigned long)d.bootId);
  if (n < 0 || (size_t)n >= cap) { out[0] = '\0'; return -1; }
  if (d.otaSt != nullptr) {
    char st[48], er[96], rv[32];
    const char* e = d.otaErr ? d.otaErr : "";
    const char* r = d.otaRv ? d.otaRv : "";
    // Uzun metin kirpilir (yoklama hicbir zaman bu yuzden bozulmasin)
    size_t sl = strlen(d.otaSt), elen = strlen(e), rl = strlen(r);
    if (sl > 40) sl = 40;
    if (elen > 80) elen = 80;
    if (rl > 24) rl = 24;
    if (json_escape(st, sizeof(st), d.otaSt, sl) < 0 || json_escape(er, sizeof(er), e, elen) < 0 ||
        json_escape(rv, sizeof(rv), r, rl) < 0) {
      st[0] = er[0] = rv[0] = '\0';
    }
    int k = snprintf(out + n, cap - n, ",\"ota\":{\"st\":\"%s\",\"err\":\"%s\",\"rv\":\"%s\"}", st, er, rv);
    if (k < 0 || (size_t)(n + k) >= cap) { out[0] = '\0'; return -1; }
    n += k;
  }
  if (d.wgPub != nullptr && evse_wg::valid_key_b64(d.wgPub)) {
    const char* h = (d.wgH != nullptr && evse_wg::valid_hash(d.wgH)) ? d.wgH : "";
    int k = snprintf(out + n, cap - n, ",\"wg\":{\"pub\":\"%s\",\"h\":\"%s\",\"up\":%s}", d.wgPub, h,
                     d.wgUp ? "true" : "false");
    if (k < 0 || (size_t)(n + k) >= cap) { out[0] = '\0'; return -1; }
    n += k;
  }
  if (d.cpValid) {
    int k = snprintf(out + n, cap - n, ",\"cpHigh\":%.2f,\"cpLow\":%.2f,\"adcHigh\":%.1f,\"adcLow\":%.1f",
                     finiteOr0(d.cpHigh), finiteOr0(d.cpLow), finiteOr0(d.adcHigh), finiteOr0(d.adcLow));
    if (k < 0 || (size_t)(n + k) >= cap) { out[0] = '\0'; return -1; }
    n += k;
  }
  if ((size_t)n + 2 > cap) { out[0] = '\0'; return -1; }
  out[n++] = '}';
  out[n] = '\0';
  return n;
}

int json_escape(char* out, size_t cap, const char* s, size_t n) {
  if (out == nullptr || cap == 0) return -1;
  size_t w = 0;
  for (size_t i = 0; i < n; ++i) {
    unsigned char c = (unsigned char)s[i];
    char tmp[8];
    size_t tl;
    if (c == '"' || c == '\\') { tmp[0] = '\\'; tmp[1] = (char)c; tl = 2; }
    else if (c < 0x20 || c == 0x7f) { snprintf(tmp, sizeof(tmp), "\\u%04x", c); tl = 6; }
    else if (c >= 0x80) { tmp[0] = '?'; tl = 1; }
    else { tmp[0] = (char)c; tl = 1; }
    if (w + tl >= cap) { out[0] = '\0'; return -1; }
    memcpy(out + w, tmp, tl);
    w += tl;
  }
  out[w] = '\0';
  return (int)w;
}

int build_log_json(char* out, size_t cap, const char* ring, size_t len, size_t maxLines, uint32_t* lastSeq) {
  if (out == nullptr || cap == 0) return 0;
  out[0] = '\0';
  if (ring == nullptr || len == 0 || maxLines == 0) return 0;
  const size_t kTail = 3;  // "]}" + '\0'
  size_t w = 0;
  size_t lines = 0;
  uint32_t last = 0;
  size_t pos = 0;
  while (pos < len && lines < maxLines) {
    // Satir: "<seq> <metin>\n"
    size_t e = pos;
    while (e < len && ring[e] != '\n') ++e;
    size_t sp = pos;
    uint32_t seq = 0;
    bool digits = false;
    while (sp < e && ring[sp] >= '0' && ring[sp] <= '9') { seq = seq * 10u + (uint32_t)(ring[sp] - '0'); ++sp; digits = true; }
    if (!digits || seq == 0 || sp >= e || ring[sp] != ' ') break;  // bicim bozuk: dur
    const char* txt = ring + sp + 1;
    size_t tlen = e - (sp + 1);
    if (lines > 0 && seq != last + 1) break;  // ardisik olmayan satir: sonraki yoklamaya kalsin
    char head[48];
    int hl = (lines == 0) ? snprintf(head, sizeof(head), ",\"log\":{\"from\":%lu,\"lines\":[\"", (unsigned long)seq)
                          : snprintf(head, sizeof(head), ",\"");
    if (hl < 0 || w + (size_t)hl + 1 + kTail >= cap) break;
    // Metni kacirarak yaz; ilk satir sigmazsa kirp (en az bir satir ilerlesin), sonrakiler sonraki yoklamaya.
    size_t room = cap - w - (size_t)hl - 1 - kTail;
    int el = json_escape(out + w + hl, room, txt, tlen);
    if (el < 0) {
      if (lines > 0) break;
      size_t cut = tlen;
      while (cut > 0 && el < 0) { cut = cut > 16 ? cut - 16 : 0; el = json_escape(out + w + hl, room, txt, cut); }
      if (el < 0) break;
    }
    memcpy(out + w, head, (size_t)hl);  // escape out + w + hl'ye yazdi; basligi onune koy
    w += (size_t)hl + (size_t)el;
    out[w++] = '"';
    out[w] = '\0';
    last = seq;
    ++lines;
    pos = e + 1;
  }
  if (lines == 0) { out[0] = '\0'; return 0; }
  out[w++] = ']';
  out[w++] = '}';
  out[w] = '\0';
  if (lastSeq != nullptr) *lastSeq = last;
  return (int)w;
}

bool parse_poll_response(const char* body, size_t len, PollResponse& out) {
  out = PollResponse();
  if (body == nullptr || len == 0 || len > 1024) return false;
  // calib payload'i (6 alan) ile 512 bayt yetmeyebilir. Yalnizca bulut gorevi cagirir (tek gorev):
  // yigin yerine statik tampon.
  static StaticJsonDocument<1536> doc;
  doc.clear();
  if (deserializeJson(doc, body, len) != DeserializationError::Ok) return false;
  if (!doc.is<JsonObject>()) return false;
  JsonVariantConst okV = doc["ok"];
  if (!okV.is<bool>()) return false;
  out.ok = okV.as<bool>();
  out.t = doc["t"] | (int64_t)0;
  // Seans bildirimi (istege bagli). Bool degilse bilinmiyor sayilir.
  JsonVariantConst asV = doc["activeSession"];
  if (asV.is<bool>()) {
    out.hasSession = true;
    out.activeSession = asV.as<bool>();
    JsonVariantConst sidV = doc["sessionId"];
    out.sessionId = (out.activeSession && sidV.is<int64_t>()) ? sidV.as<int64_t>() : 0;
  }
  // fw 1.1.79+: tunel ayari (istege bagli). Gecersiz/eksikse yok sayilir; yanit yine gecerlidir.
  JsonVariantConst wg = doc["wg"];
  if (wg.is<JsonObjectConst>()) {
    const char* a = wg["addr"] | "";
    const char* p = wg["pub"] | "";
    const char* e = wg["ep"] | "";
    const char* al = wg["allow"] | "";
    const char* h = wg["h"] | "";
    long port = wg["port"].is<long>() ? wg["port"].as<long>() : -1;
    long ka = wg["ka"].is<long>() ? wg["ka"].as<long>() : -1;
    if (strlen(a) < sizeof(out.wgAddr) && strlen(p) < sizeof(out.wgPub) && strlen(e) < sizeof(out.wgEp) &&
        strlen(al) < sizeof(out.wgAllow) && strlen(h) < sizeof(out.wgH) && port >= 1 && port <= 65535 &&
        ka >= 0 && ka <= evse_wg::kKeepaliveMax && evse_wg::valid_hash(h) &&
        evse_wg::validate_peer(a, p, e, (uint16_t)port, al, (uint16_t)ka, nullptr)) {
      out.hasWg = true;
      snprintf(out.wgAddr, sizeof(out.wgAddr), "%s", a);
      snprintf(out.wgPub, sizeof(out.wgPub), "%s", p);
      snprintf(out.wgEp, sizeof(out.wgEp), "%s", e);
      snprintf(out.wgAllow, sizeof(out.wgAllow), "%s", al);
      snprintf(out.wgH, sizeof(out.wgH), "%s", h);
      out.wgPort = (uint16_t)port;
      out.wgKa = (uint16_t)ka;
    }
  }
  JsonVariantConst cmd = doc["cmd"];
  if (cmd.isNull()) return true;
  if (!cmd.is<JsonObjectConst>()) return false;
  JsonVariantConst idV = cmd["id"];
  if (!idV.is<int64_t>()) return false;
  int64_t id = idV.as<int64_t>();
  if (id <= 0) return false;
  const char* type = cmd["type"] | "";
  out.hasCmd = true;
  out.cmdId = id;
  if (strcmp(type, "start") == 0) out.type = CmdType::Start;
  else if (strcmp(type, "stop") == 0) out.type = CmdType::Stop;
  else if (strcmp(type, "set_limit") == 0) out.type = CmdType::SetLimit;
  else if (strcmp(type, "calib") == 0) {
    out.type = CmdType::Calib;
    parse_calib(cmd["payload"], out.calib);  // gecersizse calib.valid=false -> uygulanmaz, ack ok=false
  } else if (strcmp(type, "reboot") == 0) out.type = CmdType::Reboot;
  else if (strcmp(type, "ota") == 0) out.type = CmdType::Ota;
  else if (strcmp(type, "log") == 0) {
    out.type = CmdType::Log;
    JsonVariantConst sv = cmd["payload"]["since"];
    out.logSince = (sv.is<int64_t>() && sv.as<int64_t>() > 0 && sv.as<int64_t>() <= (int64_t)0xFFFFFFFFLL) ? (uint32_t)sv.as<int64_t>() : 0;
  } else out.type = CmdType::Unknown;
  return true;
}

SessionVerdict session_verdict(bool parsedOk, const PollResponse& r, bool cmdInFlight) {
  if (!parsedOk || !r.ok || !r.hasSession) return SessionVerdict::Unknown;
  // Komutla yaris: start ack'i sunucuya ulasmadan "seans yok", stop ack'i ulasmadan "seans var" gelebilir.
  if (r.hasCmd || cmdInFlight) return SessionVerdict::Unknown;
  return r.activeSession ? SessionVerdict::Active : SessionVerdict::None;
}

const char* cmd_type_name(CmdType t) {
  switch (t) {
    case CmdType::Start: return "start";
    case CmdType::Stop: return "stop";
    case CmdType::SetLimit: return "set_limit";
    case CmdType::Calib: return "calib";
    case CmdType::Reboot: return "reboot";
    case CmdType::Log: return "log";
    case CmdType::Ota: return "ota";
    case CmdType::Unknown: return "unknown";
    default: return "none";
  }
}

// ---- CommandTracker ----
void CommandTracker::restore(bool hasLast, int64_t lastId, bool lastOk) {
  hasLast_ = hasLast && lastId > 0;
  lastId_ = hasLast_ ? lastId : 0;
  lastOk_ = hasLast_ ? lastOk : false;
}

CommandTracker::Decision CommandTracker::on_command(int64_t id) {
  if (inFlight_) return (id == inFlightId_) ? Decision::InFlight : Decision::Ignore;
  if (hasLast_ && id == lastId_) {
    ack_.has = true;
    ack_.id = id;
    ack_.ok = lastOk_;
    return Decision::ReAck;
  }
  inFlight_ = true;
  inFlightId_ = id;
  return Decision::Apply;
}

void CommandTracker::on_applied(int64_t id, bool ok) {
  if (!inFlight_ || id != inFlightId_) return;
  inFlight_ = false;
  inFlightId_ = 0;
  hasLast_ = true;
  lastId_ = id;
  lastOk_ = ok;
  ack_.has = true;
  ack_.id = id;
  ack_.ok = ok;
}

void CommandTracker::on_ack_delivered(int64_t id) {
  if (ack_.has && ack_.id == id) ack_ = Ack();
}

// ---- SafeGate ----
static bool vehiclePresentOk(char s) {
  return s == 'B' || s == 'C' || s == 'D';
}

bool SafeGate::on_start(char state, bool requireCloudStart) {
  if (!vehiclePresentOk(state)) return false;
  if (requireCloudStart) authorized_ = true;
  return true;
}

SafeGate::SyncResult SafeGate::on_server_session(SessionVerdict v, bool requireCloudStart, char state,
                                                 bool localStop, bool unplugReported) {
  if (!requireCloudStart) return SyncResult::NoChange;  // update() izni zaten tutmaz
  switch (v) {
    case SessionVerdict::Active:
      if (authorized_) return SyncResult::NoChange;
      if (!vehiclePresentOk(state) || localStop || !unplugReported) return SyncResult::NoChange;
      authorized_ = true;
      return SyncResult::Restored;
    case SessionVerdict::None:
      if (!authorized_) return SyncResult::NoChange;
      authorized_ = false;
      return SyncResult::Revoked;
    default:
      return SyncResult::NoChange;
  }
}

bool SafeGate::on_stop() {
  authorized_ = false;
  return true;
}

bool SafeGate::update(bool requireCloudStart, char state, bool localStop) {
  if (!requireCloudStart) {
    // Kapali modda izin eski kalmasin: sonradan acilinca yeni "start" gereksin.
    authorized_ = false;
    return true;
  }
  // Yalnizca arac ayrilmasi (A) ve yerel STOP izni kaldirir; baglanti kopmasi kaldirmaz.
  if (state == 'A' || localStop) authorized_ = false;
  return authorized_;
}

}  // namespace evse_cloud
