#include "wg_tunnel.h"

#include <Preferences.h>
#include <new>
#include <WiFi.h>
#include <string.h>
#include <time.h>

#include "lwip/ip_addr.h"
#include "lwip/netdb.h"
#include "lwip/netif.h"
#include "lwip/tcpip.h"
#include "lwip/ip.h"

extern "C" {
#include "wireguardif.h"
#include "wireguard-platform.h"
}

#include "../log/dev_log.h"
#include "auth.h"
#include "schedule_core.h"
#include "wg_core.h"

using namespace evse_wg;

namespace {

constexpr const char* kNs = "evsewg";
constexpr uint32_t kTickMs = 1000;
constexpr uint32_t kUpPollMs = 5000;

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
Config s_cfg;          // s_mux; ozel anahtar dahil (yalniz bu dosyada)
uint32_t s_gen = 0;    // ayar degisince artar

// Durum (s_mux)
const char* s_phase = "kapali";
bool s_running = false;
bool s_peerUp = false;
uint32_t s_failures = 0;
uint32_t s_upSinceMs = 0;
uint32_t s_heapBeforeStart = 0;
uint32_t s_heapAfterStart = 0;

// lwIP nesneleri: yalniz tcpip gorevinde dokunulur (tcpip_callback)
struct netif s_netifStruct;
struct netif* s_netif = nullptr;
uint8_t s_peerIdx = WIREGUARDIF_INVALID_INDEX;
bool s_platformInit = false;

struct StartCtx {
  wireguardif_init_data init;
  wireguardif_peer peer;
  ip4_addr_t ip, mask, gw;
  bool ok;
  SemaphoreHandle_t done;
};

void setPhase(const char* p) {
  portENTER_CRITICAL(&s_mux);
  s_phase = p;
  portEXIT_CRITICAL(&s_mux);
}

ip4_addr_t toIp4(uint32_t hostOrder) {
  ip4_addr_t a;
  IP4_ADDR(&a, (hostOrder >> 24) & 0xFF, (hostOrder >> 16) & 0xFF, (hostOrder >> 8) & 0xFF, hostOrder & 0xFF);
  return a;
}

// tcpip gorevinde: arayuzu ve peer'i kur. netif_set_default CAGRILMAZ (varsayilan rota Wi-Fi'de kalir).
void tcpipStart(void* arg) {
  StartCtx* c = static_cast<StartCtx*>(arg);
  c->ok = false;
  if (!s_platformInit) {
    wireguard_platform_init();
    s_platformInit = true;
  }
  memset(&s_netifStruct, 0, sizeof(s_netifStruct));
  s_netif = netif_add(&s_netifStruct, &c->ip, &c->mask, &c->gw, &c->init, &wireguardif_init, &ip_input);
  if (s_netif == nullptr) { xSemaphoreGive(c->done); return; }
  netif_set_up(s_netif);
  s_peerIdx = WIREGUARDIF_INVALID_INDEX;
  if (wireguardif_add_peer(s_netif, &c->peer, &s_peerIdx) != ERR_OK || s_peerIdx == WIREGUARDIF_INVALID_INDEX) {
    wireguardif_shutdown(s_netif);
    netif_remove(s_netif);
    s_netif = nullptr;
    xSemaphoreGive(c->done);
    return;
  }
  wireguardif_connect(s_netif, s_peerIdx);
  c->ok = true;
  xSemaphoreGive(c->done);
}

void tcpipStop(void* arg) {
  SemaphoreHandle_t done = static_cast<SemaphoreHandle_t>(arg);
  if (s_netif != nullptr) {
    if (s_peerIdx != WIREGUARDIF_INVALID_INDEX) {
      wireguardif_disconnect(s_netif, s_peerIdx);
      wireguardif_remove_peer(s_netif, s_peerIdx);
    }
    s_peerIdx = WIREGUARDIF_INVALID_INDEX;
    wireguardif_shutdown(s_netif);
    netif_remove(s_netif);
    s_netif = nullptr;
  }
  xSemaphoreGive(done);
}

struct UpCtx { bool up; SemaphoreHandle_t done; };
void tcpipIsUp(void* arg) {
  UpCtx* u = static_cast<UpCtx*>(arg);
  u->up = false;
  if (s_netif != nullptr && s_peerIdx != WIREGUARDIF_INVALID_INDEX) {
    ip_addr_t ip;
    u16_t port;
    u->up = wireguardif_peer_is_up(s_netif, s_peerIdx, &ip, &port) == ERR_OK;
  }
  xSemaphoreGive(u->done);
}

bool runOnTcpip(tcpip_callback_fn fn, void* ctx, SemaphoreHandle_t done) {
  if (tcpip_callback(fn, ctx) != ERR_OK) return false;
  return xSemaphoreTake(done, pdMS_TO_TICKS(5000)) == pdTRUE;
}

uint32_t ipToHost(const IPAddress& a) {
  return ((uint32_t)a[0] << 24) | ((uint32_t)a[1] << 16) | ((uint32_t)a[2] << 8) | (uint32_t)a[3];
}

// Gorev baglaminda: uc noktayi coz (alan adi ise tek deneme), sonra tcpip gorevinde kur.
bool startTunnel(Config& c, SemaphoreHandle_t done) {
  uint32_t addr, net, ep;
  uint8_t pfx;
  if (!parse_ipv4(c.address, &addr) || !parse_cidr(c.allowed, &net, &pfx)) return false;
  ip_addr_t epIp;
  if (parse_ipv4(c.endpoint, &ep)) {
    ip4_addr_t t = toIp4(ep);
    ip_addr_copy_from_ip4(epIp, t);
  } else {
    struct addrinfo hint;
    struct addrinfo* res = nullptr;
    memset(&hint, 0, sizeof(hint));
    hint.ai_family = AF_INET;
    if (lwip_getaddrinfo(c.endpoint, nullptr, &hint, &res) != 0 || res == nullptr) {
      LogOut.println("[WG] Uc nokta adi cozulemedi");
      return false;
    }
    struct in_addr a4 = ((struct sockaddr_in*)(res->ai_addr))->sin_addr;
    ip4_addr_t t;
    inet_addr_to_ip4addr(&t, &a4);
    lwip_freeaddrinfo(res);
    ip_addr_copy_from_ip4(epIp, t);
  }

  StartCtx* ctx = new (std::nothrow) StartCtx();
  if (ctx == nullptr) return false;
  memset(ctx, 0, sizeof(*ctx));
  ctx->done = done;
  ctx->init.private_key = c.privKey;
  ctx->init.listen_port = c.port;  // yerel UDP portu (kutuphane davranisi)
  ctx->init.bind_netif = nullptr;
  wireguardif_peer_init(&ctx->peer);
  ctx->peer.public_key = c.peerPub;
  ctx->peer.preshared_key = nullptr;
  ip4_addr_t an = toIp4(net), am = toIp4(prefix_mask(pfx));
  ip_addr_copy_from_ip4(ctx->peer.allowed_ip, an);    // yalniz AllowedIPs (0.0.0.0/0 DEGIL)
  ip_addr_copy_from_ip4(ctx->peer.allowed_mask, am);
  ctx->peer.endpoint_ip = epIp;
  ctx->peer.endport_port = c.port;
  ctx->peer.keep_alive = c.keepalive;  // sn; 0 = kapali
  ctx->ip = toIp4(addr);
  ctx->mask = am;                       // rota: AllowedIPs agi bu arayuzden, gerisi Wi-Fi'den
  IP4_ADDR(&ctx->gw, 0, 0, 0, 0);
  uint32_t heapBefore = ESP.getFreeHeap();
  bool called = runOnTcpip(tcpipStart, ctx, done);
  bool ok = called && ctx->ok;
  memset(&ctx->init, 0, sizeof(ctx->init));
  delete ctx;
  if (!called) LogOut.println("[WG] tcpip gorevi yanit vermedi (baslatma)");
  if (ok) {
    portENTER_CRITICAL(&s_mux);
    s_heapBeforeStart = heapBefore;
    s_heapAfterStart = ESP.getFreeHeap();
    portEXIT_CRITICAL(&s_mux);
    LogOut.printf("[WG] Tunel arayuzu kuruldu: %s (AllowedIPs %s), uc nokta port %u, heap %lu -> %lu\n", c.address,
                  c.allowed, (unsigned)c.port, (unsigned long)heapBefore, (unsigned long)ESP.getFreeHeap());
  }
  return ok;
}

void stopTunnel(SemaphoreHandle_t done) {
  if (!runOnTcpip(tcpipStop, done, done)) LogOut.println("[WG] tcpip gorevi yanit vermedi (durdurma)");
  LogOut.println("[WG] Tunel kapatildi");
}

// Cokme dongusu korumasi: tunel kurulmadan once NVS sayaci artar, tunel 60 sn sorunsuz calisinca sifirlanir.
// Sayac kRebootGuardMax'a ulasirsa (kurulumdan sonra ust uste cokme/yeniden baslama) tunel otomatik kurulmaz;
// panelden ayar yeniden kaydedilince sifirlanir.
constexpr uint8_t kRebootGuardMax = 3;
constexpr uint32_t kStableMs = 60000;
uint8_t guardGet() { Preferences p; if (!p.begin(kNs, true)) return 0; uint8_t v = p.getUChar("guard", 0); p.end(); return v; }
void guardSet(uint8_t v) { Preferences p; if (!p.begin(kNs, false)) return; p.putUChar("guard", v); p.end(); }

void wgTask(void*) {
  static StaticSemaphore_t semBuf;
  bool guardCleared = false;
  SemaphoreHandle_t done = xSemaphoreCreateBinaryStatic(&semBuf);
  uint32_t runningGen = 0;
  uint32_t nextTryMs = 0;
  uint32_t lastUpPollMs = 0;
  bool loggedBlock = false;
  StartBlock lastBlock = StartBlock::Off;
  static Config cfg;  // gorev kopyasi (ozel anahtar dahil)

  for (;;) {
    uint32_t gen;
    portENTER_CRITICAL(&s_mux);
    cfg = s_cfg;
    gen = s_gen;
    portEXIT_CRITICAL(&s_mux);

    const char* err = "";
    bool valid = validate(cfg, &err);
    bool wifiUp = WiFi.status() == WL_CONNECTED && WiFi.localIP()[0] != 0;
    bool timeOk = (int64_t)time(nullptr) >= evse_sched::kMinValidEpoch;
    uint32_t staIp = wifiUp ? ipToHost(WiFi.localIP()) : 0;
    uint32_t staMask = wifiUp ? ipToHost(WiFi.subnetMask()) : 0;
    uint32_t now = millis();
    bool running;
    uint32_t failures;
    portENTER_CRITICAL(&s_mux);
    running = s_running;
    failures = s_failures;
    portEXIT_CRITICAL(&s_mux);
    bool inBackoff = failures > 0 && (int32_t)(now - nextTryMs) < 0;
    StartBlock b = start_block(cfg, valid, auth_must_change_password(), wifiUp, timeOk, staIp, staMask, inBackoff);

    if (running) {
      // Ayar degisti ya da artik izin yok: kapat. (Wi-Fi gidip gelirse tunel kurulu kalir, kendisi toparlanir.)
      bool mustStop = gen != runningGen || b == StartBlock::Off || b == StartBlock::ConfigInvalid ||
                      b == StartBlock::DefaultPassword || b == StartBlock::SubnetClash;
      if (mustStop) {
        stopTunnel(done);
        portENTER_CRITICAL(&s_mux);
        s_running = false;
        s_peerUp = false;
        portEXIT_CRITICAL(&s_mux);
        setPhase((b == StartBlock::None || b == StartBlock::Backoff) ? "yeniden_kuruluyor" : block_name(b));
      } else if ((uint32_t)(now - lastUpPollMs) >= kUpPollMs) {
        lastUpPollMs = now;
        uint32_t since;
        portENTER_CRITICAL(&s_mux);
        since = s_upSinceMs;
        portEXIT_CRITICAL(&s_mux);
        if (!guardCleared && (uint32_t)(now - since) >= kStableMs) { guardSet(0); guardCleared = true; }
        UpCtx u{false, done};
        bool up = runOnTcpip(tcpipIsUp, &u, done) && u.up;
        portENTER_CRITICAL(&s_mux);
        bool was = s_peerUp;
        s_peerUp = up;
        s_phase = up ? "bagli" : "el_sikisma_bekleniyor";
        portEXIT_CRITICAL(&s_mux);
        if (up != was) LogOut.printf("[WG] Sunucu ile el sikisma %s\n", up ? "TAMAM (tunel bagli)" : "yok/koptu");
      }
    } else if (b == StartBlock::None && guardGet() >= kRebootGuardMax) {
      setPhase("cokme_korumasi");
      if (!loggedBlock) {
        LogOut.println("[WG] Tunel kurulumundan sonra ust uste yeniden baslama: otomatik kurulum DURDURULDU (paneldan kaydedince sifirlanir)");
        loggedBlock = true;
      }
    } else if (b == StartBlock::None) {
      setPhase("baslatiliyor");
      guardSet((uint8_t)(guardGet() + 1));
      guardCleared = false;
      bool ok = startTunnel(cfg, done);
      portENTER_CRITICAL(&s_mux);
      if (ok) {
        s_running = true;
        s_failures = 0;
        s_upSinceMs = now;
        s_phase = "el_sikisma_bekleniyor";
      } else {
        if (s_failures < 1000) s_failures++;
        failures = s_failures;
        s_phase = "baslatma_hatasi";
      }
      portEXIT_CRITICAL(&s_mux);
      if (ok) {
        runningGen = gen;
        lastUpPollMs = now;
        loggedBlock = false;
      } else {
        uint8_t g = guardGet();  // cokme degil, normal hata: sayaci geri al
        if (g > 0) guardSet((uint8_t)(g - 1));
        nextTryMs = now + retry_delay_ms(failures);
        LogOut.printf("[WG] Tunel baslatilamadi; %lu sn sonra yeniden denenecek\n",
                      (unsigned long)(retry_delay_ms(failures) / 1000));
      }
    } else {
      if (b != StartBlock::Backoff) setPhase(block_name(b));
      if (!loggedBlock || b != lastBlock) {
        if (cfg.on && b != StartBlock::Backoff)
          LogOut.printf("[WG] Tunel bekliyor: %s%s%s\n", block_name(b), b == StartBlock::ConfigInvalid ? " - " : "",
                        b == StartBlock::ConfigInvalid ? err : "");
        loggedBlock = true;
        lastBlock = b;
      }
    }
    memset(cfg.privKey, 0, sizeof(cfg.privKey));
    vTaskDelay(pdMS_TO_TICKS(kTickMs));
  }
}

void loadCfg(Config& c) {
  Preferences p;
  if (!p.begin(kNs, true)) return;
  c.on = p.getBool("on", false);
  p.getString("priv", c.privKey, sizeof(c.privKey));
  p.getString("pub", c.peerPub, sizeof(c.peerPub));
  p.getString("addr", c.address, sizeof(c.address));
  p.getString("ep", c.endpoint, sizeof(c.endpoint));
  c.port = p.getUShort("port", 51820);
  String al = p.getString("allow", "10.77.0.0/24");
  snprintf(c.allowed, sizeof(c.allowed), "%s", al.c_str());
  c.keepalive = p.getUShort("ka", 25);
  p.end();
}

}  // namespace

void wg_init() {
  Config c;
  loadCfg(c);
  portENTER_CRITICAL(&s_mux);
  s_cfg = c;
  s_gen++;
  portEXIT_CRITICAL(&s_mux);
  memset(c.privKey, 0, sizeof(c.privKey));
  BaseType_t ok = xTaskCreatePinnedToCore(wgTask, "wg", 6144, nullptr, 1, nullptr, 0);
  LogOut.printf("[WG] WireGuard gorevi %s; tunel %s\n", ok == pdPASS ? "basladi" : "BASLATILAMADI",
                c.on ? "acik (sartlar saglaninca kurulur)" : "kapali");
}

static bool copyField(char* dst, size_t cap, const char* src) {
  if (src == nullptr) return true;
  size_t n = strlen(src);
  if (n >= cap) return false;
  memcpy(dst, src, n + 1);
  return true;
}

bool wg_apply_config(const WgCfgChange& ch, const char** err) {
  const char* dummy;
  if (err == nullptr) err = &dummy;
  *err = "";
  Config next;
  portENTER_CRITICAL(&s_mux);
  next = s_cfg;
  portEXIT_CRITICAL(&s_mux);

  bool ok = true;
  if (ch.clearPrivKey) memset(next.privKey, 0, sizeof(next.privKey));
  else if (ch.privKey != nullptr && ch.privKey[0] != '\0') {
    if (!valid_key_b64(ch.privKey)) { *err = "Ozel anahtar 44 karakter base64 olmali"; ok = false; }
    else copyField(next.privKey, sizeof(next.privKey), ch.privKey);
  }
  if (ok && ch.peerPub && !copyField(next.peerPub, sizeof(next.peerPub), ch.peerPub)) { *err = "Sunucu anahtari cok uzun"; ok = false; }
  if (ok && ch.address && !copyField(next.address, sizeof(next.address), ch.address)) { *err = "Adres cok uzun"; ok = false; }
  if (ok && ch.endpoint && !copyField(next.endpoint, sizeof(next.endpoint), ch.endpoint)) { *err = "Uc nokta cok uzun"; ok = false; }
  if (ok && ch.allowed && !copyField(next.allowed, sizeof(next.allowed), ch.allowed)) { *err = "AllowedIPs cok uzun"; ok = false; }
  if (ok && ch.port >= 0) {
    if (ch.port < 1 || ch.port > 65535) { *err = "Port 1-65535 olmali"; ok = false; }
    else next.port = (uint16_t)ch.port;
  }
  if (ok && ch.keepalive >= 0) {
    if (ch.keepalive > kKeepaliveMax) { *err = "Keepalive 0-3600 sn olmali"; ok = false; }
    else next.keepalive = (uint16_t)ch.keepalive;
  }
  if (ok && ch.on >= 0) next.on = ch.on != 0;
  // Acik kaydediliyorsa tum ayar gecerli olmali; kapaliyken eksik ayar saklanabilir.
  if (ok && next.on && !validate(next, err)) ok = false;
  if (ok && next.on && auth_must_change_password()) {
    *err = "Once panel parolasini degistirin (varsayilan parolayla tunel acilmaz)";
    ok = false;
  }
  if (!ok) { memset(next.privKey, 0, sizeof(next.privKey)); return false; }

  Preferences p;
  if (!p.begin(kNs, false)) { memset(next.privKey, 0, sizeof(next.privKey)); *err = "NVS acilamadi"; return false; }
  bool w = p.putBool("on", next.on) > 0;
  if (next.privKey[0]) w &= p.putString("priv", next.privKey) > 0;
  else if (p.isKey("priv")) p.remove("priv");
  w &= p.putString("pub", next.peerPub) > 0 || next.peerPub[0] == '\0';
  w &= p.putString("addr", next.address) > 0 || next.address[0] == '\0';
  w &= p.putString("ep", next.endpoint) > 0 || next.endpoint[0] == '\0';
  w &= p.putUShort("port", next.port) > 0;
  w &= p.putString("allow", next.allowed) > 0;
  w &= p.putUShort("ka", next.keepalive) > 0;
  p.putUChar("guard", 0);  // yeni ayar: cokme korumasi sifirlanir
  p.end();
  if (!w) { memset(next.privKey, 0, sizeof(next.privKey)); *err = "NVS yazilamadi"; return false; }

  portENTER_CRITICAL(&s_mux);
  s_cfg = next;
  s_gen++;
  s_failures = 0;
  portEXIT_CRITICAL(&s_mux);
  LogOut.printf("[WG] Ayar kaydedildi: %s, adres %s, AllowedIPs %s, anahtar %s\n", next.on ? "acik" : "kapali",
                next.address, next.allowed, next.privKey[0] ? "ayarli" : "yok");
  memset(next.privKey, 0, sizeof(next.privKey));
  return true;
}

void wg_status_json(char* out, size_t outLen) {
  if (out == nullptr || outLen == 0) return;
  Config c;
  const char* phase;
  bool running, up;
  uint32_t failures, upSince, hb, ha;
  portENTER_CRITICAL(&s_mux);
  c = s_cfg;
  phase = s_phase;
  running = s_running;
  up = s_peerUp;
  failures = s_failures;
  upSince = s_upSinceMs;
  hb = s_heapBeforeStart;
  ha = s_heapAfterStart;
  portEXIT_CRITICAL(&s_mux);
  bool privSet = c.privKey[0] != '\0';
  memset(c.privKey, 0, sizeof(c.privKey));
  // Alanlar dogrulanmis karakter kumesinden (base64 / IPv4 / host); JSON kacisi gerekmez ama emin olmak icin filtrele.
  auto safe = [](char* s) { for (; *s; ++s) if (*s == '"' || *s == '\\' || (unsigned char)*s < 0x20) *s = '?'; };
  safe(c.peerPub); safe(c.address); safe(c.endpoint); safe(c.allowed);
  snprintf(out, outLen,
           "{\"on\":%s,\"privSet\":%s,\"peerPub\":\"%s\",\"address\":\"%s\",\"endpoint\":\"%s\",\"port\":%u,"
           "\"allowed\":\"%s\",\"keepalive\":%u,\"phase\":\"%s\",\"running\":%s,\"up\":%s,\"failures\":%lu,"
           "\"upSec\":%ld,\"heapBefore\":%lu,\"heapAfter\":%lu,\"defaultPassword\":%s}",
           c.on ? "true" : "false", privSet ? "true" : "false", c.peerPub, c.address, c.endpoint, (unsigned)c.port,
           c.allowed, (unsigned)c.keepalive, phase, running ? "true" : "false", up ? "true" : "false",
           (unsigned long)failures, running ? (long)((millis() - upSince) / 1000UL) : -1L, (unsigned long)hb,
           (unsigned long)ha, auth_must_change_password() ? "true" : "false");
}
