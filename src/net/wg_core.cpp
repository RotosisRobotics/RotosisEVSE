#include "wg_core.h"

#include <string.h>

namespace evse_wg {

static int b64val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

bool valid_key_b64(const char* s) {
  if (s == nullptr || strlen(s) != kKeyB64Len || s[43] != '=') return false;
  for (size_t i = 0; i < 43; ++i)
    if (b64val(s[i]) < 0) return false;
  // 32 bayt: son anlamli karakterin alt 2 biti sifir olmali (kanonik kodlama)
  return (b64val(s[42]) & 0x3) == 0;
}

bool parse_ipv4(const char* s, uint32_t* out) {
  if (s == nullptr) return false;
  uint32_t v = 0;
  int parts = 0;
  const char* p = s;
  while (parts < 4) {
    if (*p < '0' || *p > '9') return false;
    uint32_t x = 0;
    int digits = 0;
    while (*p >= '0' && *p <= '9') {
      x = x * 10 + (uint32_t)(*p - '0');
      if (++digits > 3 || x > 255) return false;
      ++p;
    }
    if (digits > 1 && p[-digits] == '0') return false;  // bastaki sifir yok
    v = (v << 8) | x;
    ++parts;
    if (parts < 4) {
      if (*p != '.') return false;
      ++p;
    }
  }
  if (*p != '\0') return false;
  if (out) *out = v;
  return true;
}

uint32_t prefix_mask(uint8_t prefix) {
  if (prefix == 0) return 0;
  if (prefix >= 32) return 0xFFFFFFFFu;
  return 0xFFFFFFFFu << (32 - prefix);
}

bool parse_cidr(const char* s, uint32_t* net, uint8_t* prefix) {
  if (s == nullptr) return false;
  const char* slash = strchr(s, '/');
  if (slash == nullptr || slash - s > 15) return false;
  char ip[16];
  memcpy(ip, s, (size_t)(slash - s));
  ip[slash - s] = '\0';
  uint32_t a;
  if (!parse_ipv4(ip, &a)) return false;
  const char* q = slash + 1;
  if (*q < '0' || *q > '9') return false;
  uint32_t n = 0;
  int d = 0;
  while (*q >= '0' && *q <= '9') { n = n * 10 + (uint32_t)(*q - '0'); ++q; if (++d > 2) return false; }
  if (*q != '\0' || n < kMinPrefix || n > 32) return false;
  if ((a & ~prefix_mask((uint8_t)n)) != 0) return false;  // ag adresi olmali
  if (net) *net = a;
  if (prefix) *prefix = (uint8_t)n;
  return true;
}

bool valid_host(const char* s) {
  if (s == nullptr) return false;
  size_t n = strlen(s);
  if (n == 0 || n > kHostMax || s[0] == '.' || s[0] == '-') return false;
  for (size_t i = 0; i < n; ++i) {
    char c = s[i];
    if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '-')) return false;
  }
  return true;
}

bool validate(const Config& c, const char** err) {
  const char* dummy;
  if (err == nullptr) err = &dummy;
  *err = "";
  if (!valid_key_b64(c.privKey)) { *err = "Ozel anahtar 44 karakter base64 olmali"; return false; }
  if (!valid_key_b64(c.peerPub)) { *err = "Sunucu acik anahtari 44 karakter base64 olmali"; return false; }
  if (strcmp(c.privKey, c.peerPub) == 0) { *err = "Ozel anahtar ile sunucu anahtari ayni olamaz"; return false; }
  return validate_peer(c.address, c.peerPub, c.endpoint, c.port, c.allowed, c.keepalive, err);
}

bool validate_peer(const char* address, const char* peerPub, const char* endpoint, uint16_t port,
                   const char* allowed, uint16_t keepalive, const char** err) {
  const char* dummy;
  if (err == nullptr) err = &dummy;
  *err = "";
  if (!valid_key_b64(peerPub)) { *err = "Sunucu acik anahtari 44 karakter base64 olmali"; return false; }
  uint32_t addr, net;
  uint8_t pfx;
  if (!parse_ipv4(address, &addr)) { *err = "Tunel adresi IPv4 olmali (ornek 10.77.0.10)"; return false; }
  if (!parse_cidr(allowed, &net, &pfx)) { *err = "AllowedIPs ornek 10.77.0.0/24 (en genis /8, 0.0.0.0/0 yok)"; return false; }
  uint32_t m = prefix_mask(pfx);
  if ((addr & m) != net) { *err = "Tunel adresi AllowedIPs agi icinde olmali"; return false; }
  if (addr == net || (pfx < 31 && addr == (net | ~m))) { *err = "Tunel adresi ag/yayin adresi olamaz"; return false; }
  if (!valid_host(endpoint)) { *err = "Uc nokta IPv4 ya da alan adi olmali"; return false; }
  uint32_t ep;
  if (parse_ipv4(endpoint, &ep) && (ep & m) == net) { *err = "Uc nokta tunel agi icinde olamaz"; return false; }
  if (port == 0) { *err = "Port 1-65535 olmali"; return false; }
  if (keepalive > kKeepaliveMax) { *err = "Keepalive 0-3600 sn olmali"; return false; }
  return true;
}

bool valid_hash(const char* s) {
  if (s == nullptr) return false;
  size_t n = strlen(s);
  if (n == 0 || n > 16) return false;
  for (size_t i = 0; i < n; ++i)
    if (!((s[i] >= '0' && s[i] <= '9') || (s[i] >= 'a' && s[i] <= 'f'))) return false;
  return true;
}

const char* block_name(StartBlock b) {
  switch (b) {
    case StartBlock::None: return "baslatilabilir";
    case StartBlock::Off: return "kapali";
    case StartBlock::ConfigInvalid: return "ayar_eksik";
    case StartBlock::DefaultPassword: return "varsayilan_parola";
    case StartBlock::NoWifi: return "wifi_yok";
    case StartBlock::NoTime: return "saat_bekleniyor";
    case StartBlock::SubnetClash: return "ag_cakismasi";
    case StartBlock::Backoff: return "yeniden_deneme_bekleniyor";
  }
  return "?";
}

StartBlock start_block(const Config& c, bool configValid, bool wifiUp, bool timeValid,
                       uint32_t staIp, uint32_t staMask, bool inBackoff) {
  if (!c.on) return StartBlock::Off;
  if (!configValid) return StartBlock::ConfigInvalid;
  if (!wifiUp) return StartBlock::NoWifi;
  if (!timeValid) return StartBlock::NoTime;
  uint32_t net;
  uint8_t pfx;
  if (parse_cidr(c.allowed, &net, &pfx)) {
    uint32_t m = prefix_mask(pfx);
    // Iki ag cakisir: daha genis maskeyle ikisi ayni aga duser
    uint32_t wide = (m < staMask) ? m : staMask;
    if (staIp != 0 && (staIp & wide) == (net & wide)) return StartBlock::SubnetClash;
  }
  if (inBackoff) return StartBlock::Backoff;
  return StartBlock::None;
}

uint32_t retry_delay_ms(uint32_t failures) {
  uint32_t d = 5000;
  for (uint32_t i = 0; i < failures && d < 300000; ++i) d *= 2;
  return d > 300000 ? 300000 : d;
}

}  // namespace evse_wg
