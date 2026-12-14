#pragma once
// WireGuard istemcisi (fw 1.1.78) - donanimdan bagimsiz cekirdek (native testli).
// Ayar dogrulama ve "tunel baslatilabilir mi" karari. Ag/lwIP kodu wg_tunnel.cpp'dedir.
//
// Guvenlik kurallari:
// - Ozel anahtar derlemeye gomulmez; panelden girilir, NVS'de durur, hicbir yanitta geri donmez.
// - Tunel yalniz AllowedIPs agi icindir (en genis /8). 0.0.0.0/0 gibi varsayilan rota KABUL EDILMEZ:
//   bulut yoklamasi ve normal internet tunele girmez.
// - Varsayilan panel parolasi duruyorsa tunel acilmaz (panel tunelden erisilebilir oldugu icin).

#include <stddef.h>
#include <stdint.h>

namespace evse_wg {

constexpr size_t kKeyB64Len = 44;     // 32 bayt base64 (sonu '=')
constexpr size_t kHostMax = 63;
constexpr uint8_t kMinPrefix = 8;     // AllowedIPs en genis /8
constexpr uint16_t kKeepaliveMax = 3600;

// 44 karakter standart base64, '=' ile biter ve 32 bayta cozulur.
bool valid_key_b64(const char* s);
// "a.b.c.d" -> ag sirasinda degil, host sirasinda uint32 (a<<24|...). Basarisizsa false.
bool parse_ipv4(const char* s, uint32_t* out);
// "a.b.c.d/n" -> ag adresi (host biti sifirlanmis olmali) + prefix. n: kMinPrefix..32
bool parse_cidr(const char* s, uint32_t* net, uint8_t* prefix);
uint32_t prefix_mask(uint8_t prefix);
// IPv4 ya da ana bilgisayar adi ([A-Za-z0-9.-], 1..63)
bool valid_host(const char* s);

struct Config {
  bool on = false;                 // varsayilan KAPALI
  char privKey[kKeyB64Len + 1] = "";
  char peerPub[kKeyB64Len + 1] = "";
  char address[16] = "";           // tunel IP'si, ornek 10.77.0.10
  char endpoint[kHostMax + 1] = "";
  uint16_t port = 51820;
  char allowed[19] = "10.77.0.0/24";
  uint16_t keepalive = 25;         // sn, 0 = kapali
};

// Hepsi dogru mu? err: kisa ASCII aciklama.
bool validate(const Config& c, const char** err);
// Ozel anahtar haric alanlar (sunucudan gelen otomatik ayar da bununla dogrulanir).
bool validate_peer(const char* address, const char* peerPub, const char* endpoint, uint16_t port,
                   const char* allowed, uint16_t keepalive, const char** err);
// Sunucunun ayar ozeti: 1..16 kucuk hex.
bool valid_hash(const char* s);

enum class StartBlock : uint8_t {
  None = 0,         // baslatilabilir
  Off,              // kapali
  ConfigInvalid,    // ayar eksik/gecersiz
  DefaultPassword,  // (1.1.79'dan beri kullanilmiyor; geriye uyum icin duruyor)
  NoWifi,           // istasyon Wi-Fi'si bagli degil
  NoTime,           // NTP saati yok (el sikisma zaman damgasi gerekir)
  SubnetClash,      // AllowedIPs yerel Wi-Fi agiyla cakisiyor
  Backoff           // son deneme basarisiz, bekleniyor
};
const char* block_name(StartBlock b);

// staIp/staMask: istasyon Wi-Fi'sinin adresi ve maskesi (host sirasinda).
// 1.1.79: "varsayilan panel parolasi" sarti KALDIRILDI (Mustafa Bey karari; tunel otomatik kurulur).
StartBlock start_block(const Config& c, bool configValid, bool wifiUp, bool timeValid,
                       uint32_t staIp, uint32_t staMask, bool inBackoff);

// Basarisiz baslatma denemeleri arasi bekleme: 5 sn * 2^n, en cok 300 sn.
uint32_t retry_delay_ms(uint32_t failures);

}  // namespace evse_wg
