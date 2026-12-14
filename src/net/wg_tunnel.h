#pragma once
// WireGuard istemcisi (fw 1.1.78). Varsayilan KAPALI.
// - Ayar NVS "evsewg"de; panelden (Bearer) GET/POST /api/wg ile girilir. Ozel anahtar hicbir yanitta donmez.
// - Tunel yalniz AllowedIPs (or. 10.77.0.0/24) icin: WG arayuzu varsayilan rota YAPILMAZ, bulut yoklamasi ve
//   internet Wi-Fi uzerinden gider. Web paneli tunel adresinden de erisilebilir (WebServer tum arayuzleri dinler).
// - Ayri FreeRTOS gorevi (cekirdek 0, dusuk oncelik); lwIP islemleri tcpip_callback ile tcpip gorevinde yapilir.
//   Ana dongu (sarj/role) hicbir yerde tunel icin beklemez.
// - Baslatma sartlari: ayar gecerli, panel parolasi varsayilan DEGIL, Wi-Fi bagli, NTP saati gecerli,
//   AllowedIPs yerel Wi-Fi agiyla cakismiyor.

#include <Arduino.h>
#include <stddef.h>

void wg_init();  // setup() icinde (web_init + cloud_init'ten sonra)

struct WgCfgChange {
  int on = -1;                 // -1 degismez
  const char* privKey = nullptr;   // nullptr/"" degismez
  bool clearPrivKey = false;
  const char* peerPub = nullptr;
  const char* address = nullptr;
  const char* endpoint = nullptr;
  int32_t port = -1;
  const char* allowed = nullptr;
  int32_t keepalive = -1;
};
// Dogrulayip NVS'ye yazar; gorev yeni ayarla tuneli yeniden kurar. Hata: err (ASCII).
bool wg_apply_config(const WgCfgChange& ch, const char** err);

// Ayar + durum (ozel anahtar YOK, yalniz privSet).
void wg_status_json(char* out, size_t outLen);
