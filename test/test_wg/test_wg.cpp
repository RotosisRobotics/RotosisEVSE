// Host (native) birim testleri: src/net/wg_core.cpp (WireGuard ayar dogrulama ve baslatma karari)
#include <unity.h>
#include <string.h>

#include "net/wg_core.h"

using namespace evse_wg;

void setUp() {}
void tearDown() {}

// Sahte anahtarlar (gercek degil): 43 base64 + '=' ; son anlamli karakterin alt 2 biti 0
static const char* kKeyA = "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA=";
static const char* kKeyB = "BBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBBA=";

static Config good() {
  Config c;
  c.on = true;
  strcpy(c.privKey, kKeyA);
  strcpy(c.peerPub, kKeyB);
  strcpy(c.address, "10.77.0.10");
  strcpy(c.endpoint, "130.162.224.213");
  c.port = 51820;
  strcpy(c.allowed, "10.77.0.0/24");
  c.keepalive = 25;
  return c;
}

static void test_key_and_ip_parsing() {
  TEST_ASSERT_TRUE(valid_key_b64(kKeyA));
  TEST_ASSERT_FALSE(valid_key_b64("AAAA"));
  TEST_ASSERT_FALSE(valid_key_b64("AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA"));  // '=' yok
  TEST_ASSERT_FALSE(valid_key_b64("AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA-="));  // url alfabesi degil
  TEST_ASSERT_FALSE(valid_key_b64("AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAB="));  // kanonik degil
  TEST_ASSERT_FALSE(valid_key_b64(nullptr));
  uint32_t ip;
  TEST_ASSERT_TRUE(parse_ipv4("10.77.0.10", &ip));
  TEST_ASSERT_EQUAL_HEX32(0x0A4D000A, ip);
  TEST_ASSERT_FALSE(parse_ipv4("10.77.0", &ip));
  TEST_ASSERT_FALSE(parse_ipv4("10.77.0.256", &ip));
  TEST_ASSERT_FALSE(parse_ipv4("10.77.0.01", &ip));
  TEST_ASSERT_FALSE(parse_ipv4("10.77.0.1 ", &ip));
  uint32_t net;
  uint8_t p;
  TEST_ASSERT_TRUE(parse_cidr("10.77.0.0/24", &net, &p));
  TEST_ASSERT_EQUAL_UINT8(24, p);
  TEST_ASSERT_FALSE(parse_cidr("0.0.0.0/0", &net, &p));     // varsayilan rota yasak
  TEST_ASSERT_FALSE(parse_cidr("10.0.0.0/7", &net, &p));    // /8'den genis
  TEST_ASSERT_FALSE(parse_cidr("10.77.0.5/24", &net, &p));  // ag adresi degil
  TEST_ASSERT_TRUE(parse_cidr("10.77.0.10/32", &net, &p));
  TEST_ASSERT_EQUAL_HEX32(0xFFFFFF00u, prefix_mask(24));
  TEST_ASSERT_TRUE(valid_host("vpn.rotosis.com"));
  TEST_ASSERT_FALSE(valid_host("a b"));
  TEST_ASSERT_FALSE(valid_host(""));
}

static void test_validate() {
  const char* err = "";
  Config c = good();
  TEST_ASSERT_TRUE_MESSAGE(validate(c, &err), err);
  c = good(); strcpy(c.address, "10.77.1.10"); TEST_ASSERT_FALSE(validate(c, &err));   // ag disi
  c = good(); strcpy(c.address, "10.77.0.0"); TEST_ASSERT_FALSE(validate(c, &err));    // ag adresi
  c = good(); strcpy(c.address, "10.77.0.255"); TEST_ASSERT_FALSE(validate(c, &err));  // yayin
  c = good(); strcpy(c.allowed, "0.0.0.0/0"); TEST_ASSERT_FALSE(validate(c, &err));
  c = good(); strcpy(c.endpoint, "10.77.0.1"); TEST_ASSERT_FALSE(validate(c, &err));   // uc nokta tunel icinde
  c = good(); c.port = 0; TEST_ASSERT_FALSE(validate(c, &err));
  c = good(); c.keepalive = 4000; TEST_ASSERT_FALSE(validate(c, &err));
  c = good(); c.privKey[0] = '\0'; TEST_ASSERT_FALSE(validate(c, &err));
  c = good(); strcpy(c.peerPub, kKeyA); TEST_ASSERT_FALSE(validate(c, &err));          // ayni anahtar
  Config d;  // varsayilan
  TEST_ASSERT_FALSE(d.on);  // varsayilan KAPALI
}

static void test_start_block() {
  Config c = good();
  uint32_t sta = 0xC0A80179u;  // 192.168.1.121
  uint32_t m24 = 0xFFFFFF00u;
  TEST_ASSERT_EQUAL_INT((int)StartBlock::None, (int)start_block(c, true, true, true, sta, m24, false));
  Config off = good(); off.on = false;
  TEST_ASSERT_EQUAL_INT((int)StartBlock::Off, (int)start_block(off, true, true, true, sta, m24, false));
  TEST_ASSERT_EQUAL_INT((int)StartBlock::ConfigInvalid, (int)start_block(c, false, true, true, sta, m24, false));
  // 1.1.79: varsayilan parola sarti yok
  TEST_ASSERT_EQUAL_INT((int)StartBlock::NoWifi, (int)start_block(c, true, false, true, 0, 0, false));
  TEST_ASSERT_EQUAL_INT((int)StartBlock::NoTime, (int)start_block(c, true, true, false, sta, m24, false));
  // Yerel Wi-Fi 10.77.0.0/24 ya da 10.0.0.0/8 ise cakisma
  TEST_ASSERT_EQUAL_INT((int)StartBlock::SubnetClash, (int)start_block(c, true, true, true, 0x0A4D0005u, m24, false));
  TEST_ASSERT_EQUAL_INT((int)StartBlock::SubnetClash, (int)start_block(c, true, true, true, 0x0A010203u, 0xFF000000u, false));
  TEST_ASSERT_EQUAL_INT((int)StartBlock::None, (int)start_block(c, true, true, true, 0x0A4E0005u, m24, false));
  TEST_ASSERT_EQUAL_INT((int)StartBlock::Backoff, (int)start_block(c, true, true, true, sta, m24, true));
  TEST_ASSERT_EQUAL_STRING("varsayilan_parola", block_name(StartBlock::DefaultPassword));
}

static void test_peer_and_hash() {
  const char* err = "";
  TEST_ASSERT_TRUE_MESSAGE(validate_peer("10.77.0.11", kKeyB, "130.162.224.213", 51820, "10.77.0.0/24", 25, &err), err);
  TEST_ASSERT_FALSE(validate_peer("10.77.0.11", "x", "130.162.224.213", 51820, "10.77.0.0/24", 25, &err));
  TEST_ASSERT_FALSE(validate_peer("10.77.0.11", kKeyB, "130.162.224.213", 51820, "0.0.0.0/0", 25, &err));
  TEST_ASSERT_FALSE(validate_peer("10.78.0.11", kKeyB, "130.162.224.213", 51820, "10.77.0.0/24", 25, &err));
  TEST_ASSERT_FALSE(validate_peer("10.77.0.11", kKeyB, "a;rm -rf", 51820, "10.77.0.0/24", 25, &err));
  TEST_ASSERT_TRUE(valid_hash("0a1b2c3d"));
  TEST_ASSERT_FALSE(valid_hash(""));
  TEST_ASSERT_FALSE(valid_hash("0A1B"));                 // buyuk harf yok
  TEST_ASSERT_FALSE(valid_hash("0123456789abcdef0"));    // 17
}

static void test_retry() {
  TEST_ASSERT_EQUAL_UINT32(5000, retry_delay_ms(0));
  TEST_ASSERT_EQUAL_UINT32(10000, retry_delay_ms(1));
  TEST_ASSERT_EQUAL_UINT32(300000, retry_delay_ms(10));
  TEST_ASSERT_EQUAL_UINT32(300000, retry_delay_ms(0xFFFFFFFFu));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_key_and_ip_parsing);
  RUN_TEST(test_validate);
  RUN_TEST(test_start_block);
  RUN_TEST(test_peer_and_hash);
  RUN_TEST(test_retry);
  return UNITY_END();
}
