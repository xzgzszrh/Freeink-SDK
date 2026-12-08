#include "SecureClient.h"

#include <new>

// wolfSSL is only pulled in when explicitly enabled. This keeps the default SDK
// build free of the wolfSSL dependency while leaving a single, well-defined
// integration point for the TLS 1.3 transport.
// FREEINK_NET_MBEDTLS takes precedence: FREEINK_NET_WOLFSSL also tells the
// rest of the SDK that https is available, whichever stack serves it.
#if defined(FREEINK_NET_MBEDTLS)
#include <errno.h>
#include <esp_crt_bundle.h>
#include <esp_tls.h>
#include <WiFi.h>

#include <algorithm>
#include <lwip/sockets.h>
#elif defined(FREEINK_NET_WOLFSSL)
#include <Network.h>
#include <time.h>
#include <wolfssl/ssl.h>
#include <wolfssl/wolfcrypt/error-crypt.h>

#include "CaBundle.h"
#endif

namespace freeink {

bool SecureClient::tls13Available() {
#if defined(FREEINK_NET_WOLFSSL) || defined(FREEINK_NET_MBEDTLS)
  return true;
#else
  return false;
#endif
}

SecureClient::~SecureClient() { stop(); }

void SecureClient::setCACert(const char* rootCA) { _rootCA = rootCA; _insecure = false; }
void SecureClient::setCABundle() { _rootCA = nullptr; _insecure = false; }
void SecureClient::setInsecure() { _insecure = true; }

#if defined(FREEINK_NET_WOLFSSL) && !defined(FREEINK_NET_MBEDTLS)

namespace {
// Bridge wolfSSL's I/O to the underlying WiFiClient transport.
int wcSend(WOLFSSL* /*ssl*/, char* buf, int sz, void* ctx) {
  auto* t = static_cast<WiFiClient*>(ctx);
  const int n = t->write(reinterpret_cast<const uint8_t*>(buf), sz);
  if (n <= 0) {
    // A dead transport must surface as CONN_CLOSE: mapping it to WANT_WRITE
    // makes the handshake spin until the deadline instead of failing fast.
    if (!t->connected()) return WOLFSSL_CBIO_ERR_CONN_CLOSE;
    return WOLFSSL_CBIO_ERR_WANT_WRITE;
  }
  return n;
}
int wcRecv(WOLFSSL* /*ssl*/, char* buf, int sz, void* ctx) {
  auto* t = static_cast<WiFiClient*>(ctx);
  if (!t->connected() && t->available() == 0) return WOLFSSL_CBIO_ERR_CONN_CLOSE;
  if (t->available() == 0) return WOLFSSL_CBIO_ERR_WANT_READ;
  const int n = t->read(reinterpret_cast<uint8_t*>(buf), sz);
  if (n <= 0) return WOLFSSL_CBIO_ERR_WANT_READ;
  return n;
}

bool isWantIo(const int err) {
  // Only the wolfSSL_get_error() codes. The WOLFSSL_CBIO_ERR_* callback return
  // codes never come out of wolfSSL_get_error and collide with fatal wolfCrypt
  // errors (MP_MEM is -2 == WOLFSSL_CBIO_ERR_WANT_READ); matching them here made
  // an out-of-memory handshake spin until the deadline instead of failing fast.
  return err == WOLFSSL_ERROR_WANT_READ || err == WOLFSSL_ERROR_WANT_WRITE;
}

// Bundle trust (no root given): wolfSSL holds no CA, so the top of every chain
// reports "no signer" to this callback, which then checks the whole chain once
// against the ESP-IDF bundle (verifyChainWithCaBundle) and answers every later
// complaint about this chain with that verdict. connectWithMethod() also
// refuses a handshake that finished without a trusted verdict.
struct BundleCheck {
  const char* host = nullptr;
  uint8_t verdict = 0;  // 0 not checked, 1 trusted, 2 rejected
};
constexpr int kMaxChain = 12;
// Clock set by SNTP (after 2025-01-01): wolfSSL's validity-date verdicts stand.
// mbedTLS here has no time source (MBEDTLS_HAVE_TIME_DATE off), like esp-tls.
constexpr time_t kClockSet = 1735689600;

int bundleVerify(const int preverify, WOLFSSL_X509_STORE_CTX* store) {
  if (preverify) return 1;
  auto* check = store ? static_cast<BundleCheck*>(store->userCtx) : nullptr;
  if (!check) return 0;
  if (check->verdict == 0) {
    const int count = store->totalCerts;
    check->verdict = 2;
    if (store->certs && count > 0 && count <= kMaxChain) {
      const uint8_t* der[kMaxChain];
      size_t len[kMaxChain];
      for (int i = 0; i < count; ++i) {
        der[i] = store->certs[i].buffer;
        len[i] = store->certs[i].length;
      }
      if (verifyChainWithCaBundle(der, len, count, check->host)) check->verdict = 1;
    }
  }
  if (check->verdict != 1) return 0;
  if ((store->error == ASN_AFTER_DATE_E || store->error == ASN_BEFORE_DATE_E) && time(nullptr) > kClockSet) {
    if (Serial) Serial.printf("[SecureClient] certificate outside its validity period: %s\n", check->host);
    return 0;
  }
  return 1;
}
}  // namespace

int SecureClient::connectWithMethod(const char* host, uint16_t port, void* method, const char* label) {
#if defined(FREEINK_WOLFSSL_DEBUG)
  // Routes wolfSSL's internal trace through wolfSSL_Arduino_Serial_Print (the
  // application provides that hook). Shows exactly where a handshake stalls.
  static bool debugEnabled = false;
  if (!debugEnabled) {
    wolfSSL_Debugging_ON();
    debugEnabled = true;
  }
#endif
  const uint32_t started = millis();
  stop();
  const uint32_t timeoutMs = getTimeout();
  if (abortRequested()) return 0;
  _transport.setConnectionTimeout(timeoutMs);
  _tcpConnected = false;
  if (!_transport.connect(host, port)) {
    if (Serial) Serial.printf("[SecureClient] TCP connect failed (%s): %s:%u\n", label, host, port);
    return 0;
  }
  _tcpConnected = true;
  if (abortRequested()) {
    _transport.stop();
    return 0;
  }

  auto* ctx = wolfSSL_CTX_new(static_cast<WOLFSSL_METHOD*>(method));
  if (!ctx) {
    if (Serial) Serial.printf("[SecureClient] CTX alloc failed (%s), free heap %u\n", label, (unsigned)ESP.getFreeHeap());
    _transport.stop();
    return 0;
  }
  _ctx = ctx;

  const bool useBundle = !_insecure && !_rootCA;
  BundleCheck bundle;
  bundle.host = host;
  if (_insecure) {
    wolfSSL_CTX_set_verify(ctx, WOLFSSL_VERIFY_NONE, nullptr);
  } else if (useBundle) {
    wolfSSL_CTX_set_verify(ctx, WOLFSSL_VERIFY_PEER, bundleVerify);
  } else if (_rootCA) {
    // CrossPoint: fail closed on invalid trust anchors and verify the peer.
    const int caResult = wolfSSL_CTX_load_verify_buffer(ctx, reinterpret_cast<const unsigned char*>(_rootCA), strlen(_rootCA), WOLFSSL_FILETYPE_PEM);
    if (caResult != WOLFSSL_SUCCESS) {
      if (Serial) Serial.printf("[SecureClient] CA load failed: %d\n", caResult);
      stop();
      return 0;
    }
    wolfSSL_CTX_set_verify(ctx, WOLFSSL_VERIFY_PEER, nullptr);
  }
  wolfSSL_SetIORecv(ctx, wcRecv);
  wolfSSL_SetIOSend(ctx, wcSend);

  auto* ssl = wolfSSL_new(ctx);
  if (!ssl) {
    if (Serial) Serial.printf("[SecureClient] SSL alloc failed (%s), free heap %u\n", label, (unsigned)ESP.getFreeHeap());
    stop();
    return 0;
  }
  _ssl = ssl;
  // CrossPoint: SNI selects a host; it does not authenticate its name.
  if (!_insecure && wolfSSL_check_domain_name(ssl, host) != WOLFSSL_SUCCESS) {
    stop();
    return 0;
  }
  if (useBundle) wolfSSL_SetCertCbCtx(ssl, &bundle);
  wolfSSL_SetIOReadCtx(ssl, &_transport);
  wolfSSL_SetIOWriteCtx(ssl, &_transport);
  wolfSSL_UseSNI(ssl, WOLFSSL_SNI_HOST_NAME, host, strlen(host));
#if defined(WOLFSSL_TLS13) && defined(HAVE_CURVE25519)
  // Pin the TLS 1.3 key_share to X25519. wolfSSL's default is a
  // P-256 share, generated with fast-math bignums that WOLFSSL_SMALL_STACK
  // heap-allocates at ~4KB apiece (FP_MAX_BITS-sized) -- at the free-heap
  // levels a reading session leaves (~45-50KB) that keygen fails with MP_MEM
  // and the ClientHello is never sent. Curve25519 uses fixed 32-byte field
  // arithmetic with no bignum temporaries. A server without X25519 answers
  // with a HelloRetryRequest and wolfSSL falls back to its group list.
  wolfSSL_UseKeyShare(ssl, WOLFSSL_ECC_X25519);
#endif
#ifdef HAVE_MAX_FRAGMENT
  // Ask the peer to cap TLS records at 2KB (RFC 6066 max_fragment_length).
  // wolfSSL sizes its receive buffer to each incoming record, so a default
  // 16KB record demands a ~17KB contiguous allocation per record -- measured
  // failing (MEMORY_E mid-download) at the ~20KB free heap a busy activity
  // leaves. With 2KB records the receive buffer stays trivial. Servers that
  // ignore the extension keep 16KB records and behave as before.
  wolfSSL_UseMaxFragment(ssl, WOLFSSL_MFL_2_11);
#endif

  // The recv callback is non-blocking (returns WANT_READ when no bytes are
  // buffered), so wolfSSL_connect must be retried across handshake round-trips
  // rather than called once.
  const uint32_t deadline = millis() + timeoutMs;
  int ret;
  while ((ret = wolfSSL_connect(ssl)) != WOLFSSL_SUCCESS) {
    const int err = wolfSSL_get_error(ssl, ret);
    if (!isWantIo(err)) {
      if (Serial) Serial.printf("[SecureClient] wolfSSL_connect failed (%s): %d\n", label, err);
      stop();
      return 0;
    }
    if (abortRequested()) {
      if (Serial) Serial.printf("[SecureClient] handshake aborted by caller (%s)\n", label);
      stop();
      return 0;
    }
    if (static_cast<int32_t>(millis() - deadline) >= 0) {
      if (Serial) {
        Serial.printf("[SecureClient] handshake timeout (%s): last err %d, transport %s, free heap %u\n", label, err,
                      _transport.connected() ? "up" : "down", (unsigned)ESP.getFreeHeap());
      }
      stop();
      return 0;
    }
    delay(5);
  }
  if (useBundle) {
    // `bundle` lives on this frame: wolfSSL must not reach it after the handshake.
    wolfSSL_SetCertCbCtx(ssl, nullptr);
    if (bundle.verdict != 1) {
      if (Serial) Serial.printf("[SecureClient] no trusted certificate chain (%s): %s\n", label, host);
      stop();
      return 0;
    }
  }
  _connected = true;
  if (Serial) {
    Serial.printf("[SecureClient] handshake ok (%s): %s / %s in %lu ms\n", label, wolfSSL_get_version(ssl),
                  wolfSSL_get_cipher(ssl), (unsigned long)(millis() - started));
  }
  return 1;
}

bool SecureClient::abortRequested() {
  if (!_shouldAbort || !_shouldAbort()) return false;
  _aborted = true;
  return true;
}

int SecureClient::connect(const char* host, uint16_t port) {
  _aborted = false;
  // upstream SDK 7ca28e5: Arduino-ESP32 3.3.x NetworkClient::connect(host) treats a failed DNS lookup
  // (hostByName() < 0) as success and waits out the connect timeout on 0.0.0.0; resolve first.
  if (abortRequested()) return 0;
  {
    IPAddress resolved;
    if (Network.hostByName(host, resolved) != 1) {
      if (Serial) Serial.printf("[SecureNet] DNS lookup failed: %s\n", host);
      return 0;
    }
  }
  // Negotiate the highest mutually supported version rather than pinning TLS 1.3:
  // self-hosted / Let's Encrypt nginx often tops out at TLS 1.2, and a 1.3-only
  // client fails those handshakes outright. v23 still selects 1.3 when the peer
  // offers it (WOLFSSL_TLS13 is enabled) and falls back to 1.2 otherwise.
  if (connectWithMethod(host, port, wolfSSLv23_client_method(), "auto")) return 1;
  // Only a failed handshake can be a TLS version problem; don't retry a dead host (upstream SDK 7ca28e5).
  if (_aborted || !_tcpConnected) return 0;

  // Some TLS 1.2-only servers are intolerant of a TLS 1.3-capable ClientHello
  // and abort with a fatal handshake_failure alert. Retry with an explicit
  // TLS 1.2 ClientHello before giving up.
  if (Serial) Serial.println("[SecureClient] retrying with TLS 1.2-only handshake");
  return connectWithMethod(host, port, wolfTLSv1_2_client_method(), "tls1.2");
}

int SecureClient::connect(IPAddress ip, uint16_t port) {
  char host[16];
  snprintf(host, sizeof(host), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  return connect(host, port);
}

size_t SecureClient::write(const uint8_t* buf, size_t size) {
  if (!_connected) return 0;
  const int n = wolfSSL_write(static_cast<WOLFSSL*>(_ssl), buf, size);
  return n > 0 ? static_cast<size_t>(n) : 0;
}

int SecureClient::read(uint8_t* buf, size_t size) {
  if (!_connected) return -1;
  auto* ssl = static_cast<WOLFSSL*>(_ssl);
  const int n = wolfSSL_read(ssl, buf, size);
  if (n > 0) return n;

  const int err = wolfSSL_get_error(ssl, n);
  if (isWantIo(err)) return 0;
  if (err == WOLFSSL_ERROR_ZERO_RETURN) {
    _connected = false;
    return 0;
  }
  // A mid-stream failure is invisible to callers (they just see the connection
  // die); the error code distinguishes an OOM (MEMORY_E -125) from a peer
  // drop or MAC failure.
  if (Serial) {
    Serial.printf("[SecureClient] read failed: %d, free heap %u, max block %u\n", err, (unsigned)ESP.getFreeHeap(),
                  (unsigned)ESP.getMaxAllocHeap());
  }
  _connected = false;
  return -1;
}

int SecureClient::available() {
  if (!_connected) return 0;
  return wolfSSL_pending(static_cast<WOLFSSL*>(_ssl)) + _transport.available();
}

void SecureClient::stop() {
  if (_ssl) { wolfSSL_free(static_cast<WOLFSSL*>(_ssl)); _ssl = nullptr; }
  if (_ctx) { wolfSSL_CTX_free(static_cast<WOLFSSL_CTX*>(_ctx)); _ctx = nullptr; }
  _transport.stop();
  _connected = false;
}

uint8_t SecureClient::connected() { return _connected && _transport.connected(); }

#elif defined(FREEINK_NET_MBEDTLS)

// ESP-IDF builds mbedTLS and esp-tls from source with this project's sdkconfig
// (TLS 1.3 on, buffers in PSRAM), so on boards built with
// framework = arduino, espidf the system stack covers what wolfSSL was brought
// in for. _ssl owns an esp_tls_t; _transport stays unused.
namespace {
esp_tls_t* tls(void* p) { return static_cast<esp_tls_t*>(p); }

// Bytes the TCP stack holds that mbedTLS has not pulled yet.
int socketPending(esp_tls_t* t) {
  int fd = -1;
  if (esp_tls_get_conn_sockfd(t, &fd) != ESP_OK || fd < 0) return 0;
  int n = 0;
  if (lwip_ioctl(fd, FIONREAD, &n) < 0) return 0;
  return n > 0 ? n : 0;
}

// True once the peer has closed (or reset) the socket.
bool socketClosed(esp_tls_t* t) {
  int fd = -1;
  if (esp_tls_get_conn_sockfd(t, &fd) != ESP_OK || fd < 0) return true;
  uint8_t b;
  const int r = lwip_recv(fd, &b, 1, MSG_PEEK | MSG_DONTWAIT);
  if (r == 0) return true;
  if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return true;
  return false;
}
}  // namespace

int SecureClient::connectWithMethod(const char* host, uint16_t port, void* method, const char* label) {
  (void)method;
  const uint32_t started = millis();
  stop();
  if (abortRequested()) return 0;
  esp_tls_t* t = esp_tls_init();
  if (!t) return 0;
  _ssl = t;

  esp_tls_cfg_t cfg = {};
  // Short attempts: connect() retries, and a dead link would otherwise sit out
  // the caller's whole timeout on one SYN.
  cfg.timeout_ms = static_cast<int>(std::min<uint32_t>(getTimeout(), 10000));
  // esp-tls connects to the first getaddrinfo() result only. With AF_UNSPEC a
  // network that hands out AAAA records it cannot route (fake-IP DNS proxies,
  // ULA-only LANs) leaves the connect hanging until it aborts; IPv4 always works.
  cfg.addr_family = ESP_TLS_AF_INET;
  if (!_insecure && _rootCA) {
    cfg.cacert_buf = reinterpret_cast<const unsigned char*>(_rootCA);
    cfg.cacert_bytes = strlen(_rootCA) + 1;
  } else {
    // CONFIG_ESP_TLS_INSECURE is off, so "insecure" verifies against the
    // built-in Mozilla bundle instead of skipping verification.
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
  }
  if (esp_tls_conn_new_sync(host, strlen(host), port, &cfg, t) != 1) {
    int code = 0, flags = 0;
    esp_tls_error_handle_t eh = nullptr;
    if (esp_tls_get_error_handle(t, &eh) == ESP_OK && eh) esp_tls_get_and_clear_last_error(eh, &code, &flags);
    if (Serial) {
      Serial.printf("[SecureClient] connect failed (%s): %s:%u code -0x%x flags 0x%x, free heap %u\n", label, host, port,
                    -code, flags, (unsigned)ESP.getFreeHeap());
    }
    stop();
    return 0;
  }
  if (abortRequested()) {
    stop();
    return 0;
  }
  _connected = true;
  if (Serial) Serial.printf("[SecureClient] handshake ok (%s): %s in %lu ms\n", label, host, (unsigned long)(millis() - started));
  return 1;
}

bool SecureClient::abortRequested() {
  if (!_shouldAbort || !_shouldAbort()) return false;
  _aborted = true;
  return true;
}

int SecureClient::connect(const char* host, uint16_t port) {
  _aborted = false;
  // ESP32-S31: for 15-50 s after (re)association the radio receives no unicast
  // until the AP opens a block-ack session, so the first connects time out or
  // abort while later ones take ~30 ms. Retry in short attempts while the link
  // is up instead of failing the caller's request outright.
  constexpr uint32_t kBudgetMs = 60000;
  const uint32_t started = millis();
  for (int attempt = 1;; ++attempt) {
    if (connectWithMethod(host, port, nullptr, "esp-tls")) return 1;
    if (_aborted || WiFi.status() != WL_CONNECTED || millis() - started >= kBudgetMs) return 0;
    if (Serial) Serial.printf("[SecureClient] connect retry %d after %lu ms\n", attempt, (unsigned long)(millis() - started));
    for (int i = 0; i < 10; ++i) {
      if (abortRequested()) return 0;
      delay(100);
    }
  }
}

int SecureClient::connect(IPAddress ip, uint16_t port) {
  char host[16];
  snprintf(host, sizeof(host), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  return connect(host, port);
}

size_t SecureClient::write(const uint8_t* buf, size_t size) {
  if (!_connected || !_ssl) return 0;
  size_t done = 0;
  while (done < size) {
    const ssize_t n = esp_tls_conn_write(tls(_ssl), buf + done, size - done);
    if (n > 0) {
      done += static_cast<size_t>(n);
    } else if (n == ESP_TLS_ERR_SSL_WANT_READ || n == ESP_TLS_ERR_SSL_WANT_WRITE) {
      delay(1);
    } else {
      _connected = false;
      break;
    }
  }
  return done;
}

int SecureClient::read(uint8_t* buf, size_t size) {
  if (!_connected || !_ssl) return -1;
  auto* t = tls(_ssl);
  // Non-blocking contract: with nothing decrypted or queued, report 0 like
  // WANT_READ instead of parking in the socket timeout.
  if (esp_tls_get_bytes_avail(t) <= 0 && socketPending(t) == 0) {
    if (socketClosed(t)) {
      _connected = false;
      return -1;
    }
    return 0;
  }
  const ssize_t n = esp_tls_conn_read(t, buf, size);
  if (n > 0) return static_cast<int>(n);
  if (n == ESP_TLS_ERR_SSL_WANT_READ || n == ESP_TLS_ERR_SSL_WANT_WRITE) return 0;
  // 0 is a clean close_notify; anything else is a stream error.
  if (n < 0 && Serial) Serial.printf("[SecureClient] read failed: -0x%x, free heap %u\n", (unsigned)-n, (unsigned)ESP.getFreeHeap());
  _connected = false;
  return n == 0 ? 0 : -1;
}

int SecureClient::available() {
  if (!_connected || !_ssl) return 0;
  auto* t = tls(_ssl);
  const ssize_t plain = esp_tls_get_bytes_avail(t);
  return static_cast<int>(plain > 0 ? plain : 0) + socketPending(t);
}

void SecureClient::stop() {
  if (_ssl) {
    esp_tls_conn_destroy(tls(_ssl));
    _ssl = nullptr;
  }
  _connected = false;
}

uint8_t SecureClient::connected() {
  if (!_connected || !_ssl) return 0;
  // Data still buffered after the peer closed counts as connected so callers drain it.
  if (available() > 0) return 1;
  if (socketClosed(tls(_ssl))) {
    _connected = false;
    return 0;
  }
  return 1;
}

#else  // no TLS backend — inert stub so the SDK builds without wolfSSL.

int SecureClient::connect(const char* host, uint16_t port) {
  (void)host; (void)port;
  if (Serial) Serial.println("[SecureClient] TLS 1.3 unavailable: build with -DFREEINK_NET_WOLFSSL=1");
  return 0;
}
int SecureClient::connect(IPAddress ip, uint16_t port) { (void)ip; (void)port; return 0; }
size_t SecureClient::write(const uint8_t* buf, size_t size) { (void)buf; (void)size; return 0; }
int SecureClient::read(uint8_t* buf, size_t size) { (void)buf; (void)size; return -1; }
int SecureClient::available() { return 0; }
void SecureClient::stop() { _transport.stop(); _connected = false; }
uint8_t SecureClient::connected() { return 0; }

#endif

// --- transport-agnostic single-byte helpers (shared) ---
size_t SecureClient::write(uint8_t b) { return write(&b, 1); }
int SecureClient::read() {
  uint8_t b;
  return read(&b, 1) == 1 ? b : -1;
}
int SecureClient::peek() { return -1; }
void SecureClient::flush() {}

}  // namespace freeink
