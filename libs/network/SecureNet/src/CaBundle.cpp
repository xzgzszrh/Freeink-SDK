#include "CaBundle.h"

#if defined(FREEINK_NET_WOLFSSL) && !defined(FREEINK_NET_MBEDTLS)

#include <Arduino.h>
#include <esp_crt_bundle.h>
#include <mbedtls/ssl.h>
#include <mbedtls/x509_crt.h>

#include <cstdlib>

namespace freeink {

bool verifyChainWithCaBundle(const uint8_t* const* certs, const size_t* lengths, const int count, const char* host) {
  if (!certs || !lengths || count <= 0 || !host || !*host) return false;
  // Heap, not stack: this runs inside wolfSSL's handshake on whatever task
  // connects, and the two structures are most of a kilobyte together.
  auto* chain = static_cast<mbedtls_x509_crt*>(calloc(1, sizeof(mbedtls_x509_crt)));
  auto* conf = static_cast<mbedtls_ssl_config*>(calloc(1, sizeof(mbedtls_ssl_config)));
  if (!chain || !conf) {
    free(chain);
    free(conf);
    if (Serial) Serial.println("[SecureClient] certificate check: out of memory");
    return false;
  }
  mbedtls_x509_crt_init(chain);
  mbedtls_ssl_config_init(conf);

  int ret = 0;
  for (int i = 0; i < count && ret == 0; ++i) ret = mbedtls_x509_crt_parse_der(chain, certs[i], lengths[i]);
  uint32_t flags = 0;
  if (ret == 0) {
    // attach() points the config at the bundle's verify callback (and its
    // placeholder CA chain); the verification below is the one an esp-tls
    // handshake runs with that config.
    if (esp_crt_bundle_attach(conf) != ESP_OK) {
      ret = -1;
    } else {
#if defined(MBEDTLS_X509_TRUSTED_CERTIFICATE_CALLBACK)
      if (conf->MBEDTLS_PRIVATE(f_ca_cb)) {
        ret = mbedtls_x509_crt_verify_with_ca_cb(chain, conf->MBEDTLS_PRIVATE(f_ca_cb), conf->MBEDTLS_PRIVATE(p_ca_cb),
                                                 &mbedtls_x509_crt_profile_default, host, &flags,
                                                 conf->MBEDTLS_PRIVATE(f_vrfy), conf->MBEDTLS_PRIVATE(p_vrfy));
      } else
#endif
      {
        ret = mbedtls_x509_crt_verify(chain, conf->MBEDTLS_PRIVATE(ca_chain), conf->MBEDTLS_PRIVATE(ca_crl), host,
                                      &flags, conf->MBEDTLS_PRIVATE(f_vrfy), conf->MBEDTLS_PRIVATE(p_vrfy));
      }
    }
  }
  // Not esp_crt_bundle_detach(): that frees the bundle index other connections
  // (esp_http_client on another task) may be verifying against right now.
  mbedtls_ssl_conf_verify(conf, nullptr, nullptr);
  mbedtls_ssl_config_free(conf);
  mbedtls_x509_crt_free(chain);
  free(conf);
  free(chain);

  if (ret != 0 || flags != 0) {
    if (Serial) {
      Serial.printf("[SecureClient] certificate rejected for %s: -0x%x, flags 0x%x\n", host,
                    static_cast<unsigned>(-ret), static_cast<unsigned>(flags));
    }
    return false;
  }
  return true;
}

}  // namespace freeink

#endif  // FREEINK_NET_WOLFSSL && !FREEINK_NET_MBEDTLS
