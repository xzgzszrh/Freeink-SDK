#pragma once

// FreeInk SDK — peer-chain check against the ESP-IDF certificate bundle for the
// wolfSSL transport (internal to SecureNet).

#include <cstddef>
#include <cstdint>

namespace freeink {

// Verifies a server's certificate chain (DER, leaf first, as received) and its
// host name the way esp-tls does: mbedTLS walks the chain, and the ESP-IDF
// bundle's verify callback (Mozilla's roots, the same bundle esp_http_client
// attaches) supplies the trust anchor. Only built with the wolfSSL backend; the
// mbedTLS backend attaches the bundle to its own handshake.
bool verifyChainWithCaBundle(const uint8_t* const* certs, const size_t* lengths, int count, const char* host);

}  // namespace freeink
