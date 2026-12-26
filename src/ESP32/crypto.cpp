#include "crypto.h"
#include <HMACBuilder.h>
#include <SHA2Builder.h>

void hmac_sha256(const uint8_t* key, size_t keylen, const uint8_t* msg, size_t msglen, uint8_t out[32])
{
  SHA256Builder sha256;
  HMACBuilder hmac(&sha256);
  hmac.setKey(key, keylen);
  hmac.begin();
  hmac.add(msg, msglen);
  hmac.calculate();
  hmac.getBytes(out);
}
