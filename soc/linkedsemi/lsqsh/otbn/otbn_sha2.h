#ifndef LS_OTBN_SHA2_H_
#define LS_OTBN_SHA2_H_

#include <stdint.h>
#include <stddef.h>

/*
 * One-shot SHA-256 / SHA-384 used by the ECSchnorr scheme.
 *
 * The scheme layer only hashes a short buffer (the x coordinate of a point
 * concatenated with the message digest), so a one-shot interface keeps the
 * code small and avoids pulling the OTBN hash firmware into the scheme path.
 */

#define LS_OTBN_SHA256_BYTES 32
#define LS_OTBN_SHA384_BYTES 48

void ls_otbn_sha256(const uint8_t *data, size_t len,
		    uint8_t out[LS_OTBN_SHA256_BYTES]);
void ls_otbn_sha384(const uint8_t *data, size_t len,
		    uint8_t out[LS_OTBN_SHA384_BYTES]);

#endif /* LS_OTBN_SHA2_H_ */
