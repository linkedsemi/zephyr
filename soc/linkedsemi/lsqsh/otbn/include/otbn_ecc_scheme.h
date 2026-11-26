#ifndef LS_OTBN_ECC_SCHEME_H_
#define LS_OTBN_ECC_SCHEME_H_

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "otbn_pointops.h"

/**
 * @file otbn_ecc_scheme.h
 * @brief ECDSA, SM2 and ECSchnorr signature schemes on top of the OTBN point
 *        operations.
 *
 * The OTBN firmware only exposes point arithmetic (scalar multiplication,
 * base-point multiplication and point addition).  This module implements the
 * *scheme* layer in software: the scalar arithmetic modulo the group order,
 * the sign/verify formulas and the curve validation.  The curve and the
 * scheme are independent axes; every combination of the supported curves
 * (P-256, P-384, SM2) and schemes (ECDSA, SM2, ECSchnorr) is available.
 *
 * Both the point operations and the scalar arithmetic run with the field
 * width selected by @p curve (32 bytes for P-256/SM2, 48 bytes for P-384).
 * All three curves have a = -3, and the point addition and doubling formulas
 * used by the firmware are valid for that parameter.
 *
 * Byte order: every scalar and coordinate in this API is a fixed-width
 * **big-endian** string whose length equals the curve field size (32 or 48
 * bytes, see @ref ls_otbn_pointops_field_bytes).  The underlying pointops API
 * takes little-endian arrays; the conversion happens inside this module.
 *
 * Digest handling: @p e is the already-hashed message digest, big-endian,
 * @c len bytes.  For the SM2 variants no ZA (user identity) hash is applied -
 * the caller must supply the exact value the peer will verify.
 *
 * ECSchnorr: the TPM 2.0 ECSchnorr scheme (TPM_ALG_ECSCHNORR) is
 *
 *   sign:   R = k*G, r = H(x(R) || e) mod n, s = (k + r*d) mod n
 *   verify: R' = s*G - r*Q, valid iff r == H(x(R') || e) mod n
 *
 * where H is the hash named by @p hash and x() is the point x coordinate
 * encoded big-endian in the curve field width.  TPM pairs the hash width with
 * the curve width, so a 32-byte curve requires SHA-256 and a 48-byte curve
 * requires SHA-384; any other combination returns -ENOTSUP.
 *
 * Nonce handling: signing takes the nonce @p k from the caller.  It must be
 * secret, uniformly random and in [1, n-1].  The function never derives or
 * reuses a nonce.  On -EAGAIN the caller must retry with a new nonce.
 *
 * Thread safety: the pointops layer serializes access to OTBN with its own
 * session lock, so these functions may be called from multiple threads.
 */

/** @brief Signature schemes. */
enum ls_otbn_ecc_scheme {
	LS_OTBN_ECC_SCHEME_ECDSA = 0,
	LS_OTBN_ECC_SCHEME_SM2 = 1,
	LS_OTBN_ECC_SCHEME_ECSCHNORR = 2,
};

/** @brief Hash used by ECSchnorr (ignored by ECDSA and SM2). */
enum ls_otbn_ecc_hash {
	LS_OTBN_ECC_HASH_SHA256 = 0,
	LS_OTBN_ECC_HASH_SHA384 = 1,
};

/**
 * @brief Derive a public key Q = d * G (length-aware).
 *
 * @param curve Curve (P-256, P-384 or SM2).
 * @param d     Private key, big-endian, in [1, n-1], @p len bytes.
 * @param len   Field size in bytes (32 or 48); must match @p curve.
 * @param qx    Output Q.x, big-endian, @p len bytes.
 * @param qy    Output Q.y, big-endian, @p len bytes.
 *
 * @return 0 on success; -EINVAL for a bad argument, a length that does not
 *         match the curve, or an out-of-range scalar; -ENOTSUP for an
 *         unsupported curve; a negative errno propagated from the OTBN point
 *         operations otherwise.
 */
int ls_otbn_ecc_scheme_keygen_ex(enum ls_otbn_pointops_curve curve,
				 const uint8_t *d, size_t len,
				 uint8_t *qx, uint8_t *qy);

/**
 * @brief Produce a signature (r, s) (length-aware).
 *
 * ECDSA: r = x1 mod n, s = k^-1 * (e + r*d) mod n.
 * SM2:   r = (e + x1) mod n, s = (1 + d)^-1 * (k - r*d) mod n.
 * ECSchnorr: see the file comment; @p hash selects H.
 *
 * @param curve  Curve.
 * @param scheme Signature scheme.
 * @param hash   Hash for ECSchnorr; ignored otherwise.
 * @param d      Private key, big-endian, in [1, n-1], @p len bytes.
 * @param e      Message digest, big-endian, @p len bytes.
 * @param k      Nonce, big-endian, in [1, n-1], @p len bytes.
 * @param len    Field size in bytes (32 or 48); must match @p curve.
 * @param r      Output signature r, big-endian, @p len bytes.
 * @param s      Output signature s, big-endian, @p len bytes.
 *
 * @return 0 on success; -EAGAIN if the result is degenerate (r == 0, s == 0,
 *         or for SM2 r + k == n) and the caller must retry with a new nonce;
 *         -EINVAL for a bad argument, a length mismatch or an out-of-range
 *         scalar; -ENOTSUP for an unsupported curve/scheme or a hash width
 *         that does not match the curve; a negative errno from the OTBN point
 *         operations otherwise.
 */
int ls_otbn_ecc_scheme_sign_ex(enum ls_otbn_pointops_curve curve,
			       enum ls_otbn_ecc_scheme scheme,
			       enum ls_otbn_ecc_hash hash,
			       const uint8_t *d, const uint8_t *e,
			       const uint8_t *k, size_t len,
			       uint8_t *r, uint8_t *s);

/**
 * @brief Verify a signature (r, s) against a public key (length-aware).
 *
 * ECDSA: X = u1*G + u2*Q with u1 = e*s^-1, u2 = r*s^-1; valid iff
 *        X.x mod n == r.
 * SM2:   X = s*G + (r+s)*Q; valid iff (e + X.x) mod n == r.
 * ECSchnorr: see the file comment; @p hash selects H.
 *
 * @param curve  Curve.
 * @param scheme Signature scheme.
 * @param hash   Hash for ECSchnorr; ignored otherwise.
 * @param qx     Public key Q.x, big-endian, @p len bytes.
 * @param qy     Public key Q.y, big-endian, @p len bytes.
 * @param e      Message digest, big-endian, @p len bytes.
 * @param r      Signature r, big-endian, @p len bytes.
 * @param s      Signature s, big-endian, @p len bytes.
 * @param len    Field size in bytes (32 or 48); must match @p curve.
 * @param valid  Output: true if the signature is valid.
 *
 * @return 0 if the computation completed (@p valid tells whether the
 *         signature is good).  Off-curve public keys, out-of-range r/s and
 *         bad signatures are reported through @p valid, not as errors.
 *         -ENOTSUP for an unsupported curve/scheme or a hash width that does
 *         not match the curve; -EINVAL for a NULL argument, a length
 *         mismatch or a bad curve; a negative errno from the OTBN point
 *         operations otherwise.
 */
int ls_otbn_ecc_scheme_verify_ex(enum ls_otbn_pointops_curve curve,
				 enum ls_otbn_ecc_scheme scheme,
				 enum ls_otbn_ecc_hash hash,
				 const uint8_t *qx, const uint8_t *qy,
				 const uint8_t *e,
				 const uint8_t *r, const uint8_t *s,
				 size_t len, bool *valid);

/* ------------------------------------------------------------------------- */
/* Fixed 32-byte entry points (P-256 and SM2 only)                           */
/* ------------------------------------------------------------------------- */

/**
 * @brief Derive Q = d*G for a 32-byte curve (P-256 or SM2).
 *
 * Behaves like @ref ls_otbn_ecc_scheme_keygen_ex with len = 32.
 * -ENOTSUP for any other curve.
 */
int ls_otbn_ecc_scheme_keygen(enum ls_otbn_pointops_curve curve,
			      const uint8_t d[32],
			      uint8_t qx[32], uint8_t qy[32]);

/**
 * @brief Sign with a 32-byte curve (P-256 or SM2).
 *
 * Behaves like @ref ls_otbn_ecc_scheme_sign_ex with len = 32.  ECSchnorr uses
 * SHA-256, the only hash width TPM defines for a 32-byte curve.
 * -ENOTSUP for any other curve.
 */
int ls_otbn_ecc_scheme_sign(enum ls_otbn_pointops_curve curve,
			    enum ls_otbn_ecc_scheme scheme,
			    const uint8_t d[32], const uint8_t e[32],
			    const uint8_t k[32],
			    uint8_t r[32], uint8_t s[32]);

/**
 * @brief Verify with a 32-byte curve (P-256 or SM2).
 *
 * Behaves like @ref ls_otbn_ecc_scheme_verify_ex with len = 32.  ECSchnorr
 * uses SHA-256.  -ENOTSUP for any other curve.
 */
int ls_otbn_ecc_scheme_verify(enum ls_otbn_pointops_curve curve,
			      enum ls_otbn_ecc_scheme scheme,
			      const uint8_t qx[32], const uint8_t qy[32],
			      const uint8_t e[32],
			      const uint8_t r[32], const uint8_t s[32],
			      bool *valid);

#endif /* LS_OTBN_ECC_SCHEME_H_ */
