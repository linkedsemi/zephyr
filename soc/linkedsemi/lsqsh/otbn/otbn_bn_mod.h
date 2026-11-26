#ifndef LS_OTBN_BN_MOD_H_
#define LS_OTBN_BN_MOD_H_

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/*
 * Big-number helpers backing the software ECC scheme layer.
 *
 * Values are arrays of 32-bit limbs, least-significant limb first, which is
 * the layout OTBN DMEM uses.  The number of limbs is a runtime property so
 * the same code serves the 256-bit curves (P-256, SM2) and the 384-bit curve
 * (P-384).  Modular helpers take a modulus descriptor that also carries the
 * Montgomery constants so that multiplications run in Montgomery form:
 *
 *   limbs = number of 32-bit limbs of the modulus
 *   n0p   = -m^-1 mod 2^32
 *   rr    = R^2 mod m, R = 2^(32*limbs)
 *
 * Only odd moduli with 2^(32*limbs-1) < m < 2^(32*limbs) are supported.  That
 * covers the P-256/P-384 prime field moduli and group orders as well as the
 * SM2 prime field modulus and group order.
 */

#define LS_OTBN_BN_LIMBS_MAX 12
#define LS_OTBN_BN_BYTES_MAX 48

struct ls_otbn_modulus {
	uint32_t limbs;
	uint32_t m[LS_OTBN_BN_LIMBS_MAX];
	uint32_t n0p;                               /* -m^-1 mod 2^32 */
	uint32_t rr[LS_OTBN_BN_LIMBS_MAX];          /* R^2 mod m */
};

/* Byte-string conversions.  The destination limb array is overwritten. */
void ls_otbn_bn_from_le(uint32_t *r, const uint8_t *in, size_t limbs);
void ls_otbn_bn_from_be(uint32_t *r, const uint8_t *in, size_t limbs);
void ls_otbn_bn_to_le(uint8_t *out, const uint32_t *a, size_t limbs);
void ls_otbn_bn_to_be(uint8_t *out, const uint32_t *a, size_t limbs);

bool ls_otbn_bn_is_zero(const uint32_t *a, size_t limbs);
bool ls_otbn_bn_eq(const uint32_t *a, const uint32_t *b, size_t limbs);
int ls_otbn_bn_cmp(const uint32_t *a, const uint32_t *b, size_t limbs);

/* r = a + b mod m (a, b < m). */
void ls_otbn_bn_mod_add(uint32_t *r, const uint32_t *a, const uint32_t *b,
			const struct ls_otbn_modulus *mod);

/* r = a - b mod m (a, b < m). */
void ls_otbn_bn_mod_sub(uint32_t *r, const uint32_t *a, const uint32_t *b,
			const struct ls_otbn_modulus *mod);

/* r = a mod m for a < 2^32*limbs (at most one subtraction since the top bit
 * of the modulus is set). */
void ls_otbn_bn_mod_reduce(uint32_t *r, const uint32_t *a,
			   const struct ls_otbn_modulus *mod);

/* r = a * b mod m (a, b < m). */
void ls_otbn_bn_mod_mul(uint32_t *r, const uint32_t *a, const uint32_t *b,
			const struct ls_otbn_modulus *mod);

/* r = a^-1 mod m.  Requires a != 0 and gcd(a, m) == 1.  Currently dispatches
 * to the Fermat path: an A/B showed the limb-level constant-time binary GCD
 * is slower at 8 limbs and only ~21% faster at 12 limbs (see the .c file). */
void ls_otbn_bn_mod_inv(uint32_t *r, const uint32_t *a,
			const struct ls_otbn_modulus *mod);

/* Constant-time binary extended GCD (fixed 2*limbs*32 + 64 iterations,
 * mask-based case selection).  Kept for measurement and host cross-checks. */
void ls_otbn_bn_mod_inv_gcd(uint32_t *r, const uint32_t *a,
			    const struct ls_otbn_modulus *mod);

/* Fermat implementation with a fixed limbs*32-bit exponent; used by the
 * default path and as the host reference. */
void ls_otbn_bn_mod_inv_fermat(uint32_t *r, const uint32_t *a,
			       const struct ls_otbn_modulus *mod);

/* r = a * b * R^-1 mod m (raw Montgomery product, a, b < m). */
void ls_otbn_bn_mont_mul(uint32_t *r, const uint32_t *a, const uint32_t *b,
			 const struct ls_otbn_modulus *mod);

#endif /* LS_OTBN_BN_MOD_H_ */
