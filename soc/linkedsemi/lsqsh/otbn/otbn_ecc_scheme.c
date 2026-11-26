/*
 * ECDSA, SM2 and ECSchnorr signature schemes on top of the OTBN point
 * operations.
 *
 * The OTBN firmware supplies the elliptic-curve group operations; this file
 * keeps the group order arithmetic, the scheme formulas and the input
 * validation in software.  See otbn_ecc_scheme.h for the API contract.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "otbn_ecc_scheme.h"
#include "otbn_bn_mod.h"
#include "otbn_sha2.h"

/* ------------------------------------------------------------------------- */
/* Curve parameters                                                          */
/* ------------------------------------------------------------------------- */

/* P-256 prime field modulus p. */
static const struct ls_otbn_modulus p256_p_mod = {
	.limbs = 8,
	.m = {0xffffffffu, 0xffffffffu, 0xffffffffu, 0x00000000u,
	      0x00000000u, 0x00000000u, 0x00000001u, 0xffffffffu},
	.n0p = 0x00000001u,
	.rr = {0x00000003u, 0x00000000u, 0xffffffffu, 0xfffffffbu,
	       0xfffffffeu, 0xffffffffu, 0xfffffffdu, 0x00000004u},
};

/* P-256 group order n. */
static const struct ls_otbn_modulus p256_n_mod = {
	.limbs = 8,
	.m = {0xfc632551u, 0xf3b9cac2u, 0xa7179e84u, 0xbce6faadu,
	      0xffffffffu, 0xffffffffu, 0x00000000u, 0xffffffffu},
	.n0p = 0xee00bc4fu,
	.rr = {0xbe79eea2u, 0x83244c95u, 0x49bd6fa6u, 0x4699799cu,
	       0x2b6bec59u, 0x2845b239u, 0xf3d95620u, 0x66e12d94u},
};

/* P-384 prime field modulus p. */
static const struct ls_otbn_modulus p384_p_mod = {
	.limbs = 12,
	.m = {0xffffffffu, 0x00000000u, 0x00000000u, 0xffffffffu,
	      0xfffffffeu, 0xffffffffu, 0xffffffffu, 0xffffffffu,
	      0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu},
	.n0p = 0x00000001u,
	.rr = {0x00000001u, 0xfffffffeu, 0x00000000u, 0x00000002u,
	       0x00000000u, 0xfffffffeu, 0x00000000u, 0x00000002u,
	       0x00000001u, 0x00000000u, 0x00000000u, 0x00000000u},
};

/* P-384 group order n. */
static const struct ls_otbn_modulus p384_n_mod = {
	.limbs = 12,
	.m = {0xccc52973u, 0xecec196au, 0x48b0a77au, 0x581a0db2u,
	      0xf4372ddfu, 0xc7634d81u, 0xffffffffu, 0xffffffffu,
	      0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu},
	.n0p = 0xe88fdc45u,
	.rr = {0x19b409a9u, 0x2d319b24u, 0xdf1aa419u, 0xff3d81e5u,
	       0xfcb82947u, 0xbc3e483au, 0x4aab1cc5u, 0xd40d4917u,
	       0x28266895u, 0x3fb05b7au, 0x2b39bf21u, 0x0c84ee01u},
};

/* SM2 prime field modulus p. */
static const struct ls_otbn_modulus sm2_p_mod = {
	.limbs = 8,
	.m = {0xffffffffu, 0xffffffffu, 0x00000000u, 0xffffffffu,
	      0xffffffffu, 0xffffffffu, 0xffffffffu, 0xfffffffeu},
	.n0p = 0x00000001u,
	.rr = {0x00000003u, 0x00000002u, 0xffffffffu, 0x00000002u,
	       0x00000001u, 0x00000001u, 0x00000002u, 0x00000004u},
};

/* SM2 group order n. */
static const struct ls_otbn_modulus sm2_n_mod = {
	.limbs = 8,
	.m = {0x39d54123u, 0x53bbf409u, 0x21c6052bu, 0x7203df6bu,
	      0xffffffffu, 0xffffffffu, 0xffffffffu, 0xfffffffeu},
	.n0p = 0x72350975u,
	.rr = {0x7c114f20u, 0x901192afu, 0xde6fa2fau, 0x3464504au,
	       0x3affe0d4u, 0x620fc84cu, 0xa22b3d3bu, 0x1eb5e412u},
};

/* Curve equation constant b (a is -3 for all supported curves). */
static const uint32_t p256_b[LS_OTBN_BN_LIMBS_MAX] = {
	0x27d2604bu, 0x3bce3c3eu, 0xcc53b0f6u, 0x651d06b0u,
	0x769886bcu, 0xb3ebbd55u, 0xaa3a93e7u, 0x5ac635d8u,
};

static const uint32_t p384_b[LS_OTBN_BN_LIMBS_MAX] = {
	0xd3ec2aefu, 0x2a85c8edu, 0x8a2ed19du, 0xc656398du,
	0x5013875au, 0x0314088fu, 0xfe814112u, 0x181d9c6eu,
	0xe3f82d19u, 0x988e056bu, 0xe23ee7e4u, 0xb3312fa7u,
};

static const uint32_t sm2_b[LS_OTBN_BN_LIMBS_MAX] = {
	0x4d940e93u, 0xddbcbd41u, 0x15ab8f92u, 0xf39789f5u,
	0xcf6509a7u, 0x4d5a9e4bu, 0x9d9f5e34u, 0x28e9fa9eu,
};


/* Base points G (big-endian, field width). */
static const uint8_t p256_gx[LS_OTBN_BN_BYTES_MAX] = {
	0x6b,0x17,0xd1,0xf2,0xe1,0x2c,0x42,0x47,0xf8,0xbc,0xe6,0xe5,0x63,0xa4,0x40,0xf2,
	0x77,0x03,0x7d,0x81,0x2d,0xeb,0x33,0xa0,0xf4,0xa1,0x39,0x45,0xd8,0x98,0xc2,0x96};
static const uint8_t p256_gy[LS_OTBN_BN_BYTES_MAX] = {
	0x4f,0xe3,0x42,0xe2,0xfe,0x1a,0x7f,0x9b,0x8e,0xe7,0xeb,0x4a,0x7c,0x0f,0x9e,0x16,
	0x2b,0xce,0x33,0x57,0x6b,0x31,0x5e,0xce,0xcb,0xb6,0x40,0x68,0x37,0xbf,0x51,0xf5};
static const uint8_t p384_gx[LS_OTBN_BN_BYTES_MAX] = {
	0xaa,0x87,0xca,0x22,0xbe,0x8b,0x05,0x37,0x8e,0xb1,0xc7,0x1e,0xf3,0x20,0xad,0x74,
	0x6e,0x1d,0x3b,0x62,0x8b,0xa7,0x9b,0x98,0x59,0xf7,0x41,0xe0,0x82,0x54,0x2a,0x38,
	0x55,0x02,0xf2,0x5d,0xbf,0x55,0x29,0x6c,0x3a,0x54,0x5e,0x38,0x72,0x76,0x0a,0xb7};
static const uint8_t p384_gy[LS_OTBN_BN_BYTES_MAX] = {
	0x36,0x17,0xde,0x4a,0x96,0x26,0x2c,0x6f,0x5d,0x9e,0x98,0xbf,0x92,0x92,0xdc,0x29,
	0xf8,0xf4,0x1d,0xbd,0x28,0x9a,0x14,0x7c,0xe9,0xda,0x31,0x13,0xb5,0xf0,0xb8,0xc0,
	0x0a,0x60,0xb1,0xce,0x1d,0x7e,0x81,0x9d,0x7a,0x43,0x1d,0x7c,0x90,0xea,0x0e,0x5f};
static const uint8_t sm2_gx[LS_OTBN_BN_BYTES_MAX] = {
	0x32,0xc4,0xae,0x2c,0x1f,0x19,0x81,0x19,0x5f,0x99,0x04,0x46,0x6a,0x39,0xc9,0x94,
	0x8f,0xe3,0x0b,0xbf,0xf2,0x66,0x0b,0xe1,0x71,0x5a,0x45,0x89,0x33,0x4c,0x74,0xc7};
static const uint8_t sm2_gy[LS_OTBN_BN_BYTES_MAX] = {
	0xbc,0x37,0x36,0xa2,0xf4,0xf6,0x77,0x9c,0x59,0xbd,0xce,0xe3,0x6b,0x69,0x21,0x53,
	0xd0,0xa9,0x87,0x7c,0xc6,0x2a,0x47,0x40,0x02,0xdf,0x32,0xe5,0x21,0x39,0xf0,0xa0};

struct scheme_curve {
	enum ls_otbn_pointops_curve id;
	size_t size;
	size_t limbs;
	const struct ls_otbn_modulus *p;
	const struct ls_otbn_modulus *n;
	const uint32_t *b;
	const uint8_t *gx;
	const uint8_t *gy;
};

static const struct scheme_curve scheme_curves[] = {
	{LS_OTBN_POINTOPS_CURVE_P256, 32, 8, &p256_p_mod, &p256_n_mod, p256_b,
	 p256_gx, p256_gy},
	{LS_OTBN_POINTOPS_CURVE_P384, 48, 12, &p384_p_mod, &p384_n_mod, p384_b,
	 p384_gx, p384_gy},
	{LS_OTBN_POINTOPS_CURVE_SM2, 32, 8, &sm2_p_mod, &sm2_n_mod, sm2_b,
	 sm2_gx, sm2_gy},
};

static const struct scheme_curve *scheme_get_curve(
	enum ls_otbn_pointops_curve curve)
{
	for (size_t i = 0; i < sizeof(scheme_curves) / sizeof(scheme_curves[0]);
	     i++) {
		if (scheme_curves[i].id == curve &&
		    scheme_curves[i].limbs <= LS_OTBN_BN_LIMBS_MAX) {
			return &scheme_curves[i];
		}
	}
	return NULL;
}

/* ------------------------------------------------------------------------- */
/* Helpers                                                                   */
/* ------------------------------------------------------------------------- */

static bool scheme_valid(enum ls_otbn_ecc_scheme scheme)
{
	return scheme == LS_OTBN_ECC_SCHEME_ECDSA ||
	       scheme == LS_OTBN_ECC_SCHEME_SM2 ||
	       scheme == LS_OTBN_ECC_SCHEME_ECSCHNORR;
}

/* 1 <= a < n. */
static bool scalar_in_range(const uint32_t *a,
			    const struct ls_otbn_modulus *n)
{
	return !ls_otbn_bn_is_zero(a, n->limbs) &&
	       ls_otbn_bn_cmp(a, n->m, n->limbs) < 0;
}

/* Infinities are represented as the all-zero affine point (0, 0). */
static bool point_is_infinity(const uint8_t *x, const uint8_t *y, size_t size)
{
	uint8_t acc = 0;

	for (size_t i = 0; i < size; i++) {
		acc |= x[i] | y[i];
	}
	return acc == 0;
}

/* x < p, y < p and y^2 == x^3 - 3x + b (mod p).  x, y are little-endian. */
static bool point_on_curve(const struct scheme_curve *c,
			   const uint8_t *x_le, const uint8_t *y_le)
{
	const struct ls_otbn_modulus *p = c->p;
	uint32_t x[LS_OTBN_BN_LIMBS_MAX];
	uint32_t y[LS_OTBN_BN_LIMBS_MAX];
	uint32_t y2[LS_OTBN_BN_LIMBS_MAX];
	uint32_t x2[LS_OTBN_BN_LIMBS_MAX];
	uint32_t x3[LS_OTBN_BN_LIMBS_MAX];
	uint32_t t[LS_OTBN_BN_LIMBS_MAX];
	size_t limbs = c->limbs;

	ls_otbn_bn_from_le(x, x_le, limbs);
	ls_otbn_bn_from_le(y, y_le, limbs);

	if (ls_otbn_bn_cmp(x, p->m, limbs) >= 0 ||
	    ls_otbn_bn_cmp(y, p->m, limbs) >= 0) {
		return false;
	}
	if (ls_otbn_bn_is_zero(x, limbs) && ls_otbn_bn_is_zero(y, limbs)) {
		return false;
	}

	ls_otbn_bn_mod_mul(y2, y, y, p);
	ls_otbn_bn_mod_mul(x2, x, x, p);
	ls_otbn_bn_mod_mul(x3, x2, x, p);

	/* t = 3*x mod p */
	ls_otbn_bn_mod_add(t, x, x, p);
	ls_otbn_bn_mod_add(t, t, x, p);

	/* t = x^3 - 3x + b mod p */
	ls_otbn_bn_mod_sub(t, x3, t, p);
	ls_otbn_bn_mod_add(t, t, c->b, p);

	return ls_otbn_bn_eq(y2, t, limbs);
}

static int base_mult_le(const struct scheme_curve *c,
			const uint32_t *scalar,
			uint8_t *rx, uint8_t *ry)
{
	uint8_t scalar_le[LS_OTBN_BN_BYTES_MAX];

	ls_otbn_bn_to_le(scalar_le, scalar, c->limbs);
	return ls_otbn_pointops_base_mult(c->id, scalar_le, rx, ry);
}

/* R = u1*G + u2*Q through the OTBN mode-3 kernel (public scalars). */
static int double_scalar_le(const struct scheme_curve *c,
			    const uint32_t *u1, const uint32_t *u2,
			    const uint8_t *qx_le, const uint8_t *qy_le,
			    uint8_t *rx_le, uint8_t *ry_le)
{
	uint8_t a[LS_OTBN_BN_BYTES_MAX] = {0};
	uint8_t b[LS_OTBN_BN_BYTES_MAX] = {0};
	uint8_t gx[LS_OTBN_BN_BYTES_MAX] = {0};
	uint8_t gy[LS_OTBN_BN_BYTES_MAX] = {0};

	ls_otbn_bn_to_le(a, u1, c->limbs);
	ls_otbn_bn_to_le(b, u2, c->limbs);
	for (size_t i = 0; i < c->size; i++) {
		gx[i] = c->gx[c->size - 1 - i];
		gy[i] = c->gy[c->size - 1 - i];
	}
	return ls_otbn_pointops_double_scalar(c->id, a, b, gx, gy,
					      qx_le, qy_le, rx_le, ry_le);
}

/* TPM pairs the hash width with the curve width. */
static bool hash_matches_curve(const struct scheme_curve *c,
			       enum ls_otbn_ecc_hash hash)
{
	return (hash == LS_OTBN_ECC_HASH_SHA256 &&
		c->size == LS_OTBN_SHA256_BYTES) ||
	       (hash == LS_OTBN_ECC_HASH_SHA384 &&
		c->size == LS_OTBN_SHA384_BYTES);
}

/*
 * ECSchnorr message hash: r = H(x(R) || e) mod n, with x(R) encoded
 * big-endian in the curve field width and H selected by @p hash.
 */
static int schnorr_hash(const struct scheme_curve *c,
			enum ls_otbn_ecc_hash hash,
			const uint8_t *x_le, const uint8_t *e,
			uint32_t *out)
{
	uint8_t buf[2 * LS_OTBN_BN_BYTES_MAX];
	uint8_t dig[LS_OTBN_BN_BYTES_MAX];
	size_t size = c->size;

	if (!hash_matches_curve(c, hash)) {
		return -ENOTSUP;
	}

	for (size_t i = 0; i < size; i++) {
		buf[i] = x_le[size - 1 - i];
	}
	memcpy(buf + size, e, size);

	if (hash == LS_OTBN_ECC_HASH_SHA256) {
		ls_otbn_sha256(buf, 2 * size, dig);
	} else {
		ls_otbn_sha384(buf, 2 * size, dig);
	}

	ls_otbn_bn_from_be(out, dig, c->limbs);
	ls_otbn_bn_mod_reduce(out, out, c->n);
	return 0;
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */

int ls_otbn_ecc_scheme_keygen_ex(enum ls_otbn_pointops_curve curve,
				 const uint8_t *d, size_t len,
				 uint8_t *qx, uint8_t *qy)
{
	const struct scheme_curve *c = scheme_get_curve(curve);
	uint32_t dl[LS_OTBN_BN_LIMBS_MAX];
	uint8_t qx_le[LS_OTBN_BN_BYTES_MAX];
	uint8_t qy_le[LS_OTBN_BN_BYTES_MAX];
	int err;

	if (c == NULL) {
		return -ENOTSUP;
	}
	if (d == NULL || qx == NULL || qy == NULL) {
		return -EINVAL;
	}
	if (len != c->size) {
		return -EINVAL;
	}

	ls_otbn_bn_from_be(dl, d, c->limbs);
	if (!scalar_in_range(dl, c->n)) {
		return -EINVAL;
	}

	err = base_mult_le(c, dl, qx_le, qy_le);
	if (err != 0) {
		return err;
	}
	if (point_is_infinity(qx_le, qy_le, c->size)) {
		return -EIO;
	}

	for (size_t i = 0; i < c->size; i++) {
		qx[i] = qx_le[c->size - 1 - i];
		qy[i] = qy_le[c->size - 1 - i];
	}
	return 0;
}

int ls_otbn_ecc_scheme_sign_ex(enum ls_otbn_pointops_curve curve,
			       enum ls_otbn_ecc_scheme scheme,
			       enum ls_otbn_ecc_hash hash,
			       const uint8_t *d, const uint8_t *e,
			       const uint8_t *k, size_t len,
			       uint8_t *r, uint8_t *s)
{
	const struct scheme_curve *c = scheme_get_curve(curve);
	uint32_t dl[LS_OTBN_BN_LIMBS_MAX];
	uint32_t kl[LS_OTBN_BN_LIMBS_MAX];
	uint32_t el[LS_OTBN_BN_LIMBS_MAX];
	uint32_t x1[LS_OTBN_BN_LIMBS_MAX];
	uint32_t rl[LS_OTBN_BN_LIMBS_MAX];
	uint32_t sl[LS_OTBN_BN_LIMBS_MAX];
	uint32_t t1[LS_OTBN_BN_LIMBS_MAX];
	uint32_t t2[LS_OTBN_BN_LIMBS_MAX];
	uint32_t one[LS_OTBN_BN_LIMBS_MAX] = {1};
	uint8_t rx_le[LS_OTBN_BN_BYTES_MAX];
	uint8_t ry_le[LS_OTBN_BN_BYTES_MAX];
	int err;

	if (c == NULL) {
		return -ENOTSUP;
	}
	if (!scheme_valid(scheme)) {
		return -ENOTSUP;
	}
	if (d == NULL || e == NULL || k == NULL || r == NULL || s == NULL) {
		return -EINVAL;
	}
	if (len != c->size) {
		return -EINVAL;
	}
	if (scheme == LS_OTBN_ECC_SCHEME_ECSCHNORR &&
	    !hash_matches_curve(c, hash)) {
		return -ENOTSUP;
	}

	ls_otbn_bn_from_be(dl, d, c->limbs);
	ls_otbn_bn_from_be(kl, k, c->limbs);
	ls_otbn_bn_from_be(el, e, c->limbs);
	if (!scalar_in_range(dl, c->n) || !scalar_in_range(kl, c->n)) {
		return -EINVAL;
	}
	ls_otbn_bn_mod_reduce(el, el, c->n);

	/* R = k*G */
	err = base_mult_le(c, kl, rx_le, ry_le);
	if (err != 0) {
		return err;
	}
	if (point_is_infinity(rx_le, ry_le, c->size)) {
		return -EIO;
	}

	ls_otbn_bn_from_le(x1, rx_le, c->limbs);
	ls_otbn_bn_mod_reduce(x1, x1, c->n);

	if (scheme == LS_OTBN_ECC_SCHEME_ECDSA) {
		memcpy(rl, x1, c->limbs * sizeof(uint32_t));
		if (ls_otbn_bn_is_zero(rl, c->limbs)) {
			return -EAGAIN;
		}

		/* s = k^-1 * (e + r*d) mod n */
		ls_otbn_bn_mod_mul(t1, rl, dl, c->n);
		ls_otbn_bn_mod_add(t1, el, t1, c->n);
		ls_otbn_bn_mod_inv(t2, kl, c->n);
		ls_otbn_bn_mod_mul(sl, t2, t1, c->n);
	} else if (scheme == LS_OTBN_ECC_SCHEME_SM2) {
		/* r = (e + x1) mod n */
		ls_otbn_bn_mod_add(rl, el, x1, c->n);
		if (ls_otbn_bn_is_zero(rl, c->limbs)) {
			return -EAGAIN;
		}
		/* The SM2 standard also rejects r + k == n. */
		ls_otbn_bn_mod_add(t1, rl, kl, c->n);
		if (ls_otbn_bn_is_zero(t1, c->limbs)) {
			return -EAGAIN;
		}

		/* s = (1 + d)^-1 * (k - r*d) mod n.  d == n-1 makes the
		 * inverse operand zero; no nonce can produce a signature. */
		ls_otbn_bn_mod_mul(t1, rl, dl, c->n);
		ls_otbn_bn_mod_sub(t1, kl, t1, c->n);
		ls_otbn_bn_mod_add(t2, one, dl, c->n);
		if (ls_otbn_bn_is_zero(t2, c->limbs)) {
			return -EINVAL;
		}
		ls_otbn_bn_mod_inv(t2, t2, c->n);
		ls_otbn_bn_mod_mul(sl, t2, t1, c->n);
	} else {
		/* ECSchnorr: r = H(x(kG) || e) mod n, s = k + r*d mod n. */
		err = schnorr_hash(c, hash, rx_le, e, rl);
		if (err != 0) {
			return err;
		}
		if (ls_otbn_bn_is_zero(rl, c->limbs)) {
			return -EAGAIN;
		}

		ls_otbn_bn_mod_mul(t1, rl, dl, c->n);
		ls_otbn_bn_mod_add(sl, kl, t1, c->n);
	}

	if (ls_otbn_bn_is_zero(sl, c->limbs)) {
		return -EAGAIN;
	}

	ls_otbn_bn_to_be(r, rl, c->limbs);
	ls_otbn_bn_to_be(s, sl, c->limbs);
	return 0;
}

int ls_otbn_ecc_scheme_verify_ex(enum ls_otbn_pointops_curve curve,
				 enum ls_otbn_ecc_scheme scheme,
				 enum ls_otbn_ecc_hash hash,
				 const uint8_t *qx, const uint8_t *qy,
				 const uint8_t *e,
				 const uint8_t *r, const uint8_t *s,
				 size_t len, bool *valid)
{
	const struct scheme_curve *c = scheme_get_curve(curve);
	uint32_t rl[LS_OTBN_BN_LIMBS_MAX];
	uint32_t sl[LS_OTBN_BN_LIMBS_MAX];
	uint32_t el[LS_OTBN_BN_LIMBS_MAX];
	uint32_t u1[LS_OTBN_BN_LIMBS_MAX];
	uint32_t u2[LS_OTBN_BN_LIMBS_MAX];
	uint32_t t1[LS_OTBN_BN_LIMBS_MAX];
	uint32_t xl[LS_OTBN_BN_LIMBS_MAX];
	uint32_t zero[LS_OTBN_BN_LIMBS_MAX] = {0};
	uint8_t qx_le[LS_OTBN_BN_BYTES_MAX];
	uint8_t qy_le[LS_OTBN_BN_BYTES_MAX];
	uint8_t xx[LS_OTBN_BN_BYTES_MAX], xy[LS_OTBN_BN_BYTES_MAX];
	int err;

	if (valid == NULL) {
		return -EINVAL;
	}
	/* Never leave a caller-provided "true" behind on an early return. */
	*valid = false;
	if (c == NULL) {
		return -ENOTSUP;
	}
	if (!scheme_valid(scheme)) {
		return -ENOTSUP;
	}
	if (qx == NULL || qy == NULL || e == NULL || r == NULL || s == NULL) {
		return -EINVAL;
	}
	if (len != c->size) {
		return -EINVAL;
	}
	if (scheme == LS_OTBN_ECC_SCHEME_ECSCHNORR &&
	    !hash_matches_curve(c, hash)) {
		return -ENOTSUP;
	}

	for (size_t i = 0; i < c->size; i++) {
		qx_le[i] = qx[c->size - 1 - i];
		qy_le[i] = qy[c->size - 1 - i];
	}

	ls_otbn_bn_from_be(rl, r, c->limbs);
	ls_otbn_bn_from_be(sl, s, c->limbs);
	ls_otbn_bn_from_be(el, e, c->limbs);
	if (!scalar_in_range(rl, c->n) || !scalar_in_range(sl, c->n)) {
		return 0;
	}
	ls_otbn_bn_mod_reduce(el, el, c->n);

	if (!point_on_curve(c, qx_le, qy_le)) {
		return 0;
	}

	if (scheme == LS_OTBN_ECC_SCHEME_ECSCHNORR) {
		/* R' = s*G - r*Q = s*G + (n - r)*Q. */
		ls_otbn_bn_mod_sub(u2, zero, rl, c->n);
		err = double_scalar_le(c, sl, u2, qx_le, qy_le, xx, xy);
		if (err != 0) {
			return err;
		}
		if (point_is_infinity(xx, xy, c->size)) {
			return 0;
		}
		err = schnorr_hash(c, hash, xx, e, xl);
		if (err != 0) {
			return err;
		}
		*valid = ls_otbn_bn_eq(xl, rl, c->limbs);
		return 0;
	}

	if (scheme == LS_OTBN_ECC_SCHEME_ECDSA) {
		/* u1 = e*s^-1, u2 = r*s^-1 mod n */
		ls_otbn_bn_mod_inv(t1, sl, c->n);
		ls_otbn_bn_mod_mul(u1, el, t1, c->n);
		ls_otbn_bn_mod_mul(u2, rl, t1, c->n);
	} else {
		/* X = s*G + (r+s)*Q; GB/T 32918.2 rejects r+s == 0. */
		memcpy(u1, sl, c->limbs * sizeof(uint32_t));
		ls_otbn_bn_mod_add(u2, rl, sl, c->n);
		if (ls_otbn_bn_is_zero(u2, c->limbs)) {
			return 0;
		}
	}

	err = double_scalar_le(c, u1, u2, qx_le, qy_le, xx, xy);
	if (err != 0) {
		return err;
	}
	if (point_is_infinity(xx, xy, c->size)) {
		return 0;
	}

	ls_otbn_bn_from_le(xl, xx, c->limbs);
	ls_otbn_bn_mod_reduce(xl, xl, c->n);
	if (scheme == LS_OTBN_ECC_SCHEME_ECDSA) {
		*valid = ls_otbn_bn_eq(xl, rl, c->limbs);
	} else {
		ls_otbn_bn_mod_add(xl, el, xl, c->n);
		*valid = ls_otbn_bn_eq(xl, rl, c->limbs);
	}
	return 0;
}

/* ------------------------------------------------------------------------- */
/* Fixed 32-byte entry points                                                */
/* ------------------------------------------------------------------------- */

int ls_otbn_ecc_scheme_keygen(enum ls_otbn_pointops_curve curve,
			      const uint8_t d[32],
			      uint8_t qx[32], uint8_t qy[32])
{
	const struct scheme_curve *c = scheme_get_curve(curve);

	if (c == NULL || c->size != 32) {
		return -ENOTSUP;
	}
	return ls_otbn_ecc_scheme_keygen_ex(curve, d, 32, qx, qy);
}

int ls_otbn_ecc_scheme_sign(enum ls_otbn_pointops_curve curve,
			    enum ls_otbn_ecc_scheme scheme,
			    const uint8_t d[32], const uint8_t e[32],
			    const uint8_t k[32],
			    uint8_t r[32], uint8_t s[32])
{
	const struct scheme_curve *c = scheme_get_curve(curve);

	if (c == NULL || c->size != 32) {
		return -ENOTSUP;
	}
	return ls_otbn_ecc_scheme_sign_ex(curve, scheme,
					  LS_OTBN_ECC_HASH_SHA256,
					  d, e, k, 32, r, s);
}

int ls_otbn_ecc_scheme_verify(enum ls_otbn_pointops_curve curve,
			      enum ls_otbn_ecc_scheme scheme,
			      const uint8_t qx[32], const uint8_t qy[32],
			      const uint8_t e[32],
			      const uint8_t r[32], const uint8_t s[32],
			      bool *valid)
{
	const struct scheme_curve *c = scheme_get_curve(curve);

	if (c == NULL || c->size != 32) {
		return -ENOTSUP;
	}
	return ls_otbn_ecc_scheme_verify_ex(curve, scheme,
					    LS_OTBN_ECC_HASH_SHA256,
					    qx, qy, e, r, s, 32, valid);
}
