/*
 * Modular arithmetic for the software ECC scheme layer.
 *
 * Values are arrays of 32-bit limbs, least-significant limb first.  The limb
 * count comes from the modulus descriptor (8 for P-256/SM2, 12 for P-384).
 * The kernel uses CIOS-style Montgomery multiplication; every loop runs a
 * fixed number of iterations dictated by the modulus, so the arithmetic does
 * not branch on secret data.
 */

#include "otbn_bn_mod.h"
#include "otbn_safegcd.h"

#include <string.h>

static uint32_t bn_add_raw(uint32_t *r, const uint32_t *a, const uint32_t *b,
			   size_t limbs)
{
	uint32_t carry = 0;

	for (size_t i = 0; i < limbs; i++) {
		uint64_t t = (uint64_t)a[i] + b[i] + carry;

		r[i] = (uint32_t)t;
		carry = (uint32_t)(t >> 32);
	}
	return carry;
}

/* Returns the final borrow (1 when a < b). */
static uint32_t bn_sub_raw(uint32_t *r, const uint32_t *a, const uint32_t *b,
			   size_t limbs)
{
	uint32_t borrow = 0;

	for (size_t i = 0; i < limbs; i++) {
		uint64_t t = (uint64_t)a[i] - b[i] - borrow;

		r[i] = (uint32_t)t;
		borrow = (uint32_t)(t >> 63) & 1u;
	}
	return borrow;
}

void ls_otbn_bn_from_le(uint32_t *r, const uint8_t *in, size_t limbs)
{
	for (size_t i = 0; i < limbs; i++) {
		r[i] = (uint32_t)in[4 * i] |
		       ((uint32_t)in[4 * i + 1] << 8) |
		       ((uint32_t)in[4 * i + 2] << 16) |
		       ((uint32_t)in[4 * i + 3] << 24);
	}
}

void ls_otbn_bn_from_be(uint32_t *r, const uint8_t *in, size_t limbs)
{
	for (size_t i = 0; i < limbs; i++) {
		const uint8_t *p = &in[4 * limbs - 4 * (i + 1)];

		r[i] = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
		       ((uint32_t)p[2] << 8) | (uint32_t)p[3];
	}
}

void ls_otbn_bn_to_le(uint8_t *out, const uint32_t *a, size_t limbs)
{
	for (size_t i = 0; i < limbs; i++) {
		out[4 * i] = (uint8_t)a[i];
		out[4 * i + 1] = (uint8_t)(a[i] >> 8);
		out[4 * i + 2] = (uint8_t)(a[i] >> 16);
		out[4 * i + 3] = (uint8_t)(a[i] >> 24);
	}
}

void ls_otbn_bn_to_be(uint8_t *out, const uint32_t *a, size_t limbs)
{
	for (size_t i = 0; i < limbs; i++) {
		uint8_t *p = &out[4 * limbs - 4 * (i + 1)];

		p[0] = (uint8_t)(a[i] >> 24);
		p[1] = (uint8_t)(a[i] >> 16);
		p[2] = (uint8_t)(a[i] >> 8);
		p[3] = (uint8_t)a[i];
	}
}

bool ls_otbn_bn_is_zero(const uint32_t *a, size_t limbs)
{
	uint32_t acc = 0;

	for (size_t i = 0; i < limbs; i++) {
		acc |= a[i];
	}
	return acc == 0;
}

bool ls_otbn_bn_eq(const uint32_t *a, const uint32_t *b, size_t limbs)
{
	return ls_otbn_bn_cmp(a, b, limbs) == 0;
}

int ls_otbn_bn_cmp(const uint32_t *a, const uint32_t *b, size_t limbs)
{
	uint32_t lt = 0;
	uint32_t gt = 0;

	for (size_t i = limbs; i > 0; i--) {
		uint32_t x = a[i - 1];
		uint32_t y = b[i - 1];
		uint32_t first = (lt | gt) ^ 1u;

		lt |= first & (uint32_t)(x < y);
		gt |= first & (uint32_t)(x > y);
	}
	return gt != 0 ? 1 : (lt != 0 ? -1 : 0);
}

void ls_otbn_bn_mod_add(uint32_t *r, const uint32_t *a, const uint32_t *b,
			const struct ls_otbn_modulus *mod)
{
	uint32_t sum[LS_OTBN_BN_LIMBS_MAX];
	uint32_t dif[LS_OTBN_BN_LIMBS_MAX];
	size_t limbs = mod->limbs;
	uint32_t carry = bn_add_raw(sum, a, b, limbs);
	uint32_t borrow = bn_sub_raw(dif, sum, mod->m, limbs);
	/* Keep sum - m when the true sum reach m, otherwise sum. */
	uint32_t take = carry | (borrow ^ 1u);
	uint32_t mask = 0u - take;

	for (size_t i = 0; i < limbs; i++) {
		r[i] = (dif[i] & mask) | (sum[i] & ~mask);
	}
}

void ls_otbn_bn_mod_sub(uint32_t *r, const uint32_t *a, const uint32_t *b,
			const struct ls_otbn_modulus *mod)
{
	uint32_t dif[LS_OTBN_BN_LIMBS_MAX];
	uint32_t add[LS_OTBN_BN_LIMBS_MAX];
	size_t limbs = mod->limbs;
	uint32_t borrow = bn_sub_raw(dif, a, b, limbs);
	uint32_t mask = 0u - borrow;

	(void)bn_add_raw(add, dif, mod->m, limbs);
	for (size_t i = 0; i < limbs; i++) {
		r[i] = (add[i] & mask) | (dif[i] & ~mask);
	}
}

void ls_otbn_bn_mod_reduce(uint32_t *r, const uint32_t *a,
			   const struct ls_otbn_modulus *mod)
{
	uint32_t dif[LS_OTBN_BN_LIMBS_MAX];
	size_t limbs = mod->limbs;
	uint32_t borrow = bn_sub_raw(dif, a, mod->m, limbs);
	uint32_t mask = 0u - (borrow ^ 1u);

	for (size_t i = 0; i < limbs; i++) {
		r[i] = (dif[i] & mask) | (a[i] & ~mask);
	}
}

void ls_otbn_bn_mont_mul(uint32_t *r, const uint32_t *a, const uint32_t *b,
			 const struct ls_otbn_modulus *mod)
{
	/* 2*limbs words: the product plus carry headroom for the reduction. */
	uint32_t t[2 * LS_OTBN_BN_LIMBS_MAX + 2];
	size_t limbs = mod->limbs;

	memset(t, 0, sizeof(t));

	/* t = a * b */
	for (size_t i = 0; i < limbs; i++) {
		uint64_t carry = 0;

		for (size_t j = 0; j < limbs; j++) {
			uint64_t s = (uint64_t)a[i] * b[j] +
				     t[i + j] + carry;

			t[i + j] = (uint32_t)s;
			carry = s >> 32;
		}
		t[i + limbs] = (uint32_t)carry;
	}

	/* Montgomery reduction: for each limb, add u*m shifted by that limb. */
	for (size_t i = 0; i < limbs; i++) {
		uint32_t u = t[i] * mod->n0p;
		uint64_t carry = 0;

		for (size_t j = 0; j < limbs; j++) {
			uint64_t s = (uint64_t)u * mod->m[j] +
				     t[i + j] + carry;

			t[i + j] = (uint32_t)s;
			carry = s >> 32;
		}

		/*
		 * Propagate the carry to a fixed upper word.  The intermediate
		 * value is bounded by 2*m*R, so the carry cannot leave
		 * t[2*limbs]; iterating to that index keeps the loop count
		 * independent of the operand values.
		 */
		for (size_t k = i + limbs; k <= 2 * limbs; k++) {
			uint64_t s = (uint64_t)t[k] + carry;

			t[k] = (uint32_t)s;
			carry = s >> 32;
		}
	}

	/* The result is t[limbs..2*limbs] with t[2*limbs] in {0, 1}. */
	uint32_t dif[LS_OTBN_BN_LIMBS_MAX];
	uint32_t borrow = bn_sub_raw(dif, &t[limbs], mod->m, limbs);
	uint32_t take = t[2 * limbs] | (borrow ^ 1u);
	uint32_t mask = 0u - take;

	for (size_t i = 0; i < limbs; i++) {
		uint32_t low = t[limbs + i];

		r[i] = (dif[i] & mask) | (low & ~mask);
	}
}

void ls_otbn_bn_mod_mul(uint32_t *r, const uint32_t *a, const uint32_t *b,
			const struct ls_otbn_modulus *mod)
{
	uint32_t am[LS_OTBN_BN_LIMBS_MAX];
	uint32_t bm[LS_OTBN_BN_LIMBS_MAX];
	uint32_t t[LS_OTBN_BN_LIMBS_MAX];
	uint32_t one[LS_OTBN_BN_LIMBS_MAX] = {1};

	/* a*b = from_mont(mont_mul(to_mont(a), to_mont(b))) */
	ls_otbn_bn_mont_mul(am, a, mod->rr, mod);
	ls_otbn_bn_mont_mul(bm, b, mod->rr, mod);
	ls_otbn_bn_mont_mul(t, am, bm, mod);
	ls_otbn_bn_mont_mul(r, t, one, mod);
}

/* ------------------------------------------------------------------------- */
/* Constant-time binary extended GCD (modular inverse)                       */
/* ------------------------------------------------------------------------- */

/* r = a >> 1. */
static void bn_shr1(uint32_t *r, const uint32_t *a, size_t limbs)
{
	for (size_t i = 0; i < limbs; i++) {
		uint32_t hi = (i + 1 < limbs) ? a[i + 1] : 0u;

		r[i] = (a[i] >> 1) | (hi << 31);
	}
}

/* 0xffffffff when a >= b, 0 otherwise; no data-dependent branch. */
static uint32_t bn_ge_mask(const uint32_t *a, const uint32_t *b, size_t limbs)
{
	uint32_t lt = 0;
	uint32_t gt = 0;

	for (size_t i = limbs; i > 0; i--) {
		uint32_t x = a[i - 1];
		uint32_t y = b[i - 1];
		uint32_t first = (~(lt | gt)) & 1u;

		lt |= first & (uint32_t)(x < y);
		gt |= first & (uint32_t)(x > y);
	}
	return ~(0u - lt);
}

/* 0xffffffff when a == 1, 0 otherwise. */
static uint32_t bn_is_one_mask(const uint32_t *a, size_t limbs)
{
	uint32_t acc = a[0] ^ 1u;

	for (size_t i = 1; i < limbs; i++) {
		acc |= a[i];
	}
	/* nz = 1 when acc != 0, then invert to get the equality predicate. */
	return 0u - (((acc | (0u - acc)) >> 31) ^ 1u);
}

/* r = mask ? b : a, limb by limb.  r may alias a. */
static void bn_select(uint32_t *r, const uint32_t *a, const uint32_t *b,
		      size_t limbs, uint32_t mask)
{
	for (size_t i = 0; i < limbs; i++) {
		r[i] = (a[i] & ~mask) | (b[i] & mask);
	}
}

/* r = a / 2 mod m.  If a is odd, first add m (a < m, so a + m < 2m) and
 * shift the extra carry back in, which is (a + m) / 2 < m. */
static void bn_half_mod(uint32_t *r, const uint32_t *a,
			const struct ls_otbn_modulus *mod)
{
	uint32_t tmp[LS_OTBN_BN_LIMBS_MAX];
	size_t limbs = mod->limbs;
	uint32_t mask = 0u - (a[0] & 1u);
	uint32_t carry = 0;

	for (size_t i = 0; i < limbs; i++) {
		uint64_t s = (uint64_t)a[i] + (mod->m[i] & mask) + carry;

		tmp[i] = (uint32_t)s;
		carry = (uint32_t)(s >> 32);
	}
	for (size_t i = 0; i < limbs; i++) {
		uint32_t hi = (i + 1 < limbs) ? tmp[i + 1] : carry;

		r[i] = (tmp[i] >> 1) | (hi << 31);
	}
}

void ls_otbn_bn_mod_inv_gcd(uint32_t *r, const uint32_t *a,
			    const struct ls_otbn_modulus *mod)
{
	uint32_t u[LS_OTBN_BN_LIMBS_MAX];
	uint32_t v[LS_OTBN_BN_LIMBS_MAX];
	uint32_t x1[LS_OTBN_BN_LIMBS_MAX];
	uint32_t x2[LS_OTBN_BN_LIMBS_MAX];
	uint32_t us[LS_OTBN_BN_LIMBS_MAX];
	uint32_t vs[LS_OTBN_BN_LIMBS_MAX];
	uint32_t duv[LS_OTBN_BN_LIMBS_MAX];
	uint32_t dvu[LS_OTBN_BN_LIMBS_MAX];
	uint32_t t1[LS_OTBN_BN_LIMBS_MAX];
	uint32_t t2[LS_OTBN_BN_LIMBS_MAX];
	size_t limbs = mod->limbs;
	size_t iters = 2 * limbs * 32 + 64;

	/*
	 * Invariant: u == x1*a (mod m), v == x2*a (mod m), with u, v as
	 * integers.  Each iteration halves one of u/v (and the matching
	 * coefficient mod m) or subtracts the smaller from the larger and
	 * halves; after enough steps the pair reaches (0, 1) or (1, 0) and
	 * the coefficient of the 1 is a^-1 mod m.
	 */
	for (size_t i = 0; i < limbs; i++) {
		u[i] = a[i];
		v[i] = mod->m[i];
		x1[i] = 0;
		x2[i] = 0;
	}
	x1[0] = 1;

	for (size_t it = 0; it < iters; it++) {
		uint32_t ue = (u[0] & 1u) ^ 1u;       /* u even (0 counts) */
		uint32_t ve_even = (v[0] & 1u) ^ 1u;
		uint32_t m_ue = 0u - ue;
		uint32_t m_ve = 0u - (ve_even & (ue ^ 1u));
		uint32_t m_ge = bn_ge_mask(u, v, limbs) & ~(m_ue | m_ve);
		uint32_t m_le = ~(m_ue | m_ve | m_ge);

		/* u/v candidates are computed from the old values first. */
		bn_shr1(us, u, limbs);
		bn_shr1(vs, v, limbs);
		(void)bn_sub_raw(duv, u, v, limbs);
		(void)bn_sub_raw(dvu, v, u, limbs);
		bn_shr1(duv, duv, limbs);
		bn_shr1(dvu, dvu, limbs);

		bn_select(u, u, us, limbs, m_ue);
		bn_select(u, u, duv, limbs, m_ge);
		bn_select(v, v, vs, limbs, m_ve);
		bn_select(v, v, dvu, limbs, m_le);

		/* x1 halves when u halves; x1 -= x2 first when u -= v. */
		ls_otbn_bn_mod_sub(t1, x1, x2, mod);
		bn_select(t1, x1, t1, limbs, m_ge);
		bn_half_mod(t2, t1, mod);
		bn_select(x1, t1, t2, limbs, m_ue | m_ge);

		/* x2 mirrors the v update. */
		ls_otbn_bn_mod_sub(t1, x2, x1, mod);
		bn_select(t1, x2, t1, limbs, m_le);
		bn_half_mod(t2, t1, mod);
		bn_select(x2, t1, t2, limbs, m_ve | m_le);
	}

	{
		uint32_t mv = bn_is_one_mask(v, limbs);
		uint32_t mu = bn_is_one_mask(u, limbs);

		for (size_t i = 0; i < limbs; i++) {
			r[i] = (x2[i] & mv) | (x1[i] & mu);
		}
	}
}

/*
 * 2026-11-25 A/B: the limb-level binary GCD is ~21% faster than Fermat at 12
 * limbs but ~14% slower at 8 limbs, so it is only kept for measurement.  The
 * default is the word-level safegcd (batched divsteps), which is constant
 * time and much faster on both limb counts.
 */
void ls_otbn_bn_mod_inv(uint32_t *r, const uint32_t *a,
			const struct ls_otbn_modulus *mod)
{
	ls_otbn_bn_mod_inv_safegcd(r, a, mod);
}

void ls_otbn_bn_mod_inv_fermat(uint32_t *r, const uint32_t *a,
			       const struct ls_otbn_modulus *mod)
{
	uint32_t am[LS_OTBN_BN_LIMBS_MAX];   /* a in Montgomery form */
	uint32_t res[LS_OTBN_BN_LIMBS_MAX];  /* R, the Montgomery form of 1 */
	uint32_t exp[LS_OTBN_BN_LIMBS_MAX];  /* m - 2 */
	uint32_t one[LS_OTBN_BN_LIMBS_MAX] = {1};
	uint32_t two[LS_OTBN_BN_LIMBS_MAX] = {2};
	size_t limbs = mod->limbs;

	if (ls_otbn_bn_is_zero(a, limbs)) {
		memset(r, 0, limbs * sizeof(uint32_t));
		return;
	}

	ls_otbn_bn_mont_mul(am, a, mod->rr, mod);
	ls_otbn_bn_mont_mul(res, one, mod->rr, mod);
	(void)bn_sub_raw(exp, mod->m, two, limbs); /* m is odd, m - 2 is exact */

	for (size_t i = limbs * 32; i > 0; i--) {
		size_t bit = i - 1;

		ls_otbn_bn_mont_mul(res, res, res, mod);
		if ((exp[bit >> 5] >> (bit & 31)) & 1u) {
			ls_otbn_bn_mont_mul(res, res, am, mod);
		}
	}

	/* Convert out of Montgomery form. */
	ls_otbn_bn_mont_mul(r, res, one, mod);
}
