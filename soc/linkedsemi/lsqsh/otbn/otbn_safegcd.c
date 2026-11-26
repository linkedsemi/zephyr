/*
 * Constant-time modular inversion with the Bernstein-Yang safegcd divstep
 * algorithm.
 *
 * Ported from libsecp256k1's src/modinv64_impl.h (Copyright (c) 2020 Peter
 * Dettman, MIT license, https://github.com/bitcoin-core/secp256k1) and
 * generalized from 5x62-bit to the 5 (P-256/SM2) and 7 (P-384) signed
 * 62-bit limbs used by this scheme layer.  Only the constant-time variant
 * is used.
 *
 * Each batch runs 59 divsteps on the low 64 bits of f/g and builds a 2x2
 * transition matrix; the matrix is then applied to the full-width
 * coefficients d/e (mod m) and to f/g.  The batch count is fixed per field
 * size, so neither the control flow nor the memory access pattern depends
 * on the input.
 */

#include "otbn_safegcd.h"
#include "otbn_bn_mod.h"

#include <stdint.h>
#include <string.h>

#define S62_MAX 7
#define M62 (UINT64_MAX >> 2)

struct s62 {
	int64_t v[S62_MAX];
};

struct trans {
	int64_t u, v, q, r;
};

struct s62_modinfo {
	struct s62 modulus;
	uint64_t inv62;   /* modulus^-1 mod 2^62 */
};

typedef struct {
	uint64_t lo;
	uint64_t hi;
} u128;

static u128 u128_add(u128 a, u128 b)
{
	u128 r;

	r.lo = a.lo + b.lo;
	r.hi = a.hi + b.hi + (r.lo < a.lo);
	return r;
}

/* 64x64 -> 128 unsigned. */
static u128 mul_u64(uint64_t a, uint64_t b)
{
	uint64_t a0 = (uint32_t)a;
	uint64_t a1 = a >> 32;
	uint64_t b0 = (uint32_t)b;
	uint64_t b1 = b >> 32;
	uint64_t p0 = a0 * b0;
	uint64_t p1 = a0 * b1;
	uint64_t p2 = a1 * b0;
	uint64_t p3 = a1 * b1;
	uint64_t mid = (p0 >> 32) + (uint32_t)p1 + (uint32_t)p2;
	u128 r;

	r.lo = (mid << 32) | (uint32_t)p0;
	r.hi = p3 + (p1 >> 32) + (p2 >> 32) + (mid >> 32);
	return r;
}

/* 64x64 -> 128 signed, branchless (constant time in a, b). */
static u128 mul_i64(int64_t a, int64_t b)
{
	uint64_t ma = (uint64_t)(a >> 63);
	uint64_t mb = (uint64_t)(b >> 63);
	uint64_t ua = ((uint64_t)a ^ ma) - ma;
	uint64_t ub = ((uint64_t)b ^ mb) - mb;
	u128 p = mul_u64(ua, ub);
	uint64_t m = ma ^ mb;
	uint64_t lo = (p.lo ^ m) - m;
	uint64_t nz = (lo | (0u - lo)) >> 63;
	uint64_t carry = (nz ^ 1u) & (m & 1u);

	p.lo = lo;
	p.hi = (p.hi ^ m) + carry;
	return p;
}

/* Arithmetic right shift by 62 (the accumulators are signed 128-bit). */
static u128 shr62(u128 a)
{
	u128 r;

	r.lo = (a.lo >> 62) | (a.hi << 2);
	r.hi = (uint64_t)((int64_t)a.hi >> 62);
	return r;
}

static int64_t lo_signed(u128 a)
{
	return (int64_t)a.lo;
}

/* 59 divsteps; returns the new zeta and fills the 2^62-scaled matrix. */
static int64_t divsteps_59(int64_t zeta, uint64_t f0, uint64_t g0,
			   struct trans *t)
{
	uint64_t u = 8, v = 0, q = 0, r = 8;
	uint64_t mask1, mask2, f = f0, g = g0, x, y, z;
	volatile uint64_t c1, c2;

	for (int i = 3; i < 62; i++) {
		c1 = (uint64_t)(zeta >> 63);
		mask1 = c1;
		c2 = g & 1;
		mask2 = 0 - c2;
		x = (f ^ mask1) - mask1;
		y = (u ^ mask1) - mask1;
		z = (v ^ mask1) - mask1;
		g += x & mask2;
		q += y & mask2;
		r += z & mask2;
		mask1 &= mask2;
		zeta = (int64_t)((uint64_t)zeta ^ mask1) - 1;
		f += g & mask1;
		u += q & mask1;
		v += r & mask1;
		g >>= 1;
		u <<= 1;
		v <<= 1;
	}
	t->u = (int64_t)u;
	t->v = (int64_t)v;
	t->q = (int64_t)q;
	t->r = (int64_t)r;
	return zeta;
}

/* d,e = (t/2^62) * [d,e] mod modulus, with the modulus multiple folded in. */
static void update_de(struct s62 *d, struct s62 *e, const struct trans *t,
		      const struct s62_modinfo *mi, size_t n)
{
	int64_t md, me, sd, se;
	u128 cd, ce;

	sd = d->v[n - 1] >> 63;
	se = e->v[n - 1] >> 63;
	md = (t->u & sd) + (t->v & se);
	me = (t->q & sd) + (t->r & se);

	cd = mul_i64(t->u, d->v[0]);
	cd = u128_add(cd, mul_i64(t->v, e->v[0]));
	ce = mul_i64(t->q, d->v[0]);
	ce = u128_add(ce, mul_i64(t->r, e->v[0]));

	md -= (int64_t)((mi->inv62 * (uint64_t)cd.lo + (uint64_t)md) & M62);
	me -= (int64_t)((mi->inv62 * (uint64_t)ce.lo + (uint64_t)me) & M62);

	cd = u128_add(cd, mul_i64(mi->modulus.v[0], md));
	ce = u128_add(ce, mul_i64(mi->modulus.v[0], me));
	cd = shr62(cd);
	ce = shr62(ce);

	for (size_t i = 1; i < n; i++) {
		int64_t d_i = d->v[i];
		int64_t e_i = e->v[i];

		cd = u128_add(cd, mul_i64(t->u, d_i));
		cd = u128_add(cd, mul_i64(t->v, e_i));
		cd = u128_add(cd, mul_i64(mi->modulus.v[i], md));
		ce = u128_add(ce, mul_i64(t->q, d_i));
		ce = u128_add(ce, mul_i64(t->r, e_i));
		ce = u128_add(ce, mul_i64(mi->modulus.v[i], me));

		d->v[i - 1] = (int64_t)(cd.lo & M62);
		e->v[i - 1] = (int64_t)(ce.lo & M62);
		cd = shr62(cd);
		ce = shr62(ce);
	}
	d->v[n - 1] = lo_signed(cd);
	e->v[n - 1] = lo_signed(ce);
}

/* f,g = (t/2^62) * [f,g]. */
static void update_fg(struct s62 *f, struct s62 *g, const struct trans *t,
		      size_t n)
{
	u128 cf, cg;

	cf = mul_i64(t->u, f->v[0]);
	cf = u128_add(cf, mul_i64(t->v, g->v[0]));
	cg = mul_i64(t->q, f->v[0]);
	cg = u128_add(cg, mul_i64(t->r, g->v[0]));
	cf = shr62(cf);
	cg = shr62(cg);

	for (size_t i = 1; i < n; i++) {
		int64_t f_i = f->v[i];
		int64_t g_i = g->v[i];

		cf = u128_add(cf, mul_i64(t->u, f_i));
		cf = u128_add(cf, mul_i64(t->v, g_i));
		cg = u128_add(cg, mul_i64(t->q, f_i));
		cg = u128_add(cg, mul_i64(t->r, g_i));

		f->v[i - 1] = (int64_t)(cf.lo & M62);
		g->v[i - 1] = (int64_t)(cg.lo & M62);
		cf = shr62(cf);
		cg = shr62(cg);
	}
	f->v[n - 1] = lo_signed(cf);
	g->v[n - 1] = lo_signed(cg);
}

/* Bring r to [0, modulus), optionally negating it (sign < 0). */
static void normalize_62(struct s62 *r, int64_t sign,
			 const struct s62_modinfo *mi, size_t n)
{
	const int64_t m62 = (int64_t)M62;
	int64_t add = r->v[n - 1] >> 63;
	int64_t neg = sign >> 63;

	for (size_t i = 0; i < n; i++) {
		r->v[i] += mi->modulus.v[i] & add;
	}
	for (size_t i = 0; i < n; i++) {
		r->v[i] = (r->v[i] ^ neg) - neg;
	}
	for (size_t i = 0; i + 1 < n; i++) {
		r->v[i + 1] += r->v[i] >> 62;
		r->v[i] &= m62;
	}

	add = r->v[n - 1] >> 63;
	for (size_t i = 0; i < n; i++) {
		r->v[i] += mi->modulus.v[i] & add;
	}
	for (size_t i = 0; i + 1 < n; i++) {
		r->v[i + 1] += r->v[i] >> 62;
		r->v[i] &= m62;
	}
}

/* 32-bit limbs -> 62-bit signed limbs (input is non-negative). */
static void u32_to_s62(struct s62 *r, const uint32_t *a, size_t limbs32)
{
	u128 acc = {0, 0};
	unsigned int accbits = 0;
	size_t out = 0;

	memset(r, 0, sizeof(*r));
	for (size_t i = 0; i < limbs32; i++) {
		u128 add;
		uint64_t v = a[i];

		if (accbits < 32) {
			add.lo = v << accbits;
			add.hi = 0;
		} else {
			add.lo = v << accbits;
			add.hi = v >> (64 - accbits);
		}
		acc = u128_add(acc, add);
		accbits += 32;
		if (accbits >= 62) {
			r->v[out++] = (int64_t)(acc.lo & M62);
			acc = shr62(acc);
			accbits -= 62;
		}
	}
	if (accbits != 0) {
		r->v[out++] = (int64_t)(acc.lo & M62);
	}
}

/* 62-bit limbs (non-negative, < 2^62) -> 32-bit limbs. */
static void s62_to_u32(uint32_t *a, const struct s62 *s, size_t limbs32)
{
	for (size_t i = 0; i < limbs32; i++) {
		size_t bit = 32 * i;
		size_t w = bit / 62;
		unsigned int off = (unsigned int)(bit % 62);
		uint64_t v = (uint64_t)s->v[w] >> off;

		if (off > 30) {
			v |= (uint64_t)s->v[w + 1] << (62 - off);
		}
		a[i] = (uint32_t)v;
	}
}

static void make_modinfo(struct s62_modinfo *mi,
			 const struct ls_otbn_modulus *mod)
{
	uint64_t n0 = (uint64_t)mod->m[0] | ((uint64_t)mod->m[1] << 32);
	uint64_t inv = 1;

	u32_to_s62(&mi->modulus, mod->m, mod->limbs);
	for (int i = 0; i < 6; i++) {
		inv *= 2 - n0 * inv;
	}
	mi->inv62 = inv & M62;
}

void ls_otbn_bn_mod_inv_safegcd(uint32_t *r, const uint32_t *a,
				const struct ls_otbn_modulus *mod)
{
	size_t bits = mod->limbs * 32;
	size_t n62 = (bits + 61) / 62;      /* 256 -> 5, 384 -> 7 */
	size_t batches = bits <= 256 ? 10 : 14;  /* 590 / 826 divsteps */
	struct s62_modinfo mi;
	struct s62 d, e, f, g;
	struct trans t;
	int64_t zeta = -1;

	/* r may alias a (the scheme layer inverts in place), so check and
	 * copy the input before writing any output. */
	if (ls_otbn_bn_is_zero(a, mod->limbs)) {
		memset(r, 0, mod->limbs * sizeof(uint32_t));
		return;
	}

	make_modinfo(&mi, mod);
	memset(&d, 0, sizeof(d));
	memset(&e, 0, sizeof(e));
	e.v[0] = 1;
	f = mi.modulus;
	u32_to_s62(&g, a, mod->limbs);

	for (size_t b = 0; b < batches; b++) {
		zeta = divsteps_59(zeta, (uint64_t)f.v[0], (uint64_t)g.v[0], &t);
		update_de(&d, &e, &t, &mi, n62);
		update_fg(&f, &g, &t, n62);
	}

	normalize_62(&d, f.v[n62 - 1], &mi, n62);
	s62_to_u32(r, &d, mod->limbs);
}
