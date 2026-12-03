#ifndef LS_OTBN_SAFEGCD_H_
#define LS_OTBN_SAFEGCD_H_

#include <stdint.h>

#include "otbn_bn_mod.h"

/*
 * Constant-time modular inversion using the Bernstein-Yang "safegcd"
 * divstep algorithm, ported from libsecp256k1's modinv64 (MIT, Peter
 * Dettman) and generalized to the 8-limb (P-256/SM2) and 12-limb (P-384)
 * group orders used by the scheme layer.
 *
 * r = a^-1 mod m, for a in [0, m) and odd m.  Constant time in a.
 */
void ls_otbn_bn_mod_inv_safegcd(uint32_t *r, const uint32_t *a,
				const struct ls_otbn_modulus *mod);

#endif /* LS_OTBN_SAFEGCD_H_ */
