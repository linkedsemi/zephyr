#ifndef _LS_OTBN_POINTOPS_H_
#define _LS_OTBN_POINTOPS_H_

#include <stddef.h>
#include "ls_otbn_config.h"

/**
 * @file otbn_pointops.h
 * @brief LinkedSemi OTBN ECC point operations (P-256/P-384/P-521) Zephyr API.
 *
 * OS-integrated wrapper around the HAL pointops drivers
 * (ls_hal_otbn_p{256,384,521}_pointops). Every operation runs inside an
 * exclusive OTBN session (@ref ls_otbn_session_acquire), so the API is safe
 * to call from multiple threads. The HAL drivers program IMEM/DMEM directly
 * and poll for completion; the session layer guarantees exclusivity and
 * module initialization.
 *
 * Scalars and coordinates are plain byte arrays in little-endian order,
 * matching the OTBN DMEM protocol:
 *   - P-256: 32 bytes per field element
 *   - P-384: 48 bytes per field element
 *   - P-521: 66 bytes per field element
 *
 * All functions return 0 on success or a negative errno:
 *   -EBUSY (OTBN busy/timeout acquiring the session), -ETIMEDOUT (firmware
 *   execution timeout), -EINVAL (bad curve or NULL argument), -EIO
 *   (firmware reported an error).
 */

/** @brief Curves supported by the point operations API. */
enum ls_otbn_pointops_curve {
    LS_OTBN_POINTOPS_CURVE_P256 = OTBN_FIRMWARE_ECC_P256_POINTOPS,
    LS_OTBN_POINTOPS_CURVE_P384 = OTBN_FIRMWARE_ECC_P384_POINTOPS,
    LS_OTBN_POINTOPS_CURVE_P521 = OTBN_FIRMWARE_ECC_P521_POINTOPS,
    LS_OTBN_POINTOPS_CURVE_SM2  = OTBN_FIRMWARE_ECC_SM2_POINTOPS,
};

/**
 * @brief Return the field element size in bytes for a curve.
 *
 * @param curve Curve identifier.
 * @param bytes Output: field size (32/48/66).
 *
 * @return 0 on success, -EINVAL for an unknown curve or NULL output.
 */
int ls_otbn_pointops_field_bytes(enum ls_otbn_pointops_curve curve,
                                 size_t *bytes);

/**
 * @brief Compute R = scalar * P.
 *
 * @param curve  Curve identifier.
 * @param scalar Scalar, little-endian, field bytes long.
 * @param px     P.x, little-endian, field bytes long.
 * @param py     P.y, little-endian, field bytes long.
 * @param rx     Output R.x, field bytes.
 * @param ry     Output R.y, field bytes.
 *
 * @return 0 on success, negative errno on failure.
 */
int ls_otbn_pointops_scalar_mult(enum ls_otbn_pointops_curve curve,
                                 const uint8_t *scalar,
                                 const uint8_t *px, const uint8_t *py,
                                 uint8_t *rx, uint8_t *ry);

/**
 * @brief Compute R = scalar * G (the curve base point).
 *
 * @param curve  Curve identifier.
 * @param scalar Scalar, little-endian, field bytes long.
 * @param rx     Output R.x, field bytes.
 * @param ry     Output R.y, field bytes.
 *
 * @return 0 on success, negative errno on failure.
 */
int ls_otbn_pointops_base_mult(enum ls_otbn_pointops_curve curve,
                               const uint8_t *scalar,
                               uint8_t *rx, uint8_t *ry);

/**
 * @brief Compute R = P + Q.
 *
 * Both inputs must be valid affine points on the curve.  There is no affine
 * encoding for the point at infinity in this API: the all-zero point (0, 0)
 * is NOT treated as the additive identity.  Hardware measurements on the
 * P-256 and SM2 pointops firmware (2026-11-19) show:
 *   - P == Q            -> correct 2P
 *   - P == -Q           -> (0, 0) with success
 *   - (0, 0) + (0, 0)   -> (0, 0) with success
 *   - (0, 0) + P / P + (0, 0)
 *                       -> an unrelated fixed point, still with success
 * Callers that can encounter infinity must detect it themselves and must not
 * pass (0, 0) as an operand (see point_add_safe() in otbn_ecc_scheme.c).
 *
 * @param curve Curve identifier.
 * @param px    P.x, little-endian, field bytes long.
 * @param py    P.y, little-endian, field bytes long.
 * @param qx    Q.x, little-endian, field bytes long.
 * @param qy    Q.y, little-endian, field bytes long.
 * @param rx    Output R.x, field bytes.
 * @param ry    Output R.y, field bytes.
 *
 * @return 0 on success, negative errno on failure.
 */
int ls_otbn_pointops_point_add(enum ls_otbn_pointops_curve curve,
                               const uint8_t *px, const uint8_t *py,
                               const uint8_t *qx, const uint8_t *qy,
                               uint8_t *rx, uint8_t *ry);


/**
 * @brief Compute R = a*P + b*Q (generic double-scalar multiplication).
 *
 * Runs the vendor mode-3 kernel of the point-operations firmware.  The
 * scalars are treated as public data: the kernel is variable time (it
 * depends on the scalar bit patterns) and must not be used with secret
 * scalars.  Signing and key generation keep using the constant-time
 * scalar/base multiplication entry points.
 *
 * P-521 is not supported by this entry point (-ENOTSUP).
 *
 * @param curve Curve identifier (P-256, P-384 or SM2).
 * @param a     First scalar, little-endian, field bytes long, in [0, n-1].
 * @param b     Second scalar, little-endian, field bytes long, in [0, n-1].
 * @param px    P.x, little-endian, field bytes long.
 * @param py    P.y, little-endian, field bytes long.
 * @param qx    Q.x, little-endian, field bytes long.
 * @param qy    Q.y, little-endian, field bytes long.
 * @param rx    Output R.x, little-endian, field bytes long.
 * @param ry    Output R.y, little-endian, field bytes long.
 *
 * @return 0 on success.  R = infinity is returned as (0, 0) with success.
 *         -EINVAL for a bad argument, -ENOTSUP for P-521 or an unknown
 *         curve, -EIO if the firmware reported a status/version mismatch,
 *         a negative errno from the OTBN session/HAL otherwise.
 */
int ls_otbn_pointops_double_scalar(enum ls_otbn_pointops_curve curve,
                                   const uint8_t *a, const uint8_t *b,
                                   const uint8_t *px, const uint8_t *py,
                                   const uint8_t *qx, const uint8_t *qy,
                                   uint8_t *rx, uint8_t *ry);

#endif /* _LS_OTBN_POINTOPS_H_ */
