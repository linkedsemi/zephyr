
#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include "ls_hal_otbn.h"
#include "ls_msp_otbn.h"
#include "field_manipulate.h"
#include "reg_sysc_sec_cpu.h"
#include "ls_otbn_config.h"

/* Single REGISTER for all mbedtls OTBN alt sources (rsa_alt/ecdsa_alt/mbox).
 * The old mbedtls_ls_otbn_operation_init() wrapper had no callers: every port
 * acquires the session through ls_otbn_session_acquire_default(), which is
 * also what the non-mbedtls ports use. */
LOG_MODULE_REGISTER(mbedtls_otbn, CONFIG_LINKEDSEMI_OTBN_LOG_LEVEL);
