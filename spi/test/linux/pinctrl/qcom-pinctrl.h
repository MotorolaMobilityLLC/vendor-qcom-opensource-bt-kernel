/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

/* KUnit stub — vendor-only header not present in mainline v6.16.
 * Only declares the one symbol btpower.c actually calls.
 */
#ifndef _KUNIT_STUB_QCOM_PINCTRL_H
#define _KUNIT_STUB_QCOM_PINCTRL_H

static inline int msm_gpio_mpm_wake_set(unsigned int gpio, unsigned int enable)
{
	return 0;
}

#endif
