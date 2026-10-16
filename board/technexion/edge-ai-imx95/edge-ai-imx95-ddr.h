 // SPDX-License-Identifier: GPL-2.0+
 /*
  * Copyright 2025 TechNexion Ltd.
  *
  * Author: Ray Chang <ray.chang@technexion.com>
  *
  */
#ifndef __EDGE_AI_IMX95_DDR_H
#define __EDGE_AI_IMX95_DDR_H

/***********************************************
 * DDR TYPE
************************************************/
enum {
	LPDDR5_1GB = 0x01,
	LPDDR5_2GB = 0x02,
	LPDDR5_4GB = 0x03,
	LPDDR5_8GB = 0x04,
	LPDDR5_16GB = 0x05,
	LPDDR5_32GB = 0x06,

	LPDDR4X_1GB = 0x11,
	LPDDR4X_2GB = 0x12,
	LPDDR4X_4GB = 0x13,
	LPDDR4X_8GB = 0x14,
	LPDDR4X_16GB = 0x15,

	DDR_UNKNOWN = 0xffffffff,
};

#define OCRAM_NON_SECURE_BASE_ADDR 0x0204C0000

#endif /* __EDGE_AI_IMX95_DDR_H */