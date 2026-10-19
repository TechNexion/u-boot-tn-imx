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
	LPDDR5_CPU19_1GB = 0x01,
	LPDDR5_CPU19_2GB = 0x02,
	LPDDR5_CPU19_4GB = 0x03,
	LPDDR5_CPU19_8GB = 0x04,
	LPDDR5_CPU19_16GB = 0x05,
	LPDDR5_CPU19_32GB = 0x06,

	LPDDR4X_CPU15_1GB = 0x11,
	LPDDR4X_CPU15_2GB = 0x12,
	LPDDR4X_CPU15_4GB = 0x13,
	LPDDR4X_CPU15_8GB = 0x14,
	LPDDR4X_CPU15_16GB = 0x15,

	LPDDR4X_CPU19_1GB = 0x21,
	LPDDR4X_CPU19_2GB = 0x22,
	LPDDR4X_CPU19_4GB = 0x23,
	LPDDR4X_CPU19_8GB = 0x24,
	LPDDR4X_CPU19_16GB = 0x25,

	DDR_UNKNOWN = 0xffff,
};

enum {
	TELOS_1700  = 0x00,
	MESOS_V1600 = 0x04,
	MESOS_V1300 = 0x05,

	BOARD_ID_NOT_SUPPORT = 0xFF,
};

#define OCRAM_NON_SECURE_BASE_ADDR 0x0204C0000

#endif /* __EDGE_AI_IMX95_DDR_H */