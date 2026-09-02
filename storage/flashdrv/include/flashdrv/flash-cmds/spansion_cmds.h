/*
 * Phoenix-RTOS
 *
 * Spansion flash commands
 *
 * Copyright 2026 Phoenix Systems
 * Author: Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _SPANSION_FLASH_CMDS_H_
#define _SPANSION_FLASH_CMDS_H_


/* Erase Operations */

#define FLASH_CMD_CE  0x60u /* Chip Erase */
#define FLASH_CMD_SE  0xd8u /* Sector Erase */

/* Registers */

#define FLASH_CMD_RDEAR  0x16u /* Read Extended Address Register */

/* Write Register */

#define FLASH_CMD_WREAR  0x17u /* Write Extended Address Register */

#endif /* _SPANSION_FLASH_CMDS_H_ */
