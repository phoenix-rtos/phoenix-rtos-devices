/*
 * Phoenix-RTOS
 *
 * Operating system loader
 *
 * Generic flash commands
 *
 * Copyright 2026 Phoenix Systems
 * Author: Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _GENERIC_FLASH_CMDS_H_
#define _GENERIC_FLASH_CMDS_H_


/* Status register */

#define FLASH_SR_WIP 0x01u /* Write in progress */
#define FLASH_SR_WEL 0x02u /* Write enable latch */

/* ID */

#define FLASH_CMD_RDID 0x9fu /* Read Identification */

/* Registers */

#define FLASH_CMD_RDSR  0x05u /* Read Status Register */

/* Read */

#define FLASH_CMD_READ  0x03u /* Read */

/* Program Operations */

#define FLASH_CMD_WREN 0x06u /* Write Enable */
#define FLASH_CMD_WRDI 0x04u /* Write Disable */
#define FLASH_CMD_PP   0x02u /* Page Program */

#endif /* _GENERIC_FLASH_CMDS_H_ */
