/*
 * Phoenix-RTOS
 *
 * Operating system loader
 *
 * General flash commands
 *
 * Copyright 2026 Phoenix Systems
 * Author: Amelia Waszkowska
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef _FLASH_CMDS_H_
#define _FLASH_CMDS_H_


/* Registers */

#define FLASH_CMD_RDEAR 0xc8u /* Read Extended Address Register */

/* Write Register */

#define FLASH_CMD_WREAR    0xc5u /* Write Extended Address Register */
#define FLASH_CMD_WRITE_SR 0x1u  /* Write Status Register */

/* Read */

#define FLASH_CMD_FASTREAD         0x0bu /* Fast Read */
#define FLASH_CMD_DOUTPUT_FASTREAD 0x3bu /* Dual Output Fast Read */
#define FLASH_CMD_DIO_FASTREAD     0xbbu /* Dual Input Output Fast Read */
#define FLASH_CMD_QOUTPUT_FASTREAD 0x6b  /* Quad Output Fast Read */
#define FLASH_CMD_QIO_FASTREAD     0xebu /* Quad Input Output Fast Read */

/* Read with 4-Byte Address */

#define FLASH_CMD_4B_READ             0x13u /* 4-Byte Read */
#define FLASH_CMD_4B_FASTREAD         0x0cu /* 4-Byte Fast Read */
#define FLASH_CMD_4B_DOUTPUT_FASTREAD 0x3cu /* 4-Byte Dual Output Fast Read */
#define FLASH_CMD_4B_DIO_FASTREAD     0xbcu /* 4-Byte Dual Input Output Fast Read */
#define FLASH_CMD_4B_QOUTPUT_FASTREAD 0x6cu /* 4-Byte Quad Output Fast Read */
#define FLASH_CMD_4B_QIO_FASTREAD     0xecu /* 4-Byte Quad Input Output Fast Read */

/* Program Operations with 4-Byte Address */

#define FLASH_CMD_4B_PP              0x12u /* 4-Byte Page Program */
#define FLASH_CMD_4B_EXTENDED_QIN_FP 0x3eu /* 4-Byte Extended Quad Input Fast Program */

/* Erase Operations */

#define FLASH_CMD_BE32K 0x52u /* Subsector Erase 32kB */
#define FLASH_CMD_SE    0x20u /* Subsector Erase 4 kB */
#define FLASH_CMD_BE    0xd8u /* Block Erase 64 kB */
#define FLASH_CMD_CE    0x60u /* Chip Erase */

/* Erase Operations with 4-Byte Address */

#define FLASH_CMD_4B_BE32K 0x5cu /* Subsector Erase 32kB */
#define FLASH_CMD_4B_SE    0x21u /* Subsector Erase 4 kB */
#define FLASH_CMD_4B_BE    0xdcu /* Block Erase 64 kB */

/* Address Mode */

#define FLASH_CMD_ENTER_4B 0xb7u /* Enter 4-Byte Address Mode */
#define FLASH_CMD_EXIT_4B  0xe9u /* Exit 4-Byte Address Mode */

/* Quad Protocol */

#define FLASH_CMD_ENTER_QUADIO 0x35u /* Enter Quad Input Output Mode */
#define FLASH_CMD_RESET_QUADIO 0xf5u /* Reset Quad Input Output Mode */

/* Mode Setting */

#define FLASH_CMD_DP  0xb9u /* Deep Power Down */
#define FLASH_CMD_RDP 0xabu /* Release from Deep Power Down */

/* Reset */

#define FLASH_CMD_RSTEN  0x66u /* Reset Enable */
#define FLASH_CMD_RST    0x99u /* Reset Memory */
#define FLASH_CMD_RSTQIO 0xf5u /* Reset Quad I/O */


#endif /* _FLASH_CMDS_H_ */
