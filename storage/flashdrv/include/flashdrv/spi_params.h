/*
 * Phoenix-RTOS
 *
 * Devctl params
 *
 * Copyright 2026 Phoenix Systems
 * Author: Amelia Waszkowska
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */

#ifndef _SPI_PARAMS_H_
#define _SPI_PARAMS_H_


typedef enum {
	BSPI_MODE, /* Basic SPI */
	DOUT_MODE, /* Dual Output SPI */
	DSPI_MODE, /* Dual SPI */
	QOUT_MODE, /* Quad Output SPI */
	QSPI_MODE, /* Quad SPI */
	SPI_MAX
} SPIMode_t;


#endif /* _SPI_PARAMS_H_ */
