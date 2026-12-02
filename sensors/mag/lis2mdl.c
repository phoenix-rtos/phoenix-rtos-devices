/*
 * Phoenix-RTOS
 *
 * Driver for lis2mdl magnetometer
 *
 * Copyright 2023 Phoenix Systems
 * Author: Mateusz Niewiadomski
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */

#include <errno.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/time.h>
#include <sys/threads.h>
#include <spi.h>
#include <string.h>

#include <libsensors/sensor.h>
#include <libsensors/bus.h>

/* self-identification register of magnetometer */
#define REG_WHOAMI 0x4f
#define VAL_WHOAMI 0x40

#define SPI_READ_BIT 0x80

#define REG_CFG_REG_A               0x60
#define VAL_CFG_REG_A_COMP_TEMP_EN  0x80
#define VAL_CFG_REG_A_ODR_10HZ      0x00
#define VAL_CFG_REG_A_ODR_20HZ      0x04
#define VAL_CFG_REG_A_ODR_50HZ      0x08
#define VAL_CFG_REG_A_ODR_100HZ     0x0c
#define VAL_CFG_REG_A_MD_CONTINUOUS 0x00
#define VAL_CFG_REG_A_MD_SINGLE     0x01
#define VAL_CFG_REG_A_MD_IDLE       0x03

#define REG_CFG_REG_B         0x61
#define VAL_CFG_REG_B_LPF_OFF 0x00
#define VAL_CFG_REG_B_LPF_ON  0x01

#define REG_CFG_REG_C         0x62
#define VAL_CFG_REG_C_4WSPI   0x04
#define VAL_CFG_REG_C_I2C_DIS 0x20

#define REG_DATA_OUT       0x68
#define SENSOR_OUTPUT_SIZE 6

#define MAG_CONV_UGAUSS 1500.0F /* magnetometer unit conversion factor, converts raw register value to 0.1 nT (micro Gauss) */


typedef struct {
	sensor_event_t evt;
	handle_t tid;
	volatile int run;
	char stack[512] __attribute__((aligned(8)));
} lis2mdl_ctx_t;


static int32_t translateMag(uint8_t hbyte, uint8_t lbyte)
{
	int16_t val;

	/* MISRA incompliant - casting u16 to s16 with no regard to sign */
	val = (int16_t)(((uint16_t)hbyte << 8) | (uint16_t)lbyte);

	/* conversion to microgauss (1e-10 T), as it is already sensor manager storage scale */
	return (int32_t)(val * MAG_CONV_UGAUSS);
}


static int spiWriteReg(sensor_bus_t *bus, uint8_t regAddr, uint8_t regVal)
{
	unsigned char cmd[2] = { regAddr, regVal };

	return bus->ops.bus_xfer(bus, cmd, sizeof(cmd), NULL, 0, sizeof(cmd));
}


static int lis2mdl_whoamiCheck(sensor_bus_t *bus)
{
	uint8_t cmd, val;
	int err;

	cmd = REG_WHOAMI | SPI_READ_BIT;
	val = 0;

	err = bus->ops.bus_xfer(bus, &cmd, sizeof(cmd), &val, sizeof(val), sizeof(cmd));
	if ((err < 0) || (val != VAL_WHOAMI)) {
		fprintf(stderr, "whoami %x %x\n", val, VAL_WHOAMI);
		return -1;
	}

	return 0;
}


static int lis2mdl_hwSetup(sensor_bus_t *bus)
{
	/* LIS2MDL has 3-wire SPI on power-up. Enable 4-wire SPI */
	if (spiWriteReg(bus, REG_CFG_REG_C, VAL_CFG_REG_C_I2C_DIS | VAL_CFG_REG_C_4WSPI) < 0) {
		return -1;
	}
	usleep(1000);

	if (lis2mdl_whoamiCheck(bus) != 0) {
		printf("lis2mdl: cannot read/wrong WHOAMI returned!\n");
		return -1;
	}

	if (spiWriteReg(bus, REG_CFG_REG_A, VAL_CFG_REG_A_ODR_100HZ | VAL_CFG_REG_A_MD_CONTINUOUS | VAL_CFG_REG_A_COMP_TEMP_EN) < 0) {
		return -1;
	}

	if (spiWriteReg(bus, REG_CFG_REG_B, VAL_CFG_REG_B_LPF_ON) < 0) {
		return -1;
	}

	return 0;
}


static int lis2mdl_read(const sensor_info_t *info, const sensor_event_t **evt)
{
	int err;
	lis2mdl_ctx_t *ctx = info->ctx;
	uint8_t ibuf[SENSOR_OUTPUT_SIZE] = { 0 };
	const uint8_t obuf = REG_DATA_OUT | SPI_READ_BIT;

	err = info->bus.ops.bus_xfer(&info->bus, &obuf, sizeof(obuf), ibuf, sizeof(ibuf), sizeof(obuf));

	if (err < 0) {
		return -1;
	}

	gettime(&(ctx->evt.timestamp), NULL);
	ctx->evt.mag.magX = translateMag(ibuf[1], ibuf[0]);
	ctx->evt.mag.magY = -translateMag(ibuf[3], ibuf[2]); /* minus accounts for non right-handness of measurement */
	ctx->evt.mag.magZ = translateMag(ibuf[5], ibuf[4]);

	if (evt != NULL) {
		*evt = &ctx->evt;
	}

	return 1;
}


static void lis2mdl_threadPublish(void *data)
{
	sensor_info_t *info = (sensor_info_t *)data;
	lis2mdl_ctx_t *ctx = info->ctx;

	while (ctx->run == 1) {
		usleep(100 * 1000);

		if (lis2mdl_read(info, NULL) < 0) {
			continue;
		}

		sensors_publish(info->id, &ctx->evt);
	}

	endthread();
}


static int lis2mdl_start(sensor_info_t *info)
{
	int err;
	lis2mdl_ctx_t *ctx = (lis2mdl_ctx_t *)info->ctx;

	ctx->run = 1;

	err = beginthreadex(lis2mdl_threadPublish, THREAD_PRIORITY_SENSOR, ctx->stack, sizeof(ctx->stack), info, &ctx->tid);
	if (err >= 0) {
		printf("lis2mdl: launched sensor\n");
	}

	return err;
}


static int lis2mdl_dealloc(sensor_info_t *info)
{
	lis2mdl_ctx_t *ctx;
	int err;

	if ((info == NULL) || (info->ctx == NULL)) {
		return -EINVAL;
	}

	ctx = (lis2mdl_ctx_t *)info->ctx;

	if (ctx->tid <= 0) {
		return -EINVAL;
	}

	ctx->run = 0;

	do {
		err = threadJoin(ctx->tid, 0);
	} while (err == -EINTR);

	if (err == ctx->tid) {
		err = 0;
	}

	if (err != 0) {
		return err;
	}

	free(ctx);
	info->ctx = NULL;

	return 0;
}


static int lis2mdl_alloc(sensor_info_t *info, const char *args)
{
	lis2mdl_ctx_t *ctx;
	char *ss;
	int err;

	/* sensor context allocation */
	ctx = malloc(sizeof(lis2mdl_ctx_t));
	if (ctx == NULL) {
		return -ENOMEM;
	}

	ctx->tid = 0;
	ctx->run = 0;
	ctx->evt.type = SENSOR_TYPE_MAG;
	ctx->evt.accels.devId = info->id;

	/* filling sensor info structure */
	info->ctx = ctx;
	info->types = SENSOR_TYPE_MAG;

	ss = strchr(args, ':');
	if (ss != NULL) {
		*(ss++) = '\0';
	}

	err = sensor_bus_genericSpiSetup(&info->bus, args, ss, (int)1e7, SPI_MODE3);
	if (err < 0) {
		printf("lis2mdl: failed spi setup: %d\n", err);
	}

	/* hardware setup of imu */
	if (lis2mdl_hwSetup(&info->bus) < 0) {
		printf("lis2mdl: failed to setup device\n");
		info->bus.ops.bus_close(&info->bus);
		free(ctx);
		return -1;
	}

	return EOK;
}


void __attribute__((constructor)) lis2mdl_mag_register(void)
{
	static sensor_drv_t sensor = {
		.name = "lis2mdl",
		.alloc = lis2mdl_alloc,
		.dealloc = lis2mdl_dealloc,
		.start = lis2mdl_start,
		.read = lis2mdl_read
	};

	sensors_register(&sensor);
}
