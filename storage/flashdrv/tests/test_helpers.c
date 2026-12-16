/*
 * Phoenix-RTOS
 *
 * GRLIB SPIMCTRL Flash server helpers
 *
 * Copyright 2026 Phoenix Systems
 * Author: Amelia Waszkowska
 *
 * This file is part of Phoenix-RTOS.
 *
 * %LICENSE%
 */


#define LOG_MODULE "flashsrv_tests"


#include "test_helpers.h"

#include <trace.h>
#include <inttypes.h>
#include <sys/threads.h>

extern uintptr_t va2pa(void *va);


uint64_t get_time_us(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (uint64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}


/* -------------------------------------------------------------------------
 * IPC helpers sending messages directly handled by flashsrv_msgHandler
 * ------------------------------------------------------------------------- */

int sendOpenCloseMsg(oid_t oid, int type)
{
	msg_t msg;
	memset(&msg, 0, sizeof(msg));

	msg.type = type;
	msg.oid = oid;

	if (msgSend(oid.port, &msg) != 0) {
		LOG_ERROR("Cannot send open/close msg");
		return -1;
	}

	return msg.o.err;
}


int writeToFlash(oid_t oid, off_t offs, const void *data, size_t size)
{
	msg_t msg;
	memset(&msg, 0, sizeof(msg));

	msg.type = mtWrite;
	msg.oid = oid;
	msg.i.io.offs = offs;
	msg.o.data = (void *)data;
	msg.o.size = size;

	if (msgSend(oid.port, &msg) != 0) {
		LOG_ERROR("Cannot send mtWrite msg");
		return -1;
	}

	return msg.o.err;
}


int eraseSector(oid_t oid, uint32_t offs, size_t size)
{
	msg_t msg;
	int res = 0;

	msg.type = mtDevCtl;
	msg.i.data = NULL;
	msg.i.size = 0;
	msg.o.data = NULL;
	msg.oid = oid;
	msg.o.size = 0;

	flash_i_devctl_t *idevctl = (flash_i_devctl_t *)msg.i.raw;
	idevctl->type = flashdrv_devctl_Erase;
	idevctl->erase.addr = offs;
	idevctl->erase.size = size;
	idevctl->erase.type = flashdrv_devctl_eraseSector;

	res = msgSend(oid.port, &msg);

	if (res != 0) {
		LOG_ERROR("Cannot send mtDevCtl (eraseSector) msg %d\n", res);
		return -1;
	}

	if (msg.o.err < 0)
		LOG_ERROR("Cannot erase sector, err: (%s).", strerror(msg.o.err));

	return msg.o.err;
}


int erasePartition(oid_t oid)
{
	msg_t msg;
	int res = 0;

	msg.type = mtDevCtl;
	msg.i.data = NULL;
	msg.i.size = 0;
	msg.o.data = NULL;
	msg.oid = oid;
	msg.o.size = 0;

	flash_i_devctl_t *idevctl = (flash_i_devctl_t *)msg.i.raw;
	idevctl->type = flashdrv_devctl_Erase;
	idevctl->erase.type = flashdrv_devctl_erasePartition;

	res = msgSend(oid.port, &msg);

	if (res != 0) {
		LOG_ERROR("Cannot send mtDevCtl (eraseSector) msg %d\n", res);
		return -1;
	}

	if (msg.o.err < 0)
		LOG_ERROR("Cannot erase sector, err: (%s).", strerror(msg.o.err));

	return msg.o.err;
}


int eraseChip(oid_t oid)
{
	msg_t msg;
	int res = 0;

	msg.type = mtDevCtl;
	msg.i.data = NULL;
	msg.i.size = 0;
	msg.o.data = NULL;
	msg.oid = oid;
	msg.o.size = 0;

	flash_i_devctl_t *idevctl = (flash_i_devctl_t *)msg.i.raw;
	idevctl->type = flashdrv_devctl_Erase;
	idevctl->erase.type = flashdrv_devctl_eraseChip;

	res = msgSend(oid.port, &msg);

	if (res != 0) {
		LOG_ERROR("Cannot send mtDevCtl (eraseSector) msg %d\n", res);
		return -1;
	}

	if (msg.o.err < 0)
		LOG_ERROR("Cannot erase sector, err: (%s).", strerror(msg.o.err));

	return msg.o.err;
}


int setSPI(oid_t oid, SPIMode_t mode)
{
	msg_t msg;

	int res = 0;

	msg.type = mtDevCtl;
	msg.i.data = NULL;
	msg.i.size = 0;
	msg.o.data = NULL;
	msg.oid = oid;
	msg.o.size = 0;

	flash_i_devctl_t *idevctl = (flash_i_devctl_t *)msg.i.raw;
	idevctl->type = flashdrv_devctl_SPIMode;
	idevctl->spi.mode = mode;

	res = msgSend(oid.port, &msg);

	if (res != 0) {
		LOG_ERROR("Cannot send mtDevCtl (setSPI) msg %d\n", res);
		return -1;
	}

	if (msg.o.err < 0)
		LOG_ERROR("Cannot set SPI mode, err: (%s).", strerror(msg.o.err));

	return msg.o.err;
}


int readFromFlash(oid_t oid, off_t offs, void *data, size_t size)
{
	msg_t msg;
	memset(&msg, 0, sizeof(msg));

	msg.type = mtRead;
	msg.oid = oid;
	msg.i.io.offs = offs;
	msg.o.data = data;
	msg.o.size = size;

	if (msgSend(oid.port, &msg) != 0) {
		LOG_ERROR("Cannot send mtRead msg");
		return -1;
	}

	return msg.o.err;
}


int getAttrFlash(oid_t oid, int type, long long *val)
{
	msg_t msg;
	memset(&msg, 0, sizeof(msg));

	msg.type = mtGetAttr;
	msg.oid = oid;
	msg.i.attr.type = type;

	if (msgSend(oid.port, &msg) != 0) {
		LOG_ERROR("Cannot send mtGetAttr msg");
		return -1;
	}

	if (msg.o.err == 0) {
		*val = msg.o.attr.val;
	}

	return msg.o.err;
}


int erase_write_read_print(oid_t oid, const off_t testAddr, const size_t testSize, const size_t sectorSize,
		const uint8_t checkPattern, const char *part_path)
{
	LOG_ERROR("test thread running: pid=%d, tid=%d\n", getpid(), gettid());

	trace_ctx_t traceCtx;
	trace_init(&traceCtx, true);
	trace_start(&traceCtx);

	uint8_t txBuff[testSize];
	uint8_t rxBuff[testSize];

	int res = 0;

	while (lookup(part_path, NULL, &oid) < 0) {
		usleep(10000);
	}

	lookup(part_path, NULL, &oid);
	LOG_INFO("LOOKUP %s -> port=%u, id=%ju", part_path, oid.port, (uintmax_t)oid.id);

	long long partSize = 0;
	if (getAttrFlash(oid, atSize, &partSize) < 0 || partSize <= 0) {
		LOG_ERROR("Failed to get partition size for %s!", part_path);
		return -1;
	}

	LOG_INFO("Partition %s verified: oid.id=%ju, size=0x%llx (%lld MB)",
			part_path, (uintmax_t)oid.id, partSize, partSize / (1024 * 1024));

	off_t sectorAddr = testAddr - (testAddr % sectorSize);
	if (eraseSector(oid, sectorAddr, sectorSize) < 0) {
		LOG_ERROR("Failed to erase sector at 0x%lx", (unsigned long)sectorAddr);
		return -1;
	}

	memset(rxBuff, 0, testSize);
	if (readFromFlash(oid, testAddr, rxBuff, testSize) != (int)testSize) {
		LOG_ERROR("Failed to read flash");
		return -1;
	}

	LOG_INFO("Read %zu bytes from address 0x%lx:\n", testSize, (unsigned long)testAddr);
	for (size_t i = 0; i < testSize; i++) {
		printf("%02X ", rxBuff[i]);
		if ((i + 1) % 16 == 0) {
			printf("\n");
		}
	}
	printf("\n");

	memset(txBuff, checkPattern, testSize);
	if (writeToFlash(oid, testAddr, txBuff, testSize) != (int)testSize) {
		LOG_ERROR("Failed to write flash");
		return -1;
	}

	int count_fail = 0;
	int count_success = 0;
	for (int i = 0; i < 10; i++) {
		memset(rxBuff, 0, testSize);
		if (readFromFlash(oid, testAddr, rxBuff, testSize) != (int)testSize) {
			LOG_ERROR("Failed to read flash ");
			return -1;
		}

		LOG_INFO("Read %zu bytes from address 0x%lx:\n", testSize, (unsigned long)testAddr);
		for (size_t i = 0; i < testSize; i++) {
			printf("%02X ", rxBuff[i]);
			if ((i + 1) % 16 == 0) {
				printf("\n");
			}
		}
		printf("\n");

		if (memcmp(txBuff, rxBuff, testSize) != 0) {
			count_fail++;
			printf("Data verification failed %d times\n", count_fail);
			// return -1;
		}
		else {
			count_success++;
			printf("Data verification succeeded %d times\n", count_success);
			// return 1;
		}
	}

	trace_stopAndGather(&traceCtx, 65536, "/var/trace_spw");

	static const char *const traceFiles[] = {
		"/var/trace_spw/channel_meta0",
		"/var/trace_spw/channel_meta1",
		"/var/trace_spw/channel_event0",
		"/var/trace_spw/channel_event1"
	};

	for (size_t fi = 0; fi < sizeof(traceFiles) / sizeof(traceFiles[0]); fi++) {
		FILE *f = fopen(traceFiles[fi], "rb");
		if (f == NULL) {
			continue;
		}

		fseek(f, 0, SEEK_END);
		long sz = ftell(f);
		fseek(f, 0, SEEK_SET);

		if (sz > 0) {
			void *dumpBuf = malloc(sz);
			if (dumpBuf != NULL) {
				fread(dumpBuf, 1, sz, f);
				uintptr_t paddr = va2pa(dumpBuf);
				printf("\n[GRMON DUMP READY] %s | addr: 0x%" PRIxPTR " | size: %ld\n",
						traceFiles[fi], paddr, sz);
			}
		}
		fclose(f);
	}

	if (count_success == 10) {
		res = 1;
	}
	else {
		res = -1;
	}

	return res;
}


int erase_write_read_print_seq(oid_t oid, const off_t testAddr, const size_t testSize, const size_t sectorSize,
		const char *part_path)
{
	uint8_t txBuff[testSize];
	uint8_t rxBuff[testSize];

	int res = 0;

	for (size_t i = 0; i < testSize; i++) {
		txBuff[i] = (uint8_t)(i);
	}

	while (lookup(part_path, NULL, &oid) < 0) {
		usleep(10000);
	}

	lookup(part_path, NULL, &oid);
	LOG_INFO("LOOKUP %s -> port=%u, id=%ju", part_path, oid.port, (uintmax_t)oid.id);

	long long partSize = 0;
	if (getAttrFlash(oid, atSize, &partSize) < 0 || partSize <= 0) {
		LOG_ERROR("Failed to get partition size for %s!", part_path);
		return -1;
	}

	LOG_INFO("Partition %s verified: oid.id=%ju, size=0x%llx (%lld MB)",
			part_path, (uintmax_t)oid.id, partSize, partSize / (1024 * 1024));

	off_t sectorAddr = testAddr - (testAddr % sectorSize);
	if (eraseSector(oid, sectorAddr, sectorSize) < 0) {
		LOG_ERROR("Failed to erase sector at 0x%lx", (unsigned long)sectorAddr);
		return -1;
	}

	memset(rxBuff, 0, testSize);
	if (readFromFlash(oid, testAddr, rxBuff, testSize) != (int)testSize) {
		LOG_ERROR("Failed to read flash after erase");
		return -1;
	}

	LOG_INFO("Read %zu bytes after erase from address 0x%lx:\n", testSize, (unsigned long)testAddr);
	for (size_t i = 0; i < testSize; i++) {
		printf("%02X ", rxBuff[i]);
		if ((i + 1) % 16 == 0) {
			printf("\n");
		}
	}
	printf("\n");

	if (writeToFlash(oid, testAddr, txBuff, testSize) != (int)testSize) {
		LOG_ERROR("Failed to write flash");
		return -1;
	}

	int count_fail = 0;
	int count_success = 0;

	for (int loop = 0; loop < 10; loop++) {
		memset(rxBuff, 0, testSize);
		if (readFromFlash(oid, testAddr, rxBuff, testSize) != (int)testSize) {
			LOG_ERROR("Failed to read flash during verify loop %d", loop);
			return -1;
		}

		LOG_INFO("Verify loop %d: Read %zu bytes from address 0x%lx:\n", loop + 1, testSize, (unsigned long)testAddr);
		for (size_t i = 0; i < testSize; i++) {
			printf("%02X ", rxBuff[i]);
			if ((i + 1) % 16 == 0) {
				printf("\n");
			}
		}
		printf("\n");

		if (memcmp(txBuff, rxBuff, testSize) != 0) {
			count_fail++;
			printf("Data verification failed %d times\n", count_fail);
		}
		else {
			count_success++;
			printf("Data verification succeeded %d times\n", count_success);
		}
	}

	if (count_success == 10) {
		res = 1;
	}
	else {
		res = -1;
	}

	return res;
}


int run_write_test_mode(oid_t oid, SPIMode_t mode, const char *modeName, const uint8_t *txBuff, uint8_t *rxBuff)
{
	const off_t testAddr = 0x40000;

	if (setSPI(oid, mode) < 0) {
		LOG_ERROR("Failed to set %s mode", modeName);
		return -1;
	}

	LOG_INFO("[%s] Erasing sector range at 0x%lx...", modeName, (unsigned long)testAddr);
	for (off_t offset = 0; offset < BENCH_BUF_SIZE; offset += SECTOR_SIZE) {
		if (eraseSector(oid, testAddr + offset, SECTOR_SIZE) < 0) {
			LOG_ERROR("[%s] Erase failed at offset 0x%lx", modeName, (unsigned long)(testAddr + offset));
			return -1;
		}
	}

	LOG_INFO("[%s] Writing %d MB...", modeName, BENCH_BUF_SIZE / (1024 * 1024));
	uint64_t tStart = get_time_us();

	for (off_t offset = 0; offset < BENCH_BUF_SIZE; offset += PAGE_SIZE) {
		if (writeToFlash(oid, testAddr + offset, txBuff + offset, PAGE_SIZE) != PAGE_SIZE) {
			LOG_ERROR("[%s] Write failed at offset 0x%lx", modeName, (unsigned long)(testAddr + offset));
			return -1;
		}
	}

	uint64_t tEnd = get_time_us();
	uint64_t timeUs = tEnd - tStart;

	double speedKB = (timeUs > 0) ? ((double)BENCH_BUF_SIZE * 1000.0) / (double)timeUs : 0.0;

	LOG_INFO("[%s] Write Time: %6llu us | Speed: %6.2f KB/s",
			modeName, (unsigned long long)timeUs, speedKB);

	memset(rxBuff, 0, BENCH_BUF_SIZE);

	for (off_t offset = 0; offset < BENCH_BUF_SIZE; offset += PAGE_SIZE) {
		if (readFromFlash(oid, testAddr + offset, rxBuff + offset, PAGE_SIZE) != PAGE_SIZE) {
			LOG_ERROR("[%s] Read-back failed at offset 0x%lx", modeName, (unsigned long)(testAddr + offset));
			return -1;
		}
	}

	if (memcmp(txBuff, rxBuff, BENCH_BUF_SIZE) != 0) {
		for (size_t i = 0; i < BENCH_BUF_SIZE; i++) {
			if (txBuff[i] != rxBuff[i]) {
				LOG_ERROR("[%s] Mismatch at offset +0x%zx: Expected 0x%02X, got 0x%02X",
						modeName, i, txBuff[i], rxBuff[i]);

				off_t pageOffset = i & ~(PAGE_SIZE - 1);

				if (readFromFlash(oid, testAddr + pageOffset, rxBuff + pageOffset, PAGE_SIZE) == PAGE_SIZE) {
					if (txBuff[i] != rxBuff[i]) {
						LOG_ERROR("[%s] Retry failed: Mismatched again at +0x%zx (Expected 0x%02X, got 0x%02X)",
								modeName, i, txBuff[i], rxBuff[i]);
					}
					else {
						LOG_ERROR("[%s] Retry succeeded at +0x%zx! Second read was correct.", modeName, i);
					}
				}
				else {
					LOG_ERROR("[%s] Retry read operation failed at offset 0x%lx",
							modeName, (unsigned long)(testAddr + pageOffset));
				}

				break;
			}
		}
		LOG_ERROR("[%s] DATA VERIFICATION FAILED (data corrupt)", modeName);
		return -1;
	}

	LOG_INFO("[%s] Data verified successfully!", modeName);
	return 0;
}
