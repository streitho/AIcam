#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAIX_COMM_TCP_PORT   5555

/* MaixCAM 2 / MaixPy v4 CommProtocol header & CRC16-IBM */
uint16_t maix_comm_crc16_ibm(const uint8_t *data, size_t len);

/* Encodes a MaixPy v4 CommProtocol frame:
 * [0xAA 0xCA 0xAC 0xBB] [len:u32le] [flags:u8] [cmd:u8] [body...] [crc16:u16le]
 * Returns total encoded frame size, or 0 on overflow. */
size_t maix_comm_encode(uint8_t flags, uint8_t cmd, const uint8_t *body, size_t body_len,
                        uint8_t *out_buf, size_t out_cap);

/* Start TCP:5555 CommProtocol server */
void maix_comm_start(void);

/* Broadcast a CommProtocol report frame to all connected TCP clients */
void maix_comm_report(uint8_t cmd, const uint8_t *body, size_t body_len);

/* Convenience telemetry reporters */
void maix_comm_report_text(uint8_t cmd, const char *text);

int maix_comm_client_count(void);

#ifdef __cplusplus
}
#endif
