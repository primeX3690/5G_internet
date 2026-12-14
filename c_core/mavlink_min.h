/* Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
 * Minimal MAVLink v1/v2 codec for the few messages the edge daemon needs (no heap, no generated headers). */
#ifndef NTN_MAVLINK_MIN_H
#define NTN_MAVLINK_MIN_H
#include <stddef.h>
#include <stdint.h>

enum { MAVMIN_HEARTBEAT = 0, MAVMIN_GPS_RAW_INT = 24, MAVMIN_GLOBAL_POSITION_INT = 33, MAVMIN_STATUSTEXT = 253 };
typedef struct { uint32_t msgid; uint8_t sysid, compid, len; uint8_t payload[255]; } mavmin_msg_t;
typedef struct { uint8_t buf[280]; size_t n; uint32_t bad_crc; } mavmin_parser_t;

/* Feed one byte; returns 1 when `out` holds a CRC-checked message of a known type. */
int    mavmin_parse(mavmin_parser_t *p, uint8_t byte, mavmin_msg_t *out);
size_t mavmin_heartbeat(uint8_t *frame, uint8_t seq, uint8_t sysid);
size_t mavmin_statustext(uint8_t *frame, uint8_t seq, uint8_t sysid, uint8_t severity, const char *text);
#endif
