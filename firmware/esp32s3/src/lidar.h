#ifndef UDP_ENCODER_LIDAR_H
#define UDP_ENCODER_LIDAR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIDAR_PACK_TYPE 0x05U
#define LIDAR_HEADER_0 0xAAU
#define LIDAR_HEADER_1 0x55U
#define LIDAR_BODY_HEADER_SIZE 10U
#define LIDAR_MAX_LSN 255U

struct lidar_point {
	float angle_deg;
	uint16_t distance_mm;
	uint8_t intensity;
	uint8_t flag;
};

struct lidar_packet {
	bool valid;
	uint32_t sequence;
	uint8_t ct;
	uint8_t lsn;
	uint16_t fsa_raw;
	uint16_t lsa_raw;
	uint16_t checksum;
	float fsa_deg;
	float lsa_deg;
};

struct lidar_stats {
	uint32_t packets;
	uint32_t samples;
	uint32_t laps;
	uint32_t invalid_packets;
	uint32_t checksum_failures;
	uint32_t valid_returns;
	uint32_t zero_returns;
	uint32_t nonzero_flags;
	uint32_t min_distance_mm;
	uint32_t max_distance_mm;
	struct lidar_packet last;
};

struct lidar_sequence_stats {
	bool valid;
	uint32_t last_sequence;
	uint32_t next_sequence;
	uint32_t lost_packets;
	uint32_t duplicate_packets;
	uint32_t out_of_order_packets;
};

/* Clear statistics, sequence state, and the last decoded packet. */
void lidar_init(void);

/*
 * Decode one type-0x05 UDP datagram:
 * [sequence BE32][0x05][AA 55 CT LSN FSA LE LSA LE CS LE samples...].
 * Returns 0 when accepted, -EINVAL for malformed/checksum-failed packets,
 * -EALREADY for a duplicate sequence, and -EPROTO for an old sequence.
 */
int lidar_handle_packet(const uint8_t *packet, size_t length);

/* Clear counters, sequence state, and the last decoded packet. */
void lidar_reset_stats(void);

void lidar_get_stats(struct lidar_stats *stats);
void lidar_get_sequence_stats(struct lidar_sequence_stats *stats);
long lidar_invalid_packets(void);

/*
 * Copy decoded points of the last accepted packet into points[0..max_points).
 * Returns the number of points copied (0 when no valid packet is stored).
 */
size_t lidar_get_last_points(struct lidar_point *points, size_t max_points);

#ifdef __cplusplus
}
#endif

#endif
