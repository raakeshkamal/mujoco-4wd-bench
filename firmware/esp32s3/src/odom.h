#ifndef UDP_ENCODER_ODOM_H
#define UDP_ENCODER_ODOM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ODOM_PACK_TYPE 0x03U
#define ODOM_PACKET_SIZE 29U

struct odom_stats {
	int32_t x_mm;
	int32_t y_mm;
	int32_t heading_mdeg;
	int64_t pending_left_ticks;
	int64_t pending_right_ticks;
	uint32_t sequence;
	uint32_t packets_sent;
	uint32_t send_errors;
};

/* Reset pose, pending ticks, sequence, and counters. */
void odom_init(void);

/* Clear the odometry pose and pending ticks for a new bench run. */
void odom_reset(void);

/* Accumulate one accepted wheel tick (0=FL, 1=FR, 2=RL, 3=RR). */
void odom_on_tick(int wheel, int direction);

/* Integrate pending ticks into the base pose. */
void odom_update(void);

/*
 * Encode one 29-byte type-0x03 odometry report.
 * Returns 0 on success or -EINVAL for a bad buffer.
 */
int odom_build_packet(uint8_t *packet, size_t length, uint32_t next_sequence,
		      uint32_t lost_packets, uint32_t duplicate_packets);

void odom_note_send(bool success);
void odom_get_stats(struct odom_stats *stats);

#endif
