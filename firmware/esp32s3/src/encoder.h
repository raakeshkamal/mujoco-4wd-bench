#ifndef UDP_ENCODER_ENCODER_H
#define UDP_ENCODER_ENCODER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ENCODER_PACK_TYPE_TICK 0x01
#define ENCODER_PACK_TYPE_RESET 0x02
#define ENCODER_PACKET_SIZE 7

enum encoder_wheel {
	ENCODER_FL = 0,
	ENCODER_FR = 1,
	ENCODER_RL = 2,
	ENCODER_RR = 3,
	ENCODER_WHEEL_COUNT = 4,
};

struct encoder_channel {
	struct k_sem sem;
	atomic_t direction;
	atomic_t net_ticks;
	atomic_t received;
	atomic_t handled;
};

struct encoder_stats {
	long direction;
	long net_ticks;
	long received;
	long handled;
	unsigned int pending;
};

struct encoder_sequence_stats {
	bool valid;
	uint32_t last_sequence;
	uint32_t next_sequence;
	uint32_t lost_packets;
	uint32_t duplicate_packets;
	uint32_t out_of_order_packets;
	uint32_t reset_packets;
};

/* Start the four semaphore consumer threads. Safe to call more than once. */
int encoder_init(void);

/* Apply one already validated wheel event. Intended for a future GPIO ISR. */
int encoder_handle_event(enum encoder_wheel wheel, int direction);

/*
 * Validate a seven-byte packet, track its global sequence, and apply new ticks.
 * Returns 0 for accepted packets and reset packets, -EINVAL for malformed
 * packets, -EALREADY for duplicates, and -EPROTO for old/out-of-order packets.
 */
int encoder_handle_packet(const uint8_t *packet, size_t length);

/* Clear wheel, semaphore, packet, and sequence statistics for a new run. */
void encoder_reset_stats(void);

int encoder_get_stats(enum encoder_wheel wheel, struct encoder_stats *stats);
void encoder_get_sequence_stats(struct encoder_sequence_stats *stats);
long encoder_invalid_packets(void);

#ifdef __cplusplus
}
#endif

#endif
