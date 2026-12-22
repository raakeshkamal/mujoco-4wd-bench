#include <errno.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "encoder.h"

static void put_u32_be(uint8_t *packet, uint32_t value)
{
	packet[0] = value >> 24;
	packet[1] = value >> 16;
	packet[2] = value >> 8;
	packet[3] = value;
}

static void make_tick(uint8_t *packet, uint32_t sequence, uint8_t wheel,
		      uint8_t direction)
{
	memset(packet, 0, ENCODER_PACKET_SIZE);
	put_u32_be(packet, sequence);
	packet[4] = ENCODER_PACK_TYPE_TICK;
	packet[5] = wheel;
	packet[6] = direction;
}

static void make_reset(uint8_t *packet, uint32_t sequence)
{
	memset(packet, 0, ENCODER_PACKET_SIZE);
	put_u32_be(packet, sequence);
	packet[4] = ENCODER_PACK_TYPE_RESET;
}

static void *test_setup(void)
{
	encoder_init();
	return NULL;
}

static void test_before(void *fixture)
{
	ARG_UNUSED(fixture);
	encoder_reset_stats();
}

ZTEST(encoder_parser, test_malformed_packets)
{
	uint8_t packet[ENCODER_PACKET_SIZE] = {0};

	zassert_equal(encoder_handle_packet(NULL, 0), -EINVAL, NULL);
	zassert_equal(encoder_handle_packet(packet, 2), -EINVAL, NULL);
	make_tick(packet, 1, 4, 1);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), -EINVAL, NULL);
	make_tick(packet, 1, 0, 0);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), -EINVAL, NULL);
	zassert_equal(encoder_invalid_packets(), 4, NULL);
}

ZTEST(encoder_parser, test_sequence_gap_duplicate_and_old_packet)
{
	uint8_t packet[ENCODER_PACKET_SIZE];
	struct encoder_sequence_stats sequence;
	struct encoder_stats wheel;

	make_tick(packet, 1, ENCODER_FL, 1);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), 0, NULL);
	make_tick(packet, 4, ENCODER_FR, 0xff);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), 0, NULL);
	encoder_get_sequence_stats(&sequence);
	zassert_equal(sequence.lost_packets, 2, "missing sequences 2 and 3");
	zassert_equal(sequence.next_sequence, 5, NULL);

	/* Repeating sequence 4 is a duplicate and must not add another tick. */
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), -EALREADY, NULL);
	make_tick(packet, 2, ENCODER_RL, 1);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), -EPROTO, NULL);
	encoder_get_sequence_stats(&sequence);
	zassert_equal(sequence.duplicate_packets, 1, NULL);
	zassert_equal(sequence.out_of_order_packets, 1, NULL);
	encoder_get_stats(ENCODER_FR, &wheel);
	zassert_equal(wheel.received, 1, NULL);
	zassert_equal(wheel.net_ticks, -1, NULL);
}

ZTEST(encoder_parser, test_reset_clears_all_run_statistics)
{
	uint8_t packet[ENCODER_PACKET_SIZE];
	struct encoder_stats wheel;
	struct encoder_sequence_stats sequence;

	make_tick(packet, 1, ENCODER_FL, 1);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), 0, NULL);
	make_tick(packet, 8, ENCODER_FL, 1);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), 0, NULL);
	make_reset(packet, 0);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), 0, NULL);
	/* Let consumers process the semaphore-reset wakeups before checking. */
	k_sleep(K_MSEC(20));

	encoder_get_stats(ENCODER_FL, &wheel);
	zassert_equal(wheel.direction, 0, NULL);
	zassert_equal(wheel.net_ticks, 0, NULL);
	zassert_equal(wheel.received, 0, NULL);
	zassert_equal(wheel.handled, 0, NULL);
	zassert_equal(wheel.pending, 0, NULL);
	encoder_get_sequence_stats(&sequence);
	zassert_true(sequence.valid, NULL);
	zassert_equal(sequence.last_sequence, 0, NULL);
	zassert_equal(sequence.next_sequence, 1, NULL);
	zassert_equal(sequence.lost_packets, 0, NULL);
	zassert_equal(sequence.duplicate_packets, 0, NULL);
	zassert_equal(sequence.out_of_order_packets, 0, NULL);
	zassert_equal(sequence.reset_packets, 1, NULL);
	zassert_equal(encoder_invalid_packets(), 0, NULL);

	/* The first tick after reset is sequence 1 and is accepted. */
	make_tick(packet, 1, ENCODER_RR, 0xff);
	zassert_equal(encoder_handle_packet(packet, sizeof(packet)), 0, NULL);
	encoder_get_stats(ENCODER_RR, &wheel);
	zassert_equal(wheel.received, 1, NULL);
	zassert_equal(wheel.net_ticks, -1, NULL);
}

ZTEST_SUITE(encoder_parser, NULL, test_setup, test_before, NULL, NULL);
