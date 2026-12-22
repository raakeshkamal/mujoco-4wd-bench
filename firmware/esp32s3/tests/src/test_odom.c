#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "odom.h"

#define ODOM_PI 3.14159265358979323846
#define METERS_PER_TICK (2.0 * ODOM_PI * 0.0336 / 440.0)
#define TRACK_M 0.1252

static uint32_t get_u32_be(const uint8_t *bytes)
{
	return ((uint32_t)bytes[0] << 24) |
	       ((uint32_t)bytes[1] << 16) |
	       ((uint32_t)bytes[2] << 8) |
	       (uint32_t)bytes[3];
}

static int32_t get_i32_be(const uint8_t *bytes)
{
	return (int32_t)get_u32_be(bytes);
}

static void add_ticks(int wheel, int direction, int count)
{
	for (int i = 0; i < count; i++) {
		odom_on_tick(wheel, direction);
	}
}

ZTEST(odom, test_straight_drive_packet_layout)
{
	uint8_t packet[ODOM_PACKET_SIZE];

	odom_init();
	add_ticks(0, 1, 110);
	add_ticks(1, 1, 110);
	add_ticks(2, 1, 110);
	add_ticks(3, 1, 110);
	odom_update();

	zassert_equal(odom_build_packet(packet, sizeof(packet), 1234, 7, 3), 0, NULL);
	zassert_equal(get_u32_be(packet + 0), 0, NULL);
	zassert_equal(packet[4], ODOM_PACK_TYPE, NULL);
	zassert_equal(get_i32_be(packet + 5), 53, "110 ticks is 52.78 mm");
	zassert_equal(get_i32_be(packet + 9), 0, NULL);
	zassert_equal(get_i32_be(packet + 13), 0, NULL);
	zassert_equal(get_u32_be(packet + 17), 1234, NULL);
	zassert_equal(get_u32_be(packet + 21), 7, NULL);
	zassert_equal(get_u32_be(packet + 25), 3, NULL);

	zassert_equal(odom_build_packet(packet, sizeof(packet), 0, 0, 0), 0, NULL);
	zassert_equal(get_u32_be(packet + 0), 1, NULL);
	zassert_equal(odom_build_packet(packet, sizeof(packet) - 1, 0, 0, 0), -EINVAL, NULL);
	zassert_equal(odom_build_packet(NULL, sizeof(packet), 0, 0, 0), -EINVAL, NULL);
}

ZTEST(odom, test_turn_in_place_sets_heading)
{
	uint8_t packet[ODOM_PACKET_SIZE];
	double expected_mdeg =
		-(200.0 * METERS_PER_TICK / TRACK_M) * (180.0 * 1000.0 / ODOM_PI);

	odom_init();
	add_ticks(0, 1, 100);
	add_ticks(2, 1, 100);
	add_ticks(1, -1, 100);
	add_ticks(3, -1, 100);
	odom_update();
	zassert_equal(odom_build_packet(packet, sizeof(packet), 0, 0, 0), 0, NULL);
	zassert_equal(get_i32_be(packet + 5), 0, NULL);
	zassert_equal(get_i32_be(packet + 9), 0, NULL);
	zassert_within((double)get_i32_be(packet + 13), expected_mdeg, 2.0, NULL);
}

ZTEST(odom, test_ticks_accumulate_between_updates)
{
	uint8_t packet[ODOM_PACKET_SIZE];

	odom_init();
	add_ticks(0, 1, 20);
	add_ticks(1, 1, 20);
	add_ticks(2, 1, 20);
	add_ticks(3, 1, 20);
	odom_update();
	add_ticks(0, 1, 90);
	add_ticks(1, 1, 90);
	add_ticks(2, 1, 90);
	add_ticks(3, 1, 90);
	odom_update();
	zassert_equal(odom_build_packet(packet, sizeof(packet), 0, 0, 0), 0, NULL);
	zassert_equal(get_i32_be(packet + 5), 53, NULL);
}

ZTEST(odom, test_reset_clears_pose_and_pending_ticks)
{
	uint8_t packet[ODOM_PACKET_SIZE];

	odom_init();
	add_ticks(0, 1, 110);
	add_ticks(1, 1, 110);
	add_ticks(2, 1, 110);
	add_ticks(3, 1, 110);
	odom_update();
	odom_reset();
	odom_update();
	zassert_equal(odom_build_packet(packet, sizeof(packet), 0, 0, 0), 0, NULL);
	zassert_equal(get_i32_be(packet + 5), 0, NULL);
	zassert_equal(get_i32_be(packet + 9), 0, NULL);
	zassert_equal(get_i32_be(packet + 13), 0, NULL);

	/* New ticks after reset accumulate from the cleared pose. */
	add_ticks(0, 1, 110);
	add_ticks(1, 1, 110);
	add_ticks(2, 1, 110);
	add_ticks(3, 1, 110);
	odom_update();
	zassert_equal(odom_build_packet(packet, sizeof(packet), 0, 0, 0), 0, NULL);
	zassert_equal(get_i32_be(packet + 5), 53, NULL);

	/* Reset must drop ticks left pending from before the reset. */
	add_ticks(0, 1, 500);
	odom_reset();
	odom_update();
	zassert_equal(odom_build_packet(packet, sizeof(packet), 0, 0, 0), 0, NULL);
	zassert_equal(get_i32_be(packet + 5), 0, NULL);
}

ZTEST_SUITE(odom, NULL, NULL, NULL, NULL, NULL);
