#include "odom.h"

#include <errno.h>
#include <math.h>

#include <zephyr/kernel.h>

#ifdef CONFIG_SHELL
#include <zephyr/shell/shell.h>
#endif

#define ODOM_PI 3.14159265358979323846
#define ODOM_COUNTS_PER_REV 440.0
#define ODOM_WHEEL_RADIUS_M 0.0336
#define ODOM_TRACK_M 0.1252
#define ODOM_METERS_PER_TICK \
	(2.0 * ODOM_PI * ODOM_WHEEL_RADIUS_M / ODOM_COUNTS_PER_REV)

static K_MUTEX_DEFINE(odom_lock);
static double pose_x;
static double pose_y;
static double pose_yaw;
static int64_t pending_left_ticks;
static int64_t pending_right_ticks;
static uint32_t next_sequence;
static uint32_t packets_sent;
static uint32_t send_errors;

static int32_t round_to_i32(double value)
{
	return (int32_t)(value >= 0.0 ? value + 0.5 : value - 0.5);
}

static void put_u32_be(uint8_t *bytes, uint32_t value)
{
	bytes[0] = (uint8_t)(value >> 24);
	bytes[1] = (uint8_t)(value >> 16);
	bytes[2] = (uint8_t)(value >> 8);
	bytes[3] = (uint8_t)value;
}

void odom_init(void)
{
	k_mutex_lock(&odom_lock, K_FOREVER);
	pose_x = 0.0;
	pose_y = 0.0;
	pose_yaw = 0.0;
	pending_left_ticks = 0;
	pending_right_ticks = 0;
	next_sequence = 0;
	packets_sent = 0;
	send_errors = 0;
	k_mutex_unlock(&odom_lock);
}

void odom_reset(void)
{
	k_mutex_lock(&odom_lock, K_FOREVER);
	pose_x = 0.0;
	pose_y = 0.0;
	pose_yaw = 0.0;
	pending_left_ticks = 0;
	pending_right_ticks = 0;
	k_mutex_unlock(&odom_lock);
}

void odom_on_tick(int wheel, int direction)
{
	if (wheel < 0 || wheel >= 4 || (direction != 1 && direction != -1)) {
		return;
	}

	k_mutex_lock(&odom_lock, K_FOREVER);
	if (wheel == 0 || wheel == 2) {
		pending_left_ticks += direction;
	} else {
		pending_right_ticks += direction;
	}
	k_mutex_unlock(&odom_lock);
}

void odom_update(void)
{
	k_mutex_lock(&odom_lock, K_FOREVER);
	if (pending_left_ticks != 0 || pending_right_ticks != 0) {
		double left_ticks = 0.5 * (double)pending_left_ticks;
		double right_ticks = 0.5 * (double)pending_right_ticks;
		double left_m = left_ticks * ODOM_METERS_PER_TICK;
		double right_m = right_ticks * ODOM_METERS_PER_TICK;
		double distance = 0.5 * (left_m + right_m);
		double dyaw = (right_m - left_m) / ODOM_TRACK_M;
		double mid_yaw = pose_yaw + 0.5 * dyaw;

		pose_x += distance * cos(mid_yaw);
		pose_y += distance * sin(mid_yaw);
		pose_yaw += dyaw;
		while (pose_yaw > ODOM_PI) {
			pose_yaw -= 2.0 * ODOM_PI;
		}
		while (pose_yaw < -ODOM_PI) {
			pose_yaw += 2.0 * ODOM_PI;
		}
		pending_left_ticks = 0;
		pending_right_ticks = 0;
	}
	k_mutex_unlock(&odom_lock);
}

int odom_build_packet(uint8_t *packet, size_t length, uint32_t next_expected,
		      uint32_t lost_packets, uint32_t duplicate_packets)
{
	int32_t x_mm;
	int32_t y_mm;
	int32_t heading_mdeg;
	uint32_t sequence;

	if (packet == NULL || length != ODOM_PACKET_SIZE) {
		return -EINVAL;
	}

	k_mutex_lock(&odom_lock, K_FOREVER);
	x_mm = round_to_i32(pose_x * 1000.0);
	y_mm = round_to_i32(pose_y * 1000.0);
	heading_mdeg = round_to_i32(pose_yaw * (180.0 * 1000.0 / ODOM_PI));
	sequence = next_sequence;
	next_sequence++;
	k_mutex_unlock(&odom_lock);

	put_u32_be(packet + 0, sequence);
	packet[4] = ODOM_PACK_TYPE;
	put_u32_be(packet + 5, (uint32_t)x_mm);
	put_u32_be(packet + 9, (uint32_t)y_mm);
	put_u32_be(packet + 13, (uint32_t)heading_mdeg);
	put_u32_be(packet + 17, next_expected);
	put_u32_be(packet + 21, lost_packets);
	put_u32_be(packet + 25, duplicate_packets);
	return 0;
}

void odom_note_send(bool success)
{
	k_mutex_lock(&odom_lock, K_FOREVER);
	if (success) {
		packets_sent++;
	} else {
		send_errors++;
	}
	k_mutex_unlock(&odom_lock);
}

void odom_get_stats(struct odom_stats *stats)
{
	if (stats == NULL) {
		return;
	}

	k_mutex_lock(&odom_lock, K_FOREVER);
	stats->x_mm = round_to_i32(pose_x * 1000.0);
	stats->y_mm = round_to_i32(pose_y * 1000.0);
	stats->heading_mdeg = round_to_i32(pose_yaw * (180.0 * 1000.0 / ODOM_PI));
	stats->pending_left_ticks = pending_left_ticks;
	stats->pending_right_ticks = pending_right_ticks;
	stats->sequence = next_sequence;
	stats->packets_sent = packets_sent;
	stats->send_errors = send_errors;
	k_mutex_unlock(&odom_lock);
}

#ifdef CONFIG_SHELL
static int cmd_odom_stats(const struct shell *shell, size_t argc, char **argv)
{
	struct odom_stats stats;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	odom_get_stats(&stats);
	shell_print(shell, "pose x_mm=%d y_mm=%d heading_mdeg=%d",
		    stats.x_mm, stats.y_mm, stats.heading_mdeg);
	shell_print(shell, "pending left=%lld right=%lld",
		    (long long)stats.pending_left_ticks,
		    (long long)stats.pending_right_ticks);
	shell_print(shell, "odom next_sequence=%u sent=%u errors=%u",
		    stats.sequence, stats.packets_sent, stats.send_errors);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(odom_subcommands,
	SHELL_CMD(stats, NULL, "Show ESP32 odometry pose and counters", cmd_odom_stats),
	SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(odom, &odom_subcommands, "Odometry report commands", NULL);
#endif
