#include "lidar.h"

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#ifdef CONFIG_SHELL
#include <zephyr/shell/shell.h>
#endif

static K_MUTEX_DEFINE(lidar_lock);
static struct lidar_stats stats;
static bool sequence_valid;
static uint32_t sequence_last;
static uint32_t sequence_next;
static uint32_t sequence_lost;
static uint32_t sequence_duplicates;
static uint32_t sequence_out_of_order;
static struct lidar_point last_points[LIDAR_MAX_LSN];
static uint8_t last_point_count;

static int reject_packet(bool checksum_failure)
{
	k_mutex_lock(&lidar_lock, K_FOREVER);
	stats.invalid_packets++;
	if (checksum_failure) {
		stats.checksum_failures++;
	}
	k_mutex_unlock(&lidar_lock);
	return -EINVAL;
}

void lidar_init(void)
{
	lidar_reset_stats();
}

void lidar_reset_stats(void)
{
	k_mutex_lock(&lidar_lock, K_FOREVER);
	memset(&stats, 0, sizeof(stats));
	memset(last_points, 0, sizeof(last_points));
	last_point_count = 0;
	sequence_valid = false;
	sequence_last = 0;
	sequence_next = 0;
	sequence_lost = 0;
	sequence_duplicates = 0;
	sequence_out_of_order = 0;
	k_mutex_unlock(&lidar_lock);
}

static uint16_t compute_checksum(uint8_t ct, uint8_t lsn, uint16_t fsa_raw,
				 uint16_t lsa_raw, const uint8_t *samples)
{
	uint16_t acc = 0x55AAU ^ (uint16_t)(((uint16_t)lsn << 8) | ct) ^
		       fsa_raw ^ lsa_raw;

	for (uint32_t i = 0; i < lsn; i++) {
		const uint8_t *sample = samples + 3U * i;

		acc ^= sample[0];
		acc ^= (uint16_t)(((uint16_t)sample[2] << 8) | sample[1]);
	}
	return acc;
}

int lidar_handle_packet(const uint8_t *packet, size_t length)
{
	const uint8_t *body;
	const uint8_t *samples;
	uint32_t sequence;
	uint8_t ct;
	uint8_t lsn;
	uint16_t fsa_raw;
	uint16_t lsa_raw;
	uint16_t checksum;
	int result = 0;

	if (packet == NULL || length < 5U + LIDAR_BODY_HEADER_SIZE + 3U) {
		return reject_packet(false);
	}
	if (packet[4] != LIDAR_PACK_TYPE) {
		return reject_packet(false);
	}
	body = packet + 5;
	if (body[0] != LIDAR_HEADER_0 || body[1] != LIDAR_HEADER_1) {
		return reject_packet(false);
	}
	ct = body[2];
	lsn = body[3];
	if (lsn == 0U) {
		return reject_packet(false);
	}
	if (length != 5U + LIDAR_BODY_HEADER_SIZE + 3U * (size_t)lsn) {
		return reject_packet(false);
	}
	fsa_raw = sys_get_le16(body + 4);
	lsa_raw = sys_get_le16(body + 6);
	checksum = sys_get_le16(body + 8);
	samples = body + LIDAR_BODY_HEADER_SIZE;
	if (compute_checksum(ct, lsn, fsa_raw, lsa_raw, samples) != checksum) {
		return reject_packet(true);
	}
	sequence = sys_get_be32(packet);

	k_mutex_lock(&lidar_lock, K_FOREVER);

	/* Same sequence rules as the seven-byte encoder stream. */
	if (!sequence_valid) {
		sequence_valid = true;
		sequence_last = sequence;
		sequence_next = sequence + 1U;
	} else {
		int32_t difference = (int32_t)(sequence - sequence_next);

		if (difference == 0) {
			sequence_last = sequence;
			sequence_next = sequence + 1U;
		} else if (difference > 0) {
			sequence_lost += (uint32_t)difference;
			sequence_last = sequence;
			sequence_next = sequence + 1U;
		} else if (sequence == sequence_last) {
			sequence_duplicates++;
			result = -EALREADY;
		} else {
			sequence_out_of_order++;
			result = -EPROTO;
		}
	}

	if (result != 0) {
		k_mutex_unlock(&lidar_lock);
		return result;
	}

	float angle0 = (float)(fsa_raw >> 1) / 64.0f;
	float angle1 = (float)(lsa_raw >> 1) / 64.0f;
	float span = angle1 - angle0;

	if (span < 0.0f) {
		span += 360.0f;
	}

	stats.packets++;
	stats.samples += lsn;
	if ((ct & 0x01U) != 0U) {
		stats.laps++;
	}
	for (uint32_t k = 0; k < lsn; k++) {
		const uint8_t *sample = samples + 3U * k;
		uint8_t intensity = sample[0];
		uint8_t dlow = sample[1];
		uint8_t dhigh = sample[2];
		uint16_t distance_mm =
			(uint16_t)(((uint16_t)dhigh << 6) | (dlow >> 2));
		uint8_t flag = dlow & 0x03U;
		float angle = angle0;

		if (lsn > 1U) {
			angle = angle0 + span * (float)k / (float)(lsn - 1U);
		}
		if (angle >= 360.0f) {
			angle -= 360.0f;
		}

		last_points[k].angle_deg = angle;
		last_points[k].distance_mm = distance_mm;
		last_points[k].intensity = intensity;
		last_points[k].flag = flag;

		if (distance_mm == 0U) {
			stats.zero_returns++;
		} else {
			stats.valid_returns++;
			if (stats.min_distance_mm == 0U ||
			    distance_mm < stats.min_distance_mm) {
				stats.min_distance_mm = distance_mm;
			}
			if (distance_mm > stats.max_distance_mm) {
				stats.max_distance_mm = distance_mm;
			}
		}
		if (flag != 0U) {
			stats.nonzero_flags++;
		}
	}
	last_point_count = lsn;
	stats.last.valid = true;
	stats.last.sequence = sequence;
	stats.last.ct = ct;
	stats.last.lsn = lsn;
	stats.last.fsa_raw = fsa_raw;
	stats.last.lsa_raw = lsa_raw;
	stats.last.checksum = checksum;
	stats.last.fsa_deg = angle0;
	stats.last.lsa_deg = angle1;

	k_mutex_unlock(&lidar_lock);
	return 0;
}

void lidar_get_stats(struct lidar_stats *out)
{
	if (out == NULL) {
		return;
	}
	k_mutex_lock(&lidar_lock, K_FOREVER);
	*out = stats;
	k_mutex_unlock(&lidar_lock);
}

void lidar_get_sequence_stats(struct lidar_sequence_stats *out)
{
	if (out == NULL) {
		return;
	}
	k_mutex_lock(&lidar_lock, K_FOREVER);
	out->valid = sequence_valid;
	out->last_sequence = sequence_last;
	out->next_sequence = sequence_next;
	out->lost_packets = sequence_lost;
	out->duplicate_packets = sequence_duplicates;
	out->out_of_order_packets = sequence_out_of_order;
	k_mutex_unlock(&lidar_lock);
}

long lidar_invalid_packets(void)
{
	long invalid;

	k_mutex_lock(&lidar_lock, K_FOREVER);
	invalid = (long)stats.invalid_packets;
	k_mutex_unlock(&lidar_lock);
	return invalid;
}

size_t lidar_get_last_points(struct lidar_point *points, size_t max_points)
{
	size_t count;

	if (points == NULL || max_points == 0U) {
		return 0;
	}
	k_mutex_lock(&lidar_lock, K_FOREVER);
	count = last_point_count;
	if (count > max_points) {
		count = max_points;
	}
	if (count > 0U) {
		memcpy(points, last_points, count * sizeof(*points));
	}
	k_mutex_unlock(&lidar_lock);
	return count;
}

#ifdef CONFIG_SHELL
static int scale_int(float value, float scale)
{
	float scaled = value * scale;

	return (int)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

static int cmd_lidar_stats(const struct shell *shell, size_t argc, char **argv)
{
	struct lidar_stats current;
	struct lidar_sequence_stats sequence;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	lidar_get_stats(&current);
	lidar_get_sequence_stats(&sequence);

	shell_print(shell, "packets=%u samples=%u laps=%u invalid=%u checksum_failures=%u",
		    current.packets, current.samples, current.laps,
		    current.invalid_packets, current.checksum_failures);
	shell_print(shell, "sequence valid=%u last=%u next=%u lost=%u duplicate=%u out_of_order=%u",
		    sequence.valid, sequence.last_sequence, sequence.next_sequence,
		    sequence.lost_packets, sequence.duplicate_packets,
		    sequence.out_of_order_packets);
	shell_print(shell, "returns valid=%u zero=%u nonzero_flags=%u range_mm min=%u max=%u",
		    current.valid_returns, current.zero_returns,
		    current.nonzero_flags, current.min_distance_mm,
		    current.max_distance_mm);
	if (current.last.valid) {
		shell_print(shell, "last seq=%u ct=0x%x lsn=%u fsa_cdeg=%d lsa_cdeg=%d checksum=0x%x",
			    current.last.sequence, current.last.ct, current.last.lsn,
			    scale_int(current.last.fsa_deg, 100.0f),
			    scale_int(current.last.lsa_deg, 100.0f),
			    current.last.checksum);
	} else {
		shell_print(shell, "last no packet");
	}
	return 0;
}

static int cmd_lidar_latest(const struct shell *shell, size_t argc, char **argv)
{
	struct lidar_stats current;
	struct lidar_point points[8];
	size_t count;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	lidar_get_stats(&current);
	if (!current.last.valid) {
		shell_print(shell, "No lidar packet received yet");
		return 0;
	}
	count = lidar_get_last_points(points, ARRAY_SIZE(points));
	shell_print(shell, "seq=%u ct=0x%x lsn=%u fsa_cdeg=%d lsa_cdeg=%d",
		    current.last.sequence, current.last.ct, current.last.lsn,
		    scale_int(current.last.fsa_deg, 100.0f),
		    scale_int(current.last.lsa_deg, 100.0f));
	for (size_t i = 0; i < count; i++) {
		shell_print(shell, "p%u angle_cdeg=%d dist_mm=%u intensity=%u flag=%u",
			    (unsigned int)i, scale_int(points[i].angle_deg, 100.0f),
			    points[i].distance_mm, points[i].intensity,
			    points[i].flag);
	}
	if (current.last.lsn > count) {
		shell_print(shell, "... %u points in this packet",
			    current.last.lsn);
	}
	return 0;
}

static int cmd_lidar_reset(const struct shell *shell, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	lidar_reset_stats();
	shell_print(shell, "Lidar statistics reset");
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(lidar_subcommands,
	SHELL_CMD(stats, NULL, "Show decoded lidar statistics", cmd_lidar_stats),
	SHELL_CMD(latest, NULL, "Show the last decoded lidar packet", cmd_lidar_latest),
	SHELL_CMD(reset, NULL, "Reset lidar statistics and sequence state", cmd_lidar_reset),
	SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(lidar, &lidar_subcommands, "Simulated T-mini Plus lidar commands", NULL);
#endif
