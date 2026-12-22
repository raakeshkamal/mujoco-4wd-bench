#include "imu.h"

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>

#ifdef CONFIG_SHELL
#include <zephyr/shell/shell.h>
#endif

#define IMU_RAW_PAYLOAD_SIZE 18U
#define IMU_QUATERNION_PAYLOAD_SIZE 16U
#define IMU_EULER_PAYLOAD_SIZE 12U

static K_MUTEX_DEFINE(imu_lock);
static struct imu_stats stats;
static bool sequence_valid;
static uint32_t sequence_last;
static uint32_t sequence_next;
static uint32_t sequence_lost;
static uint32_t sequence_duplicates;
static uint32_t sequence_out_of_order;

static int payload_size(uint8_t function)
{
	switch (function) {
	case IMU_FUNCTION_RAW:
		return IMU_RAW_PAYLOAD_SIZE;
	case IMU_FUNCTION_QUATERNION:
		return IMU_QUATERNION_PAYLOAD_SIZE;
	case IMU_FUNCTION_EULER:
		return IMU_EULER_PAYLOAD_SIZE;
	default:
		return -1;
	}
}

static float read_le_float(const uint8_t *bytes)
{
	uint32_t bits = sys_get_le32(bytes);
	float value;

	memcpy(&value, &bits, sizeof(value));
	return value;
}

static int reject_invalid(void)
{
	k_mutex_lock(&imu_lock, K_FOREVER);
	stats.invalid_packets++;
	k_mutex_unlock(&imu_lock);
	return -EINVAL;
}

void imu_init(void)
{
	imu_reset_stats();
}

void imu_reset_stats(void)
{
	k_mutex_lock(&imu_lock, K_FOREVER);
	memset(&stats, 0, sizeof(stats));
	sequence_valid = false;
	sequence_last = 0;
	sequence_next = 0;
	sequence_lost = 0;
	sequence_duplicates = 0;
	sequence_out_of_order = 0;
	k_mutex_unlock(&imu_lock);
}

int imu_handle_packet(const uint8_t *packet, size_t length)
{
	uint32_t sequence;
	uint8_t function;
	const uint8_t *payload;
	int expected;
	int result = 0;

	if (packet == NULL || length < 6U) {
		return reject_invalid();
	}
	if (packet[4] != IMU_PACK_TYPE) {
		return reject_invalid();
	}
	function = packet[5];
	expected = payload_size(function);
	if (expected < 0 || (size_t)expected != length - 6U) {
		return reject_invalid();
	}
	payload = packet + 6;

	k_mutex_lock(&imu_lock, K_FOREVER);

	/* Same sequence rules as the seven-byte encoder stream. */
	sequence = sys_get_be32(packet);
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
		k_mutex_unlock(&imu_lock);
		return result;
	}

	switch (function) {
	case IMU_FUNCTION_RAW:
		for (int i = 0; i < 3; i++) {
			int16_t accel = (int16_t)sys_get_le16(payload + 2 * i);
			int16_t gyro = (int16_t)sys_get_le16(payload + 6 + 2 * i);
			int16_t mag = (int16_t)sys_get_le16(payload + 12 + 2 * i);

			stats.accel_raw[i] = accel;
			stats.gyro_raw[i] = gyro;
			stats.mag_raw[i] = mag;
			stats.accel_g[i] = (float)accel * IMU_ACCEL_FULL_SCALE_G / 32767.0f;
			stats.gyro_dps[i] = (float)gyro * IMU_GYRO_FULL_SCALE_DPS / 32767.0f;
		}
		stats.raw_frames++;
		stats.has_raw = true;
		break;
	case IMU_FUNCTION_QUATERNION:
		for (int i = 0; i < 4; i++) {
			stats.quaternion_wxyz[i] = read_le_float(payload + 4 * i);
		}
		stats.quaternion_frames++;
		stats.has_quaternion = true;
		break;
	case IMU_FUNCTION_EULER:
		for (int i = 0; i < 3; i++) {
			stats.euler_rad[i] = read_le_float(payload + 4 * i);
		}
		stats.euler_frames++;
		stats.has_euler = true;
		break;
	default:
		break;
	}
	stats.packets++;
	k_mutex_unlock(&imu_lock);
	return 0;
}

void imu_get_stats(struct imu_stats *out)
{
	if (out == NULL) {
		return;
	}
	k_mutex_lock(&imu_lock, K_FOREVER);
	*out = stats;
	k_mutex_unlock(&imu_lock);
}

void imu_get_sequence_stats(struct imu_sequence_stats *out)
{
	if (out == NULL) {
		return;
	}
	k_mutex_lock(&imu_lock, K_FOREVER);
	out->valid = sequence_valid;
	out->last_sequence = sequence_last;
	out->next_sequence = sequence_next;
	out->lost_packets = sequence_lost;
	out->duplicate_packets = sequence_duplicates;
	out->out_of_order_packets = sequence_out_of_order;
	k_mutex_unlock(&imu_lock);
}

long imu_invalid_packets(void)
{
	long invalid;

	k_mutex_lock(&imu_lock, K_FOREVER);
	invalid = (long)stats.invalid_packets;
	k_mutex_unlock(&imu_lock);
	return invalid;
}

#ifdef CONFIG_SHELL
static int scale_int(float value, float scale)
{
	float scaled = value * scale;

	return (int)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

static int cmd_imu_stats(const struct shell *shell, size_t argc, char **argv)
{
	struct imu_stats current;
	struct imu_sequence_stats sequence;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	imu_get_stats(&current);
	imu_get_sequence_stats(&sequence);

	shell_print(shell, "frames packets=%u raw=%u quat=%u euler=%u invalid=%u",
		    current.packets, current.raw_frames, current.quaternion_frames,
		    current.euler_frames, current.invalid_packets);
	shell_print(shell, "sequence valid=%u last=%u next=%u lost=%u duplicate=%u out_of_order=%u",
		    sequence.valid, sequence.last_sequence, sequence.next_sequence,
		    sequence.lost_packets, sequence.duplicate_packets,
		    sequence.out_of_order_packets);

	if (current.has_raw) {
		shell_print(shell, "raw accel_mg x=%d y=%d z=%d gyro_cdps x=%d y=%d z=%d",
			    scale_int(current.accel_g[0], 1000.0f),
			    scale_int(current.accel_g[1], 1000.0f),
			    scale_int(current.accel_g[2], 1000.0f),
			    scale_int(current.gyro_dps[0], 100.0f),
			    scale_int(current.gyro_dps[1], 100.0f),
			    scale_int(current.gyro_dps[2], 100.0f));
	} else {
		shell_print(shell, "raw no data");
	}
	if (current.has_quaternion) {
		shell_print(shell, "quat_milli w=%d x=%d y=%d z=%d",
			    scale_int(current.quaternion_wxyz[0], 1000.0f),
			    scale_int(current.quaternion_wxyz[1], 1000.0f),
			    scale_int(current.quaternion_wxyz[2], 1000.0f),
			    scale_int(current.quaternion_wxyz[3], 1000.0f));
	} else {
		shell_print(shell, "quat no data");
	}
	if (current.has_euler) {
		shell_print(shell, "euler_mrad roll=%d pitch=%d yaw=%d",
			    scale_int(current.euler_rad[0], 1000.0f),
			    scale_int(current.euler_rad[1], 1000.0f),
			    scale_int(current.euler_rad[2], 1000.0f));
	} else {
		shell_print(shell, "euler no data");
	}
	return 0;
}

static int cmd_imu_reset(const struct shell *shell, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	imu_reset_stats();
	shell_print(shell, "IMU statistics reset");
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(imu_subcommands,
	SHELL_CMD(stats, NULL, "Show decoded IMU statistics and latest values", cmd_imu_stats),
	SHELL_CMD(reset, NULL, "Reset IMU statistics and sequence state", cmd_imu_reset),
	SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(imu, &imu_subcommands, "Simulated Yahboom IMU commands", NULL);
#endif
