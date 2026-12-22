#include <errno.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "imu.h"
#include "lidar.h"

static void put_u32_be(uint8_t *packet, uint32_t value)
{
	packet[0] = value >> 24;
	packet[1] = value >> 16;
	packet[2] = value >> 8;
	packet[3] = value;
}

static void put_u16_le(uint8_t *packet, uint16_t value)
{
	packet[0] = value;
	packet[1] = value >> 8;
}

static void put_float_le(uint8_t *packet, float value)
{
	uint32_t bits;

	memcpy(&bits, &value, sizeof(bits));
	packet[0] = bits;
	packet[1] = bits >> 8;
	packet[2] = bits >> 16;
	packet[3] = bits >> 24;
}

static size_t make_imu_raw(uint8_t *packet, uint32_t sequence,
			   const int16_t accel[3], const int16_t gyro[3],
			   const int16_t mag[3])
{
	put_u32_be(packet, sequence);
	packet[4] = IMU_PACK_TYPE;
	packet[5] = IMU_FUNCTION_RAW;
	for (int i = 0; i < 3; i++) {
		put_u16_le(packet + 6 + 2 * i, (uint16_t)accel[i]);
		put_u16_le(packet + 12 + 2 * i, (uint16_t)gyro[i]);
		put_u16_le(packet + 18 + 2 * i, (uint16_t)mag[i]);
	}
	return 24;
}

static size_t make_imu_quaternion(uint8_t *packet, uint32_t sequence,
				  const float quat[4])
{
	put_u32_be(packet, sequence);
	packet[4] = IMU_PACK_TYPE;
	packet[5] = IMU_FUNCTION_QUATERNION;
	for (int i = 0; i < 4; i++) {
		put_float_le(packet + 6 + 4 * i, quat[i]);
	}
	return 22;
}

static size_t make_imu_euler(uint8_t *packet, uint32_t sequence,
			     const float euler[3])
{
	put_u32_be(packet, sequence);
	packet[4] = IMU_PACK_TYPE;
	packet[5] = IMU_FUNCTION_EULER;
	for (int i = 0; i < 3; i++) {
		put_float_le(packet + 6 + 4 * i, euler[i]);
	}
	return 18;
}

static uint16_t angle_to_raw(float degrees)
{
	uint32_t quantized = (uint32_t)(degrees * 64.0f + 0.5f);

	return (uint16_t)((quantized << 1) | 1U);
}

static size_t make_lidar_packet(uint8_t *packet, uint32_t sequence, uint8_t ct,
				float fsa_deg, float lsa_deg,
				const uint16_t *distances,
				const uint8_t *intensities,
				const uint8_t *flags, uint8_t lsn)
{
	uint8_t *body = packet + 5;
	uint16_t fsa_raw = angle_to_raw(fsa_deg);
	uint16_t lsa_raw = angle_to_raw(lsa_deg);
	uint16_t acc;

	put_u32_be(packet, sequence);
	packet[4] = LIDAR_PACK_TYPE;
	body[0] = LIDAR_HEADER_0;
	body[1] = LIDAR_HEADER_1;
	body[2] = ct;
	body[3] = lsn;
	put_u16_le(body + 4, fsa_raw);
	put_u16_le(body + 6, lsa_raw);
	for (uint32_t i = 0; i < lsn; i++) {
		uint16_t distance = distances[i];
		uint8_t flag = flags != NULL ? flags[i] : 0U;
		uint8_t intensity = intensities != NULL ? intensities[i] : 200U;
		uint8_t *sample = body + LIDAR_BODY_HEADER_SIZE + 3 * i;
		uint16_t dlow = (uint16_t)(((distance & 0x3F) << 2) | (flag & 3U));
		uint8_t dhigh = (uint8_t)(distance >> 6);

		sample[0] = intensity;
		sample[1] = (uint8_t)dlow;
		sample[2] = dhigh;
	}
	acc = (uint16_t)(0x55AAU ^ (uint16_t)(((uint16_t)lsn << 8) | ct) ^
			 fsa_raw ^ lsa_raw);
	for (uint32_t i = 0; i < lsn; i++) {
		const uint8_t *sample = body + LIDAR_BODY_HEADER_SIZE + 3 * i;

		acc ^= sample[0];
		acc ^= (uint16_t)(((uint16_t)sample[2] << 8) | sample[1]);
	}
	put_u16_le(body + 8, acc);
	return 5U + LIDAR_BODY_HEADER_SIZE + 3U * lsn;
}

static bool float_close(float a, float b, float tolerance)
{
	float difference = a - b;

	return difference < tolerance && difference > -tolerance;
}

static void *imu_setup(void)
{
	imu_init();
	return NULL;
}

static void imu_before(void *fixture)
{
	ARG_UNUSED(fixture);
	imu_reset_stats();
}

ZTEST(imu_parser, test_raw_frame_decode)
{
	const int16_t accel[3] = {-411, -1814, -923};
	const int16_t gyro[3] = {10, -20, 30};
	const int16_t mag[3] = {0, 0, 0};
	uint8_t packet[32];
	size_t length = make_imu_raw(packet, 0x01020304U, accel, gyro, mag);
	struct imu_stats stats;
	struct imu_sequence_stats sequence;

	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	imu_get_stats(&stats);
	zassert_equal(stats.packets, 1U, NULL);
	zassert_equal(stats.raw_frames, 1U, NULL);
	zassert_equal(stats.invalid_packets, 0U, NULL);
	zassert_true(stats.has_raw, NULL);
	zassert_false(stats.has_quaternion, NULL);
	zassert_false(stats.has_euler, NULL);
	for (int i = 0; i < 3; i++) {
		zassert_equal(stats.accel_raw[i], accel[i], NULL);
		zassert_equal(stats.gyro_raw[i], gyro[i], NULL);
		zassert_equal(stats.mag_raw[i], mag[i], NULL);
		zassert_true(float_close(
			stats.accel_g[i],
			(float)accel[i] * IMU_ACCEL_FULL_SCALE_G / 32767.0f,
			0.0001f), NULL);
		zassert_true(float_close(
			stats.gyro_dps[i],
			(float)gyro[i] * IMU_GYRO_FULL_SCALE_DPS / 32767.0f,
			0.0001f), NULL);
	}
	imu_get_sequence_stats(&sequence);
	zassert_true(sequence.valid, NULL);
	zassert_equal(sequence.last_sequence, 0x01020304U, NULL);
	zassert_equal(sequence.next_sequence, 0x01020305U, NULL);
	zassert_equal(sequence.lost_packets, 0U, NULL);
}

ZTEST(imu_parser, test_quaternion_and_euler_frames)
{
	const float quat[4] = {0.5f, -0.5f, 0.5f, 0.5f};
	const float euler[3] = {-2.0304f, 0.1985f, -0.2406f};
	uint8_t packet[32];
	size_t length;
	struct imu_stats stats;

	length = make_imu_quaternion(packet, 5, quat);
	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	length = make_imu_euler(packet, 6, euler);
	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	imu_get_stats(&stats);
	zassert_equal(stats.packets, 2U, NULL);
	zassert_equal(stats.quaternion_frames, 1U, NULL);
	zassert_equal(stats.euler_frames, 1U, NULL);
	zassert_true(stats.has_quaternion, NULL);
	zassert_true(stats.has_euler, NULL);
	for (int i = 0; i < 4; i++) {
		zassert_true(float_close(stats.quaternion_wxyz[i], quat[i],
					 0.00001f), NULL);
	}
	for (int i = 0; i < 3; i++) {
		zassert_true(float_close(stats.euler_rad[i], euler[i],
					 0.00001f), NULL);
	}
}

ZTEST(imu_parser, test_sequence_gap_duplicate_and_old)
{
	const int16_t zeros[3] = {0, 0, 0};
	const float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
	uint8_t packet[32];
	size_t length;
	struct imu_stats stats;
	struct imu_sequence_stats sequence;

	length = make_imu_raw(packet, 0, zeros, zeros, zeros);
	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	length = make_imu_quaternion(packet, 3, quat);
	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	/* Repeating sequence 3 is a duplicate. */
	zassert_equal(imu_handle_packet(packet, length), -EALREADY, NULL);
	/* Sequence 1 is older than the last accepted packet. */
	length = make_imu_raw(packet, 1, zeros, zeros, zeros);
	zassert_equal(imu_handle_packet(packet, length), -EPROTO, NULL);

	imu_get_stats(&stats);
	imu_get_sequence_stats(&sequence);
	zassert_equal(stats.packets, 2U, NULL);
	zassert_equal(stats.raw_frames, 1U, NULL);
	zassert_equal(stats.quaternion_frames, 1U, NULL);
	zassert_equal(sequence.lost_packets, 2U, "missing sequences 1 and 2");
	zassert_equal(sequence.duplicate_packets, 1U, NULL);
	zassert_equal(sequence.out_of_order_packets, 1U, NULL);
	zassert_equal(sequence.last_sequence, 3U, NULL);
	zassert_equal(sequence.next_sequence, 4U, NULL);
}

ZTEST(imu_parser, test_scaling_extremes)
{
	const int16_t accel[3] = {32767, -32768, 2048};
	const int16_t gyro[3] = {32767, -32768, 0};
	const int16_t mag[3] = {0, 0, 0};
	uint8_t packet[32];
	size_t length = make_imu_raw(packet, 0, accel, gyro, mag);
	struct imu_stats stats;

	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	imu_get_stats(&stats);
	zassert_true(float_close(stats.accel_g[0], 16.0f, 0.001f), NULL);
	zassert_true(float_close(stats.accel_g[1], -16.0f, 0.001f), NULL);
	zassert_true(float_close(stats.accel_g[2], 1.00003f, 0.001f), NULL);
	zassert_true(float_close(stats.gyro_dps[0], 2000.0f, 0.01f), NULL);
	zassert_true(float_close(stats.gyro_dps[1], -2000.0f, 0.1f), NULL);
	zassert_true(float_close(stats.gyro_dps[2], 0.0f, 0.0001f), NULL);
}

ZTEST(imu_parser, test_malformed_packets)
{
	const int16_t zeros[3] = {0, 0, 0};
	const float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
	uint8_t packet[32];
	uint8_t bad[32];
	size_t length;
	struct imu_stats stats;
	struct imu_sequence_stats sequence;

	zassert_equal(imu_handle_packet(NULL, 0), -EINVAL, NULL);
	length = make_imu_raw(packet, 0, zeros, zeros, zeros);
	zassert_equal(imu_handle_packet(packet, 5), -EINVAL, NULL);
	memcpy(bad, packet, length);
	bad[4] = 0x05;
	zassert_equal(imu_handle_packet(bad, length), -EINVAL, NULL);
	memcpy(bad, packet, length);
	bad[5] = 0x99;
	zassert_equal(imu_handle_packet(bad, length), -EINVAL, NULL);
	zassert_equal(imu_handle_packet(packet, length - 1), -EINVAL, NULL);
	length = make_imu_quaternion(packet, 0, quat);
	zassert_equal(imu_handle_packet(packet, length - 1), -EINVAL, NULL);

	imu_get_stats(&stats);
	imu_get_sequence_stats(&sequence);
	zassert_equal(stats.invalid_packets, 6U, NULL);
	zassert_equal(stats.packets, 0U, NULL);
	zassert_false(sequence.valid, NULL);

	/* A valid first packet is still accepted as the baseline. */
	length = make_imu_raw(packet, 10, zeros, zeros, zeros);
	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	imu_get_sequence_stats(&sequence);
	zassert_true(sequence.valid, NULL);
	zassert_equal(sequence.last_sequence, 10U, NULL);
}

ZTEST(imu_parser, test_reset_clears_stats_and_latest)
{
	const int16_t zeros[3] = {0, 0, 0};
	const float euler[3] = {0.1f, 0.2f, 0.3f};
	uint8_t packet[32];
	size_t length;
	struct imu_stats stats;
	struct imu_sequence_stats sequence;

	length = make_imu_raw(packet, 5, zeros, zeros, zeros);
	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	length = make_imu_euler(packet, 6, euler);
	zassert_equal(imu_handle_packet(packet, length), 0, NULL);

	imu_reset_stats();
	imu_get_stats(&stats);
	imu_get_sequence_stats(&sequence);
	zassert_equal(stats.packets, 0U, NULL);
	zassert_equal(stats.raw_frames, 0U, NULL);
	zassert_equal(stats.euler_frames, 0U, NULL);
	zassert_equal(stats.invalid_packets, 0U, NULL);
	zassert_false(stats.has_raw, NULL);
	zassert_false(stats.has_euler, NULL);
	zassert_false(sequence.valid, NULL);
	zassert_equal(sequence.next_sequence, 0U, NULL);

	/* New run starts again at sequence zero. */
	length = make_imu_raw(packet, 0, zeros, zeros, zeros);
	zassert_equal(imu_handle_packet(packet, length), 0, NULL);
	imu_get_sequence_stats(&sequence);
	zassert_true(sequence.valid, NULL);
	zassert_equal(sequence.last_sequence, 0U, NULL);
}

ZTEST_SUITE(imu_parser, NULL, imu_setup, imu_before, NULL, NULL);

static void *lidar_setup(void)
{
	lidar_init();
	return NULL;
}

static void lidar_before(void *fixture)
{
	ARG_UNUSED(fixture);
	lidar_reset_stats();
}

ZTEST(lidar_parser, test_known_zero_packet)
{
	static const uint8_t packet[] = {
		0x01, 0x02, 0x03, 0x04, 0x05, 0xaa, 0x55, 0x79, 0x01,
		0x01, 0x00, 0x01, 0x00, 0x49, 0x43, 0xba, 0x20, 0x17,
	};
	struct lidar_stats stats;
	struct lidar_sequence_stats sequence;
	struct lidar_point point;
	size_t count;

	zassert_equal(lidar_handle_packet(packet, sizeof(packet)), 0, NULL);
	lidar_get_stats(&stats);
	lidar_get_sequence_stats(&sequence);
	zassert_equal(stats.packets, 1U, NULL);
	zassert_equal(stats.samples, 1U, NULL);
	zassert_equal(stats.laps, 1U, NULL);
	zassert_equal(stats.valid_returns, 1U, NULL);
	zassert_equal(stats.zero_returns, 0U, NULL);
	zassert_equal(stats.min_distance_mm, 1480U, NULL);
	zassert_equal(stats.max_distance_mm, 1480U, NULL);
	zassert_equal(stats.invalid_packets, 0U, NULL);
	zassert_true(stats.last.valid, NULL);
	zassert_equal(stats.last.sequence, 0x01020304U, NULL);
	zassert_equal(stats.last.ct, 0x79U, NULL);
	zassert_equal(stats.last.lsn, 1U, NULL);
	zassert_equal(stats.last.checksum, 0x4349U, NULL);
	zassert_true(float_close(stats.last.fsa_deg, 0.0f, 0.001f), NULL);
	zassert_true(float_close(stats.last.lsa_deg, 0.0f, 0.001f), NULL);
	zassert_true(sequence.valid, NULL);
	zassert_equal(sequence.last_sequence, 0x01020304U, NULL);

	count = lidar_get_last_points(&point, 1);
	zassert_equal(count, 1U, NULL);
	zassert_equal(point.distance_mm, 1480U, NULL);
	zassert_equal(point.intensity, 0xBAU, NULL);
	zassert_equal(point.flag, 0U, NULL);
	zassert_true(float_close(point.angle_deg, 0.0f, 0.001f), NULL);
}

ZTEST(lidar_parser, test_data_packet_decode)
{
	const uint16_t distances[4] = {0, 500, 1000, 16383};
	const uint8_t intensities[4] = {120, 200, 210, 255};
	const uint8_t flags[4] = {0, 1, 2, 3};
	uint8_t packet[64];
	size_t length = make_lidar_packet(packet, 9, 0x40, 10.0f, 40.0f,
					  distances, intensities, flags, 4);
	struct lidar_stats stats;
	struct lidar_point points[4];
	size_t count;

	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);
	lidar_get_stats(&stats);
	zassert_equal(stats.packets, 1U, NULL);
	zassert_equal(stats.samples, 4U, NULL);
	zassert_equal(stats.laps, 0U, NULL);
	zassert_equal(stats.zero_returns, 1U, NULL);
	zassert_equal(stats.valid_returns, 3U, NULL);
	zassert_equal(stats.nonzero_flags, 3U, NULL);
	zassert_equal(stats.min_distance_mm, 500U, NULL);
	zassert_equal(stats.max_distance_mm, 16383U, NULL);
	zassert_equal(stats.last.ct, 0x40U, NULL);
	zassert_equal(stats.last.lsn, 4U, NULL);

	count = lidar_get_last_points(points, 4);
	zassert_equal(count, 4U, NULL);
	zassert_true(float_close(points[0].angle_deg, 10.0f, 0.02f), NULL);
	zassert_true(float_close(points[1].angle_deg, 20.0f, 0.02f), NULL);
	zassert_true(float_close(points[2].angle_deg, 30.0f, 0.02f), NULL);
	zassert_true(float_close(points[3].angle_deg, 40.0f, 0.02f), NULL);
	for (int i = 0; i < 4; i++) {
		zassert_equal(points[i].distance_mm, distances[i], NULL);
		zassert_equal(points[i].intensity, intensities[i], NULL);
		zassert_equal(points[i].flag, flags[i], NULL);
	}
}

ZTEST(lidar_parser, test_checksum_failure_and_sequence)
{
	const uint16_t distances[2] = {600, 700};
	uint8_t packet[64];
	uint8_t corrupted[64];
	size_t length;
	struct lidar_stats stats;
	struct lidar_sequence_stats sequence;

	length = make_lidar_packet(packet, 5, 0x00, 0.0f, 5.0f,
				   distances, NULL, NULL, 2);
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);

	/* Corrupt a sample byte of the next packet (sequence 6). */
	length = make_lidar_packet(packet, 6, 0x00, 5.0f, 10.0f,
				   distances, NULL, NULL, 2);
	memcpy(corrupted, packet, length);
	corrupted[15] ^= 0x01U;
	zassert_equal(lidar_handle_packet(corrupted, length), -EINVAL, NULL);
	lidar_get_stats(&stats);
	zassert_equal(stats.checksum_failures, 1U, NULL);
	zassert_equal(stats.invalid_packets, 1U, NULL);
	zassert_equal(stats.packets, 1U, NULL);

	/* The rejected packet does not advance the sequence tracker. */
	length = make_lidar_packet(packet, 7, 0x00, 10.0f, 15.0f,
				   distances, NULL, NULL, 2);
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);
	lidar_get_sequence_stats(&sequence);
	zassert_equal(sequence.lost_packets, 1U, "sequence 6 was rejected");
	zassert_equal(sequence.next_sequence, 8U, NULL);
}

ZTEST(lidar_parser, test_sequence_gap_duplicate_and_old)
{
	const uint16_t distances[1] = {1000};
	uint8_t packet[32];
	size_t length;
	struct lidar_stats stats;
	struct lidar_sequence_stats sequence;

	length = make_lidar_packet(packet, 0, 0x79, 0.0f, 0.0f,
				   distances, NULL, NULL, 1);
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);
	length = make_lidar_packet(packet, 3, 0x79, 5.0f, 5.0f,
				   distances, NULL, NULL, 1);
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);
	zassert_equal(lidar_handle_packet(packet, length), -EALREADY, NULL);
	length = make_lidar_packet(packet, 1, 0x79, 1.0f, 1.0f,
				   distances, NULL, NULL, 1);
	zassert_equal(lidar_handle_packet(packet, length), -EPROTO, NULL);

	lidar_get_stats(&stats);
	lidar_get_sequence_stats(&sequence);
	zassert_equal(stats.packets, 2U, NULL);
	zassert_equal(stats.samples, 2U, NULL);
	zassert_equal(stats.laps, 2U, NULL);
	zassert_equal(sequence.lost_packets, 2U, NULL);
	zassert_equal(sequence.duplicate_packets, 1U, NULL);
	zassert_equal(sequence.out_of_order_packets, 1U, NULL);
	zassert_equal(sequence.last_sequence, 3U, NULL);
	zassert_equal(sequence.next_sequence, 4U, NULL);
}

ZTEST(lidar_parser, test_lap_counters_and_zero_returns)
{
	const uint16_t start_dist[1] = {0};
	const uint16_t data_dist[2] = {0, 1200};
	uint8_t packet[64];
	size_t length;
	struct lidar_stats stats;

	length = make_lidar_packet(packet, 0, 0x79, 0.0f, 0.0f,
				   start_dist, NULL, NULL, 1);
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);
	length = make_lidar_packet(packet, 1, 0x40, 1.0f, 2.0f,
				   data_dist, NULL, NULL, 2);
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);

	lidar_get_stats(&stats);
	zassert_equal(stats.packets, 2U, NULL);
	zassert_equal(stats.samples, 3U, NULL);
	zassert_equal(stats.laps, 1U, NULL);
	zassert_equal(stats.zero_returns, 2U, NULL);
	zassert_equal(stats.valid_returns, 1U, NULL);
	zassert_equal(stats.min_distance_mm, 1200U, NULL);
	zassert_equal(stats.max_distance_mm, 1200U, NULL);
}

ZTEST(lidar_parser, test_malformed_packets)
{
	const uint16_t distances[1] = {1000};
	uint8_t packet[32];
	uint8_t bad[32];
	size_t length;
	struct lidar_stats stats;
	struct lidar_sequence_stats sequence;

	zassert_equal(lidar_handle_packet(NULL, 0), -EINVAL, NULL);
	length = make_lidar_packet(packet, 0, 0x79, 0.0f, 0.0f,
				   distances, NULL, NULL, 1);
	zassert_equal(lidar_handle_packet(packet, 10), -EINVAL, NULL);
	memcpy(bad, packet, length);
	bad[4] = 0x04;
	zassert_equal(lidar_handle_packet(bad, length), -EINVAL, NULL);
	memcpy(bad, packet, length);
	bad[5] = 0x00;
	zassert_equal(lidar_handle_packet(bad, length), -EINVAL, NULL);
	memcpy(bad, packet, length);
	bad[5 + 3] = 0;
	zassert_equal(lidar_handle_packet(bad, 5 + LIDAR_BODY_HEADER_SIZE),
		      -EINVAL, NULL);
	zassert_equal(lidar_handle_packet(packet, length - 1), -EINVAL, NULL);

	lidar_get_stats(&stats);
	lidar_get_sequence_stats(&sequence);
	zassert_equal(stats.invalid_packets, 6U, NULL);
	zassert_equal(stats.checksum_failures, 0U, NULL);
	zassert_equal(stats.packets, 0U, NULL);
	zassert_false(sequence.valid, NULL);

	/* A valid first packet is still accepted as the baseline. */
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);
	lidar_get_sequence_stats(&sequence);
	zassert_true(sequence.valid, NULL);
	zassert_equal(sequence.last_sequence, 0U, NULL);
}

ZTEST(lidar_parser, test_reset_clears_state_and_last_points)
{
	const uint16_t distances[2] = {1000, 1100};
	uint8_t packet[64];
	size_t length;
	struct lidar_stats stats;
	struct lidar_sequence_stats sequence;
	struct lidar_point points[2];

	length = make_lidar_packet(packet, 4, 0x00, 0.0f, 5.0f,
				   distances, NULL, NULL, 2);
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);
	zassert_equal(lidar_get_last_points(points, 2), 2U, NULL);
	zassert_equal(lidar_get_last_points(NULL, 2), 0U, NULL);
	zassert_equal(lidar_get_last_points(points, 0), 0U, NULL);

	lidar_reset_stats();
	lidar_get_stats(&stats);
	lidar_get_sequence_stats(&sequence);
	zassert_equal(stats.packets, 0U, NULL);
	zassert_equal(stats.samples, 0U, NULL);
	zassert_equal(stats.invalid_packets, 0U, NULL);
	zassert_false(stats.last.valid, NULL);
	zassert_false(sequence.valid, NULL);
	zassert_equal(sequence.next_sequence, 0U, NULL);
	zassert_equal(lidar_get_last_points(points, 2), 0U, NULL);

	length = make_lidar_packet(packet, 0, 0x79, 0.0f, 0.0f,
				   distances, NULL, NULL, 1);
	zassert_equal(lidar_handle_packet(packet, length), 0, NULL);
	lidar_get_sequence_stats(&sequence);
	zassert_true(sequence.valid, NULL);
	zassert_equal(sequence.last_sequence, 0U, NULL);
}

ZTEST_SUITE(lidar_parser, NULL, lidar_setup, lidar_before, NULL, NULL);
