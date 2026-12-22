#ifndef UDP_ENCODER_IMU_H
#define UDP_ENCODER_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_PACK_TYPE 0x04U
#define IMU_FUNCTION_RAW 0x04U
#define IMU_FUNCTION_QUATERNION 0x16U
#define IMU_FUNCTION_EULER 0x26U

#define IMU_ACCEL_FULL_SCALE_G 16.0f
#define IMU_GYRO_FULL_SCALE_DPS 2000.0f

struct imu_stats {
	uint32_t packets;
	uint32_t raw_frames;
	uint32_t quaternion_frames;
	uint32_t euler_frames;
	uint32_t invalid_packets;
	bool has_raw;
	bool has_quaternion;
	bool has_euler;
	int16_t accel_raw[3];
	int16_t gyro_raw[3];
	int16_t mag_raw[3];
	float accel_g[3];
	float gyro_dps[3];
	float quaternion_wxyz[4];
	float euler_rad[3];
};

struct imu_sequence_stats {
	bool valid;
	uint32_t last_sequence;
	uint32_t next_sequence;
	uint32_t lost_packets;
	uint32_t duplicate_packets;
	uint32_t out_of_order_packets;
};

/* Clear statistics and latest readings. Safe to call at any time. */
void imu_init(void);

/*
 * Decode one type-0x04 UDP datagram:
 * [sequence BE32][0x04][function][payload].
 * Returns 0 when accepted, -EINVAL for malformed frames, -EALREADY for a
 * duplicate sequence, and -EPROTO for an old/out-of-order sequence.
 */
int imu_handle_packet(const uint8_t *packet, size_t length);

/* Clear counters, latest readings, and the sequence tracker for a new run. */
void imu_reset_stats(void);

void imu_get_stats(struct imu_stats *stats);
void imu_get_sequence_stats(struct imu_sequence_stats *stats);
long imu_invalid_packets(void);

#ifdef __cplusplus
}
#endif

#endif
