#include "encoder.h"

#include <errno.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#ifdef CONFIG_SHELL
#include <zephyr/shell/shell.h>
#endif

#define ENCODER_CONSUMER_STACK_SIZE 1024
#define ENCODER_CONSUMER_PRIORITY K_PRIO_PREEMPT(8)

static struct encoder_channel channels[ENCODER_WHEEL_COUNT];
static struct k_thread consumer_threads[ENCODER_WHEEL_COUNT];
static K_THREAD_STACK_ARRAY_DEFINE(consumer_stacks, ENCODER_WHEEL_COUNT,
				   ENCODER_CONSUMER_STACK_SIZE);
static atomic_t invalid_packets;
static atomic_t sequence_valid;
static atomic_t sequence_last;
static atomic_t sequence_next;
static atomic_t sequence_lost;
static atomic_t sequence_duplicates;
static atomic_t sequence_out_of_order;
static atomic_t sequence_resets;
static bool initialized;

#ifdef CONFIG_SHELL
static const char *const wheel_names[ENCODER_WHEEL_COUNT] = {
	"FL", "FR", "RL", "RR",
};
#endif

static void encoder_consumer(void *arg1, void *arg2, void *arg3)
{
	uint32_t index = (uint32_t)(uintptr_t)arg1;
	struct encoder_channel *channel = &channels[index];

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (true) {
		int result = k_sem_take(&channel->sem, K_FOREVER);

		/* k_sem_reset() wakes waiters with -EBUSY, not a real tick. */
		if (result == 0) {
			atomic_inc(&channel->handled);
		}
	}
}

int encoder_init(void)
{
	if (initialized) {
		return 0;
	}

	for (uint32_t i = 0; i < ENCODER_WHEEL_COUNT; i++) {
		k_sem_init(&channels[i].sem, 0, K_SEM_MAX_LIMIT);
		atomic_set(&channels[i].direction, 0);
		atomic_set(&channels[i].net_ticks, 0);
		atomic_set(&channels[i].received, 0);
		atomic_set(&channels[i].handled, 0);
		k_thread_create(&consumer_threads[i], consumer_stacks[i],
				K_THREAD_STACK_LEN(ENCODER_CONSUMER_STACK_SIZE),
				encoder_consumer, (void *)(uintptr_t)i, NULL, NULL,
				ENCODER_CONSUMER_PRIORITY, 0, K_NO_WAIT);
	}

	encoder_reset_stats();
	initialized = true;
	return 0;
}

int encoder_handle_event(enum encoder_wheel wheel, int direction)
{
	struct encoder_channel *channel;

	if (wheel < 0 || wheel >= ENCODER_WHEEL_COUNT ||
	    (direction != 1 && direction != -1)) {
		return -EINVAL;
	}

	channel = &channels[wheel];
	/* These operations are also suitable for the future GPIO ISR path. */
	atomic_set(&channel->direction, direction);
	atomic_add(&channel->net_ticks, direction);
	atomic_inc(&channel->received);
	k_sem_give(&channel->sem);
	return 0;
}

static uint32_t read_u32_be(const uint8_t *bytes)
{
	return ((uint32_t)bytes[0] << 24) |
	       ((uint32_t)bytes[1] << 16) |
	       ((uint32_t)bytes[2] << 8) |
	       (uint32_t)bytes[3];
}

void encoder_reset_stats(void)
{
	/* Reset is issued between runs, not from the future GPIO ISR. */
	k_sched_lock();
	for (uint32_t i = 0; i < ENCODER_WHEEL_COUNT; i++) {
		atomic_set(&channels[i].direction, 0);
		atomic_set(&channels[i].net_ticks, 0);
		atomic_set(&channels[i].received, 0);
		atomic_set(&channels[i].handled, 0);
		k_sem_reset(&channels[i].sem);
	}
	atomic_set(&invalid_packets, 0);
	atomic_set(&sequence_valid, 0);
	atomic_set(&sequence_last, 0);
	atomic_set(&sequence_next, 0);
	atomic_set(&sequence_lost, 0);
	atomic_set(&sequence_duplicates, 0);
	atomic_set(&sequence_out_of_order, 0);
	atomic_set(&sequence_resets, 0);
	k_sched_unlock();
}

int encoder_handle_packet(const uint8_t *packet, size_t length)
{
	uint32_t sequence;
	uint32_t next;
	uint32_t last;
	uint8_t pack_type;
	int32_t difference;
	int direction;
	int result;

	if (packet == NULL || length != ENCODER_PACKET_SIZE) {
		atomic_inc(&invalid_packets);
		return -EINVAL;
	}

	sequence = read_u32_be(packet);
	pack_type = packet[4];
	if (pack_type == ENCODER_PACK_TYPE_RESET) {
		if (packet[5] != 0 || packet[6] != 0) {
			atomic_inc(&invalid_packets);
			return -EINVAL;
		}
		/* Clear all run statistics, then arm the next expected sequence. */
		encoder_reset_stats();
		atomic_set(&sequence_valid, 1);
		atomic_set(&sequence_last, (atomic_val_t)sequence);
		atomic_set(&sequence_next, (atomic_val_t)(sequence + 1U));
		atomic_set(&sequence_resets, 1);
		return 0;
	}

	if (pack_type != ENCODER_PACK_TYPE_TICK ||
	    packet[5] >= ENCODER_WHEEL_COUNT ||
	    (packet[6] != 1U && packet[6] != 0xffU)) {
		atomic_inc(&invalid_packets);
		return -EINVAL;
	}
	direction = packet[6] == 1U ? 1 : -1;

	if (!atomic_get(&sequence_valid)) {
		/* The first observed packet is a baseline, not a loss event. */
		atomic_set(&sequence_valid, 1);
		atomic_set(&sequence_last, (atomic_val_t)sequence);
		atomic_set(&sequence_next, (atomic_val_t)(sequence + 1U));
		return encoder_handle_event((enum encoder_wheel)packet[5], direction);
	}

	next = (uint32_t)atomic_get(&sequence_next);
	last = (uint32_t)atomic_get(&sequence_last);
	difference = (int32_t)(sequence - next);

	if (difference == 0) {
		atomic_set(&sequence_last, (atomic_val_t)sequence);
		atomic_set(&sequence_next, (atomic_val_t)(sequence + 1U));
		return encoder_handle_event((enum encoder_wheel)packet[5], direction);
	}

	if (difference > 0) {
		/* Count missing sequence positions, but deliver the new tick once. */
		atomic_add(&sequence_lost, difference);
		atomic_set(&sequence_last, (atomic_val_t)sequence);
		atomic_set(&sequence_next, (atomic_val_t)(sequence + 1U));
		return encoder_handle_event((enum encoder_wheel)packet[5], direction);
	}

	if (sequence == last) {
		atomic_inc(&sequence_duplicates);
		result = -EALREADY;
	} else {
		atomic_inc(&sequence_out_of_order);
		result = -EPROTO;
	}
	return result;
}

int encoder_get_stats(enum encoder_wheel wheel, struct encoder_stats *stats)
{
	struct encoder_channel *channel;

	if (stats == NULL || wheel < 0 || wheel >= ENCODER_WHEEL_COUNT) {
		return -EINVAL;
	}

	channel = &channels[wheel];
	stats->direction = atomic_get(&channel->direction);
	stats->net_ticks = atomic_get(&channel->net_ticks);
	stats->received = atomic_get(&channel->received);
	stats->handled = atomic_get(&channel->handled);
	stats->pending = k_sem_count_get(&channel->sem);
	return 0;
}

void encoder_get_sequence_stats(struct encoder_sequence_stats *stats)
{
	if (stats == NULL) {
		return;
	}
	stats->valid = atomic_get(&sequence_valid) != 0;
	stats->last_sequence = (uint32_t)atomic_get(&sequence_last);
	stats->next_sequence = (uint32_t)atomic_get(&sequence_next);
	stats->lost_packets = (uint32_t)atomic_get(&sequence_lost);
	stats->duplicate_packets = (uint32_t)atomic_get(&sequence_duplicates);
	stats->out_of_order_packets = (uint32_t)atomic_get(&sequence_out_of_order);
	stats->reset_packets = (uint32_t)atomic_get(&sequence_resets);
}

long encoder_invalid_packets(void)
{
	return atomic_get(&invalid_packets);
}

#ifdef CONFIG_SHELL
static int cmd_encoder_stats(const struct shell *shell, size_t argc, char **argv)
{
	struct encoder_sequence_stats sequence;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(shell, "wheel dir net_ticks received handled pending");
	for (int i = 0; i < ENCODER_WHEEL_COUNT; i++) {
		struct encoder_stats stats;

		if (encoder_get_stats((enum encoder_wheel)i, &stats) != 0) {
			continue;
		}
		shell_print(shell, "%s %ld %ld %ld %ld %u", wheel_names[i],
			    stats.direction, stats.net_ticks, stats.received,
			    stats.handled, stats.pending);
	}
	encoder_get_sequence_stats(&sequence);
	shell_print(shell, "sequence valid=%u last=%u next=%u lost=%u duplicate=%u out_of_order=%u resets=%u",
		    sequence.valid, sequence.last_sequence, sequence.next_sequence,
		    sequence.lost_packets, sequence.duplicate_packets,
		    sequence.out_of_order_packets, sequence.reset_packets);
	shell_print(shell, "invalid_packets %ld", encoder_invalid_packets());
	return 0;
}

static int cmd_encoder_reset(const struct shell *shell, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	encoder_reset_stats();
	shell_print(shell, "Encoder statistics reset");
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(encoder_subcommands,
	SHELL_CMD(stats, NULL, "Show UDP encoder event statistics", cmd_encoder_stats),
	SHELL_CMD(reset, NULL, "Reset all encoder statistics for a new run", cmd_encoder_reset),
	SHELL_SUBCMD_SET_END
);
SHELL_CMD_REGISTER(encoder, &encoder_subcommands, "Encoder event commands", NULL);
#endif
