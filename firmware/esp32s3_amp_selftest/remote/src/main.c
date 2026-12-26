/*
 * Core 1 (APPCPU) worker for the AMP self-test: echoes every IPM message
 * back to core 0 with its uptime ticks and reply counter.
 */
#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/ipm.h>

static const struct device *ipm_dev;
static char resp[64];
static struct k_sem sync;

static void ipm_receive_callback(const struct device *ipmdev, void *user_data,
				 uint32_t id, volatile void *data)
{
	ARG_UNUSED(ipmdev);
	ARG_UNUSED(user_data);
	ARG_UNUSED(id);
	ARG_UNUSED(data);

	k_sem_give(&sync);
}

int main(void)
{
	int count = 0;

	k_sem_init(&sync, 0, 1);

	ipm_dev = DEVICE_DT_GET(DT_NODELABEL(ipm0));
	if (!device_is_ready(ipm_dev)) {
		return 0;
	}

	ipm_register_callback(ipm_dev, ipm_receive_callback, NULL);

	while (1) {
		k_sem_take(&sync, K_FOREVER);
		count++;
		snprintf(resp, sizeof(resp), "pong %d from APP_CPU ticks %lld",
			 count, (long long)k_uptime_ticks());
		ipm_send(ipm_dev, -1, sizeof(resp), &resp, sizeof(resp));
	}
	return 0;
}
