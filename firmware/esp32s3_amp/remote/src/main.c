/*
 * Core 1 (APPCPU) hello-world worker: sends a hello message over IPM to
 * core 0 every 2 seconds. Core 0 prints it on the console ("APPCPU: ...").
 */
#include <stdio.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/ipm.h>

int main(void)
{
	const struct device *ipm_dev = DEVICE_DT_GET(DT_NODELABEL(ipm0));

	if (!device_is_ready(ipm_dev)) {
		return 0;
	}

	for (int n = 1;; n++) {
		char msg[64];
		int len = snprintf(msg, sizeof(msg),
				   "hello world from APPCPU #%d (ticks %lld)",
				   n, (long long)k_uptime_ticks());

		ipm_send(ipm_dev, -1, len + 1, msg, len + 1);
		k_sleep(K_SECONDS(2));
	}
	return 0;
}
