/*
 * ESP32-S3 N16R8 AMP + octal PSRAM + Wi-Fi self-test (Zephyr 4.5.1).
 *
 * Core 0 (PROCPU):
 *   - prints the PSRAM size and pattern-tests a 4 MB buffer from the PSRAM heap
 *   - scans Wi-Fi, connects to the SSID/PSK in firmware/esp32s3/wifi.conf,
 *     waits for DHCP
 *   - IPM ping-pong with core 1
 * Core 1 (APPCPU): echoes every IPM message back with its uptime ticks.
 *
 * Needs the two patches in docker/zephyr-4.5-amp/patches/ applied to the
 * Zephyr workspace (see docker/zephyr-4.5-amp/README.md).
 */
#include <zephyr/kernel.h>
#include <zephyr/version.h>
#include <zephyr/sys/printk.h>
#include <zephyr/device.h>
#include <zephyr/drivers/ipm.h>
#include <zephyr/multi_heap/shared_multi_heap.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/net_event.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/wifi_mgmt.h>
#include <errno.h>
#include <string.h>

#if defined(CONFIG_ESP_SPIRAM)
#include <esp_psram.h>
#endif

#define PSRAM_TEST_BYTES (4U * 1024U * 1024U)

static const struct device *ipm_dev;
static K_SEM_DEFINE(ipm_sync, 0, 1);
static char ipm_reply[64];

static void ipm_receive_callback(const struct device *ipmdev, void *user_data,
				 uint32_t id, volatile void *data)
{
	ARG_UNUSED(ipmdev);
	ARG_UNUSED(user_data);
	ARG_UNUSED(id);

	strncpy(ipm_reply, (const char *)data, sizeof(ipm_reply) - 1);
	ipm_reply[sizeof(ipm_reply) - 1] = '\0';
	k_sem_give(&ipm_sync);
}

static void psram_test(void)
{
#if defined(CONFIG_ESP_SPIRAM)
	uint8_t *buf;
	uint32_t seed;
	size_t errors = 0;

	printk("PSRAM: esp_psram_get_size() = %u bytes\n",
	       (unsigned int)esp_psram_get_size());

	buf = shared_multi_heap_alloc(SMH_REG_ATTR_EXTERNAL, PSRAM_TEST_BYTES);
	if (buf == NULL) {
		printk("PSRAM: alloc %u bytes FAILED\n", PSRAM_TEST_BYTES);
		return;
	}
	printk("PSRAM: alloc %u bytes at %p OK\n", PSRAM_TEST_BYTES, (void *)buf);

	seed = 0xC0FFEE01u;
	for (size_t i = 0; i < PSRAM_TEST_BYTES; i++) {
		seed = seed * 1664525u + 1013904223u;
		buf[i] = (uint8_t)(seed >> 24);
	}

	seed = 0xC0FFEE01u;
	for (size_t i = 0; i < PSRAM_TEST_BYTES; i++) {
		seed = seed * 1664525u + 1013904223u;
		if (buf[i] != (uint8_t)(seed >> 24)) {
			errors++;
		}
	}

	printk("PSRAM: pattern check over %u bytes -> %u errors [%s]\n",
	       PSRAM_TEST_BYTES, (unsigned int)errors, errors == 0 ? "PASS" : "FAIL");
	shared_multi_heap_free(buf);
#else
	printk("PSRAM: CONFIG_ESP_SPIRAM is not enabled\n");
#endif
}

/* net_mgmt in 4.5.1 matches on layer code, so Wi-Fi (L2/0x0D) and IPv4 (L3)
 * events need separate callbacks. One callback with both in its mask silently
 * receives nothing. */
static struct net_mgmt_event_callback wifi_cb;
static struct net_mgmt_event_callback ipv4_cb;
static K_SEM_DEFINE(scan_done, 0, 1);
static K_SEM_DEFINE(connect_done, 0, 1);
static K_SEM_DEFINE(dhcp_done, 0, 1);
static int scan_count;
static bool target_seen;
static int connect_status = -999;

static void wifi_event_handler(struct net_mgmt_event_callback *cb, uint64_t event,
			       struct net_if *iface)
{
	ARG_UNUSED(iface);

	switch (event) {
	case NET_EVENT_WIFI_SCAN_RESULT: {
		const struct wifi_scan_result *entry = cb->info;
		const char *ssid = CONFIG_ENCODER_WIFI_SSID;
		size_t len = strlen(ssid);

		if (entry == NULL || len == 0) {
			break;
		}
		scan_count++;
		if (entry->ssid_length == len &&
		    memcmp(entry->ssid, ssid, len) == 0) {
			target_seen = true;
		}
		break;
	}
	case NET_EVENT_WIFI_SCAN_DONE:
		printk("WIFI: scan done: %d APs seen, target SSID seen=%d\n",
		       scan_count, (int)target_seen);
		k_sem_give(&scan_done);
		break;
	case NET_EVENT_WIFI_CONNECT_RESULT: {
		const struct wifi_status *st = cb->info;

		connect_status = st ? st->status : -1;
		printk("WIFI: connect result: status=%d [%s]\n", connect_status,
		       connect_status == 0 ? "connected" : "failed");
		k_sem_give(&connect_done);
		break;
	}
	case NET_EVENT_WIFI_DISCONNECT_RESULT:
		printk("WIFI: disconnected\n");
		break;
	default:
		break;
	}
}

static void print_ipv4(struct net_if *iface, const char *tag)
{
	char text[NET_IPV4_ADDR_LEN];
	struct in_addr *addr = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);

	if (addr != NULL && net_addr_ntop(AF_INET, addr, text, sizeof(text)) != NULL) {
		printk("WIFI: %s: IPv4 = %s\n", tag, text);
	} else {
		printk("WIFI: %s: no IPv4 address\n", tag);
	}
}

static void ipv4_event_handler(struct net_mgmt_event_callback *cb, uint64_t event,
			       struct net_if *iface)
{
	ARG_UNUSED(cb);

	if (event == NET_EVENT_IPV4_DHCP_BOUND) {
		printk("WIFI: DHCP bound\n");
		print_ipv4(iface, "DHCP");
		k_sem_give(&dhcp_done);
	}
}

static void wifi_test(void)
{
	struct net_if *iface = net_if_get_default();
	struct wifi_scan_params scan_params = {0};
	struct wifi_connect_req_params params = {0};
	const char *ssid = CONFIG_ENCODER_WIFI_SSID;
	const char *psk = CONFIG_ENCODER_WIFI_PSK;
	size_t ssid_len = strlen(ssid);
	size_t psk_len = strlen(psk);

	if (iface == NULL) {
		printk("WIFI: no default net_if\n");
		return;
	}
	printk("WIFI: iface ifindex=%d\n", net_if_get_by_iface(iface));

	/* 1. Scan */
	int ret = net_mgmt(NET_REQUEST_WIFI_SCAN, iface, &scan_params, sizeof(scan_params));

	printk("WIFI: scan request ret=%d\n", ret);
	if (ret == 0 && k_sem_take(&scan_done, K_SECONDS(15)) != 0) {
		printk("WIFI: scan timed out\n");
	}

	/* 2. Connect */
	if (ssid_len == 0) {
		printk("WIFI: no SSID configured, skipping connect\n");
		return;
	}
	params.ssid = (const uint8_t *)ssid;
	params.ssid_length = (uint8_t)ssid_len;
	params.psk = (const uint8_t *)psk;
	params.psk_length = (uint8_t)psk_len;
	params.security = psk_len > 0 ? WIFI_SECURITY_TYPE_PSK : WIFI_SECURITY_TYPE_NONE;
	params.band = WIFI_FREQ_BAND_2_4_GHZ;
	params.channel = WIFI_CHANNEL_ANY;
	params.timeout = SYS_FOREVER_MS;

	for (int attempt = 0; attempt < 5; attempt++) {
		ret = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &params, sizeof(params));
		printk("WIFI: connect request ret=%d (attempt %d)\n", ret, attempt + 1);
		if (ret == 0) {
			break;
		}
		k_sleep(K_MSEC(500));
	}
	if (ret != 0) {
		printk("WIFI: connect request FAILED\n");
		return;
	}
	if (k_sem_take(&connect_done, K_SECONDS(20)) != 0) {
		printk("WIFI: connect timed out\n");
		return;
	}
	if (connect_status != 0) {
		printk("WIFI: connect failed with status %d\n", connect_status);
		return;
	}
	if (k_sem_take(&dhcp_done, K_SECONDS(25)) != 0) {
		printk("WIFI: DHCP timed out\n");
	} else {
		printk("WIFI: connected + DHCP OK\n");
	}
}

int main(void)
{
	int seq = 0;

	printk("\n=== AMP + OCTAL PSRAM + WIFI TEST (Zephyr %s) ===\n", KERNEL_VERSION_STRING);

	psram_test();

	ipm_dev = DEVICE_DT_GET(DT_NODELABEL(ipm0));
	if (!device_is_ready(ipm_dev)) {
		printk("IPM: ipm0 NOT ready\n");
	} else {
		ipm_register_callback(ipm_dev, ipm_receive_callback, NULL);
		printk("IPM: ipm0 ready\n");
	}

	net_mgmt_init_event_callback(&wifi_cb, wifi_event_handler,
				     NET_EVENT_WIFI_SCAN_RESULT |
				     NET_EVENT_WIFI_SCAN_DONE |
				     NET_EVENT_WIFI_CONNECT_RESULT |
				     NET_EVENT_WIFI_DISCONNECT_RESULT);
	net_mgmt_add_event_callback(&wifi_cb);

	net_mgmt_init_event_callback(&ipv4_cb, ipv4_event_handler,
				     NET_EVENT_IPV4_DHCP_BOUND);
	net_mgmt_add_event_callback(&ipv4_cb);

	wifi_test();

	printk("TEST: PSRAM + WIFI phase done, starting IPM ping-pong\n");
	k_sleep(K_MSEC(50));

	while (1) {
		char msg[32];
		int len = snprintk(msg, sizeof(msg), "ping %d", ++seq);

		printk("IPM: PRO -> APP '%s'\n", msg);
		ipm_send(ipm_dev, -1, len + 1, msg, len + 1);
		if (k_sem_take(&ipm_sync, K_MSEC(2000)) == 0) {
			printk("IPM: APP -> PRO '%s'\n", ipm_reply);
		} else {
			printk("IPM: timeout waiting for APP_CPU\n");
		}
		k_sleep(K_SECONDS(2));
	}
	return 0;
}
