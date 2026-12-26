#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_event.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/drivers/ipm.h>
#include <zephyr/net/socket.h>
#include <sys/socket.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/posix/unistd.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/mgmt/fota_http.h>

#include "encoder.h"
#include "imu.h"
#include "lidar.h"
#include "odom.h"

#if defined(CONFIG_ESP_SPIRAM)
#include <esp_psram.h>
#endif

LOG_MODULE_REGISTER(udp_encoder);

#define UDP_STACK_SIZE 6144
#define UDP_PRIORITY K_PRIO_PREEMPT(7)
/* Largest lidar packet: 5 envelope + 10 header + 3 * 255 samples = 780. */
#define UDP_BUFFER_SIZE 1024

#define ODOM_STACK_SIZE 4096
#define ODOM_PRIORITY K_PRIO_PREEMPT(7)
#define ODOM_PERIOD_MS 10

static struct k_thread udp_thread;
static K_THREAD_STACK_DEFINE(udp_stack, UDP_STACK_SIZE);
static struct k_thread odom_thread;
static K_THREAD_STACK_DEFINE(odom_stack, ODOM_STACK_SIZE);

static const struct device *ipm_dev;
static K_SEM_DEFINE(appcpu_msg_sem, 0, 1);
static char appcpu_msg[64];

static void ipm_receive_callback(const struct device *ipmdev, void *user_data,
				 uint32_t id, volatile void *data)
{
	ARG_UNUSED(ipmdev);
	ARG_UNUSED(user_data);
	ARG_UNUSED(id);

	strncpy(appcpu_msg, (const char *)data, sizeof(appcpu_msg) - 1);
	appcpu_msg[sizeof(appcpu_msg) - 1] = '\0';
	k_sem_give(&appcpu_msg_sem);
}

static K_MUTEX_DEFINE(odom_peer_lock);
static struct sockaddr_in odom_peer;
static bool odom_peer_valid;

static void print_ipv4_address(struct net_if *iface)
{
	struct in_addr *address;
	char text[NET_IPV4_ADDR_LEN];

	if (iface == NULL) {
		return;
	}
	address = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
	if (address == NULL) {
		LOG_INF("Waiting for an IPv4 address");
		return;
	}
	if (net_addr_ntop(AF_INET, address, text, sizeof(text)) == NULL) {
		LOG_WRN("Could not format IPv4 address");
		return;
	}
	LOG_INF("UDP encoder listener: %s:%d", text, CONFIG_ENCODER_UDP_PORT);
}

static void disable_wifi_power_save(struct net_if *iface)
{
	struct wifi_ps_params params = {0};

	params.enabled = WIFI_PS_DISABLED;
	params.type = WIFI_PS_PARAM_STATE;
	if (net_mgmt(NET_REQUEST_WIFI_PS, iface, &params, sizeof(params))) {
		LOG_WRN("Could not disable Wi-Fi power save");
	} else {
		LOG_INF("Wi-Fi power save disabled");
	}
}

static void remember_odom_peer(const struct sockaddr_in *source)
{
	bool first = false;

	k_mutex_lock(&odom_peer_lock, K_FOREVER);
	if (!odom_peer_valid) {
		first = true;
	}
	odom_peer = *source;
	odom_peer_valid = true;
	k_mutex_unlock(&odom_peer_lock);

	if (first) {
		char text[NET_IPV4_ADDR_LEN];

		if (net_addr_ntop(AF_INET, &source->sin_addr, text, sizeof(text)) != NULL) {
			LOG_INF("Odometry reports -> %s:%u", text, ntohs(source->sin_port));
		}
	}
}

/* net_mgmt in 4.5.1 matches callbacks on layer code: Wi-Fi events (L2) and
 * IPv4 DHCP events (L3) must use separate callbacks. */
static struct net_mgmt_event_callback network_callback;
static struct net_mgmt_event_callback ipv4_callback;
static K_SEM_DEFINE(net_ready_sem, 0, 1);

static void network_event_handler(struct net_mgmt_event_callback *callback,
				  uint64_t event, struct net_if *iface)
{
	switch (event) {
	case NET_EVENT_WIFI_CONNECT_RESULT: {
		const struct wifi_status *status = (const struct wifi_status *)callback->info;

		if (status != NULL && status->status == 0) {
			LOG_INF("Wi-Fi connected");
			disable_wifi_power_save(iface);
			print_ipv4_address(iface);
		} else {
			LOG_WRN("Wi-Fi connection failed");
		}
		break;
	}
	case NET_EVENT_WIFI_DISCONNECT_RESULT:
		LOG_WRN("Wi-Fi disconnected");
		break;
	default:
		break;
	}
}

static void ipv4_event_handler(struct net_mgmt_event_callback *callback,
			       uint64_t event, struct net_if *iface)
{
	ARG_UNUSED(callback);

	if (event == NET_EVENT_IPV4_DHCP_BOUND) {
		print_ipv4_address(iface);
		k_sem_give(&net_ready_sem);
	}
}

static int open_udp_listener(void)
{
	struct sockaddr_in address = {
		.sin_family = AF_INET,
		.sin_port = htons(CONFIG_ENCODER_UDP_PORT),
		.sin_addr.s_addr = htonl(INADDR_ANY),
	};
	int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

	if (fd < 0) {
		LOG_ERR("socket failed: %d", errno);
		return -1;
	}
	if (bind(fd, (struct sockaddr *)&address, sizeof(address)) < 0) {
		LOG_ERR("bind port %d failed: %d", CONFIG_ENCODER_UDP_PORT, errno);
		close(fd);
		return -1;
	}
	LOG_INF("Listening for encoder, IMU, and lidar packets on UDP port %d",
		CONFIG_ENCODER_UDP_PORT);
	return fd;
}

static void udp_receiver(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg1);
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (true) {
		uint8_t buffer[UDP_BUFFER_SIZE];
		struct sockaddr_in source;
		socklen_t source_length = sizeof(source);
		int fd = open_udp_listener();

		if (fd < 0) {
			k_sleep(K_SECONDS(1));
			continue;
		}

		while (true) {
			ssize_t received = recvfrom(fd, buffer, sizeof(buffer), 0,
						    (struct sockaddr *)&source, &source_length);

			if (received < 0) {
				if (errno == EINTR) {
					continue;
				}
				LOG_WRN("recvfrom failed: %d; reopening socket", errno);
				break;
			}
			remember_odom_peer(&source);
			uint8_t pack_type = received >= 5 ? buffer[4] : 0U;
			int result;

			if (pack_type == IMU_PACK_TYPE) {
				result = imu_handle_packet(buffer, (size_t)received);
				if (result == -EINVAL) {
					long invalid = imu_invalid_packets();

					if (invalid == 1 || invalid % 100 == 0) {
						LOG_WRN("Invalid IMU datagram (length %d, total %ld)",
							(int)received, invalid);
					}
				} else if (result != 0) {
					LOG_DBG("IMU packet rejected by sequence tracker: %d", result);
				}
			} else if (pack_type == LIDAR_PACK_TYPE) {
				result = lidar_handle_packet(buffer, (size_t)received);
				if (result == -EINVAL) {
					long invalid = lidar_invalid_packets();

					if (invalid == 1 || invalid % 100 == 0) {
						LOG_WRN("Invalid lidar datagram (length %d, total %ld)",
							(int)received, invalid);
					}
				} else if (result != 0) {
					LOG_DBG("Lidar packet rejected by sequence tracker: %d", result);
				}
			} else {
				result = encoder_handle_packet(buffer, (size_t)received);

				if (result == 0) {
					if (pack_type == ENCODER_PACK_TYPE_RESET) {
						odom_reset();
						imu_reset_stats();
						lidar_reset_stats();
					} else {
						odom_on_tick(buffer[5], buffer[6] == 1U ? 1 : -1);
					}
				} else if (result == -EINVAL) {
					long invalid = encoder_invalid_packets();

					if (invalid == 1 || invalid % 100 == 0) {
						LOG_WRN("Invalid encoder datagram (length %d, total %ld)",
							(int)received, invalid);
					}
				} else if (result != 0) {
					LOG_DBG("Encoder packet rejected by sequence tracker: %d", result);
				}
			}
			source_length = sizeof(source);
		}
		close(fd);
		k_sleep(K_MSEC(100));
	}
}

static void odom_sender(void *arg1, void *arg2, void *arg3)
{
	ARG_UNUSED(arg1);
	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

	if (fd < 0) {
		LOG_ERR("odometry socket failed: %d", errno);
		return;
	}

	int64_t next = k_uptime_get();
	uint32_t reported_errors = 0;

	while (true) {
		next += ODOM_PERIOD_MS;
		int64_t delay = next - k_uptime_get();

		if (delay > 0) {
			k_sleep(K_MSEC((int32_t)delay));
		} else {
			next = k_uptime_get();
		}

		odom_update();

		struct sockaddr_in peer;

		k_mutex_lock(&odom_peer_lock, K_FOREVER);
		bool have_peer = odom_peer_valid;

		peer = odom_peer;
		k_mutex_unlock(&odom_peer_lock);
		if (!have_peer) {
			continue;
		}

		struct encoder_sequence_stats sequence;

		encoder_get_sequence_stats(&sequence);

		uint8_t packet[ODOM_PACKET_SIZE];

		if (odom_build_packet(packet, sizeof(packet), sequence.next_sequence,
				      sequence.lost_packets,
				      sequence.duplicate_packets) != 0) {
			continue;
		}

		ssize_t sent = sendto(fd, packet, sizeof(packet), 0,
				      (struct sockaddr *)&peer, sizeof(peer));
		bool ok = sent == (ssize_t)sizeof(packet);

		odom_note_send(ok);
		if (!ok && reported_errors < 5) {
			LOG_WRN("Odometry send failed: %d", errno);
			reported_errors++;
		}
	}
}

static void connect_configured_wifi(void)
{
	struct wifi_connect_req_params params = {0};
	struct net_if *iface = net_if_get_default();
	size_t ssid_length = strlen(CONFIG_ENCODER_WIFI_SSID);
	size_t psk_length = strlen(CONFIG_ENCODER_WIFI_PSK);

	if (ssid_length == 0 || iface == NULL) {
		LOG_INF("Set Wi-Fi with: wifi connect \"<ssid>\" <channel> <psk>");
		return;
	}

	params.ssid = (const uint8_t *)CONFIG_ENCODER_WIFI_SSID;
	params.ssid_length = ssid_length;
	params.psk = (const uint8_t *)CONFIG_ENCODER_WIFI_PSK;
	params.psk_length = psk_length;
	params.security = psk_length > 0 ? WIFI_SECURITY_TYPE_PSK : WIFI_SECURITY_TYPE_NONE;
	params.band = WIFI_FREQ_BAND_2_4_GHZ;
	params.channel = WIFI_CHANNEL_ANY;
	params.timeout = SYS_FOREVER_MS;

	for (int attempt = 0; attempt < 10; attempt++) {
		int result = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &params, sizeof(params));

		if (result == 0) {
			LOG_INF("Wi-Fi connection requested for SSID %s", CONFIG_ENCODER_WIFI_SSID);
			return;
		}
		LOG_WRN("Wi-Fi connect request failed: %d", result);
		k_sleep(K_MSEC(500));
	}
}

/* ------------------------------------------------------------------ */
/* HTTP FOTA (MCUboot dual bank, swap-using-offset)                    */
/* ------------------------------------------------------------------ */

#define FOTA_THREAD_STACK_SIZE 8192
#define FOTA_THREAD_PRIORITY K_PRIO_PREEMPT(10)

static struct k_thread fota_thread;
static K_THREAD_STACK_DEFINE(fota_stack, FOTA_THREAD_STACK_SIZE);
static K_SEM_DEFINE(fota_done_sem, 0, 1);
static int fota_download_result;

struct fota_url_parts {
	char host[64];
	char path[192];
	uint16_t port;
};

static int fota_parse_url(const char *url, struct fota_url_parts *out)
{
	const char *p;
	const char *slash;
	const char *colon;
	size_t host_len;
	size_t name_len;

	if (strncmp(url, "http://", 7) != 0) {
		return -ENOTSUP;
	}
	p = url + 7;
	slash = strchr(p, '/');
	if (slash == NULL) {
		return -EINVAL;
	}
	host_len = (size_t)(slash - p);
	colon = memchr(p, ':', host_len);
	name_len = colon != NULL ? (size_t)(colon - p) : host_len;
	if (name_len == 0 || name_len >= sizeof(out->host)) {
		return -EINVAL;
	}
	memcpy(out->host, p, name_len);
	out->host[name_len] = '\0';
	out->port = 80;
	if (colon != NULL) {
		out->port = (uint16_t)strtoul(colon + 1, NULL, 10);
	}
	if (strlen(slash) >= sizeof(out->path)) {
		return -EINVAL;
	}
	strcpy(out->path, slash);
	return 0;
}

/* Fetch the first bytes of the image over HTTP and read the MCUboot
 * header, so the image is only downloaded when the server has a newer
 * version. IPv4 literal hosts only. */
static int fota_peek_remote(const char *url, struct mcuboot_img_sem_ver *ver,
			    uint32_t *img_size)
{
	struct fota_url_parts u;
	struct sockaddr_in addr = {0};
	struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
	uint8_t buf[1024];
	size_t len = 0;
	size_t header_end = 0;
	char req[320];
	int req_len;
	int fd;
	int rc;

	rc = fota_parse_url(url, &u);
	if (rc != 0) {
		return rc;
	}
	addr.sin_family = AF_INET;
	addr.sin_port = htons(u.port);
	if (net_addr_pton(AF_INET, u.host, &addr.sin_addr) != 0) {
		return -EINVAL;
	}

	fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (fd < 0) {
		return -errno;
	}
	zsock_setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		rc = -errno;
		close(fd);
		return rc;
	}
	req_len = snprintk(req, sizeof(req),
			   "GET %s HTTP/1.0\r\nHost: %s\r\nConnection: close\r\n\r\n",
			   u.path, u.host);
	if (send(fd, req, req_len, 0) != req_len) {
		close(fd);
		return -EIO;
	}

	rc = 0;
	while (len < sizeof(buf)) {
		ssize_t n = recv(fd, buf + len, sizeof(buf) - len, 0);

		if (n <= 0) {
			rc = -EIO;
			break;
		}
		len += (size_t)n;
		if (header_end == 0) {
			for (size_t i = 0; i + 3 < len; i++) {
				if (buf[i] == '\r' && buf[i + 1] == '\n' &&
				    buf[i + 2] == '\r' && buf[i + 3] == '\n') {
					header_end = i + 4;
					break;
				}
			}
		}
		if (header_end != 0 && len >= header_end + 32) {
			break;
		}
	}
	close(fd);
	if (rc != 0 || header_end == 0 || len < header_end + 32) {
		return rc != 0 ? rc : -EBADMSG;
	}

	if (memcmp(buf, "HTTP/1.", 7) != 0) {
		return -EBADMSG;
	}
	char *sp = memchr(buf, ' ', header_end);
	if (sp == NULL || strtol(sp + 1, NULL, 10) != 200) {
		return -EBADMSG;
	}

	const uint8_t *body = buf + header_end;

	if (sys_get_le32(body) != 0x96f3b83dU) { /* MCUboot image magic */
		return -ENOEXEC;
	}
	*img_size = sys_get_le32(body + 12);
	ver->major = body[20];
	ver->minor = body[21];
	ver->revision = sys_get_le16(body + 22);
	ver->build_num = sys_get_le32(body + 24);
	return 0;
}

static bool fota_version_newer(const struct mcuboot_img_sem_ver *a,
			       const struct mcuboot_img_sem_ver *b)
{
	if (a->major != b->major) {
		return a->major > b->major;
	}
	if (a->minor != b->minor) {
		return a->minor > b->minor;
	}
	if (a->revision != b->revision) {
		return a->revision > b->revision;
	}
	return a->build_num > b->build_num;
}

static int fota_progress_last_pct;

static void fota_progress_cb(const struct fota_http_progress *p, void *user_data)
{
	int pct;

	ARG_UNUSED(user_data);
	if (p->total == 0) {
		return;
	}
	pct = (int)(p->written * 100 / p->total);
	if (pct >= fota_progress_last_pct + 25) {
		fota_progress_last_pct = pct - (pct % 25);
		LOG_INF("FOTA: %d%% (%zu/%zu bytes)", pct, p->written, p->total);
	}
}

static void fota_done_cb(int result, void *user_data)
{
	ARG_UNUSED(user_data);
	fota_download_result = result;
	k_sem_give(&fota_done_sem);
}

static void fota_auto_thread(void *a, void *b, void *c)
{
	const char *url = CONFIG_APP_FOTA_URL;
	struct mcuboot_img_header running;

	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	if (strlen(url) == 0) {
		return;
	}

	/* Wait for DHCP bound. */
	k_sem_take(&net_ready_sem, K_FOREVER);

	if (fota_http_confirm_pending()) {
		LOG_INF("FOTA: running a test image, confirming in %d s",
			CONFIG_APP_FOTA_AUTO_CONFIRM_SECONDS);
		k_sleep(K_SECONDS(CONFIG_APP_FOTA_AUTO_CONFIRM_SECONDS));
		int rc = fota_http_confirm(0);

		LOG_INF("FOTA: running image confirmed (%d)", rc);
	}
	if (boot_read_bank_header(boot_fetch_active_slot(), &running, sizeof(running)) != 0) {
		LOG_WRN("FOTA: cannot read running image header");
		return;
	}

	while (true) {
		struct mcuboot_img_sem_ver remote;
		uint32_t remote_size = 0;
		int rc = fota_peek_remote(url, &remote, &remote_size);

		if (rc != 0) {
			LOG_WRN("FOTA: version check failed (%d)", rc);
		} else if (fota_version_newer(&remote, &running.h.v1.sem_ver)) {
			struct fota_http_download_params params = {
				.url = url,
				.progress_cb = fota_progress_cb,
			};

			LOG_INF("FOTA: server has %u.%u.%u+%u (%u bytes), running %u.%u.%u+%u",
				remote.major, remote.minor, remote.revision, remote.build_num,
				remote_size,
				running.h.v1.sem_ver.major, running.h.v1.sem_ver.minor,
				running.h.v1.sem_ver.revision, running.h.v1.sem_ver.build_num);

			k_sem_reset(&fota_done_sem);
			fota_progress_last_pct = 0;
			rc = fota_http_download_async(&params, fota_done_cb);
			if (rc == 0) {
				k_sem_take(&fota_done_sem, K_FOREVER);
				rc = fota_download_result;
			}
			if (rc == 0) {
				rc = fota_http_apply(0, false);
			}
			if (rc == 0) {
				LOG_INF("FOTA: applied, rebooting into the new image");
				k_sleep(K_MSEC(1000));
				sys_reboot(SYS_REBOOT_COLD);
			}
			LOG_ERR("FOTA: update failed (%d)", rc);
		}
		k_sleep(K_SECONDS(CONFIG_APP_FOTA_POLL_SECONDS));
	}
}

int main(void)
{
	encoder_init();
	imu_init();
	lidar_init();
	odom_init();
	net_mgmt_init_event_callback(&network_callback, network_event_handler,
				     NET_EVENT_WIFI_CONNECT_RESULT |
				     NET_EVENT_WIFI_DISCONNECT_RESULT);
	net_mgmt_add_event_callback(&network_callback);
	net_mgmt_init_event_callback(&ipv4_callback, ipv4_event_handler,
				     NET_EVENT_IPV4_DHCP_BOUND);
	net_mgmt_add_event_callback(&ipv4_callback);

#if defined(CONFIG_ESP_SPIRAM)
	LOG_INF("Octal PSRAM: %u bytes", (unsigned int)esp_psram_get_size());
#endif

	ipm_dev = DEVICE_DT_GET(DT_NODELABEL(ipm0));
	if (device_is_ready(ipm_dev)) {
		ipm_register_callback(ipm_dev, ipm_receive_callback, NULL);
	} else {
		LOG_WRN("ipm0 not ready; APPCPU hello messages unavailable");
	}

	k_thread_create(&udp_thread, udp_stack, UDP_STACK_SIZE, udp_receiver,
			NULL, NULL, NULL, UDP_PRIORITY, 0, K_NO_WAIT);
	k_thread_create(&odom_thread, odom_stack, ODOM_STACK_SIZE, odom_sender,
			NULL, NULL, NULL, ODOM_PRIORITY, 0, K_NO_WAIT);
	k_thread_create(&fota_thread, fota_stack, FOTA_THREAD_STACK_SIZE, fota_auto_thread,
			NULL, NULL, NULL, FOTA_THREAD_PRIORITY, 0, K_NO_WAIT);
	connect_configured_wifi();

	LOG_INF("Firmware version %s", CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION);
	LOG_INF("Encoder firmware ready; use 'encoder stats', 'imu stats', 'lidar stats'");
	while (true) {
		if (k_sem_take(&appcpu_msg_sem, K_SECONDS(1)) == 0) {
			LOG_INF("APPCPU: %s", appcpu_msg);
		}
	}
	return 0;
}
