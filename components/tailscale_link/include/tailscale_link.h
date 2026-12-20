#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "credentials.h"
#include "esp_err.h"
#include "microlink.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    microlink_state_t state;
    bool connected;
    bool auth_failed;
    char vpn_ip_str[16];
    uint32_t vpn_ip;
    int peer_count;
    bool target_direct;
} tailscale_status_t;

/**
 * @brief Initialize and start MicroLink against Tailscale Cloud.
 *        Call after Wi-Fi has obtained an IPv4 address.
 */
esp_err_t tailscale_link_start(const app_credentials_t *creds);

/**
 * @brief Rebind MicroLink sockets after a Wi-Fi roam / IP change.
 */
esp_err_t tailscale_link_rebind(void);

/**
 * @brief Thread-safe status snapshot (also checks direct vs. DERP path to target_ip).
 */
void tailscale_link_get_status(uint32_t target_ip, tailscale_status_t *out);

/**
 * @brief Resolve either a literal "100.x.y.z" IP or a MagicDNS hostname via MicroLink.
 */
uint32_t tailscale_link_resolve_host(const char *host);

/**
 * @brief Access the underlying MicroLink handle for microlink_tcp_* calls.
 */
microlink_t *tailscale_link_get_handle(void);

#ifdef __cplusplus
}
#endif
