// robu_status.h: what ROBU reports about itself (RCBot3's ROBU3S and ROBU3H packets, once a second)
// and what rc_remote3 measures about the link; shown in the remote's system panel.

#ifndef ROBU_STATUS_H
#define ROBU_STATUS_H

#include <cmath>
#include <string>

// odometer: encoder edges to distance. ASSUMED: a 20-slot encoder disc (both edges of each
// slot counted: 40 a turn) and 65 mm wheels, the usual robot-kit parts; measure and correct
static const double EDGES_PER_TURN = 40, WHEEL_DIAMETER_MM = 65;

// ROBU's Pi, from RCBot3's ROBU3S packets
struct SysInfo {
    double cpu = 0, load1 = 0, ram_used = 0, ram_total = 0, temp = 0, uptime = 0;
    unsigned throttled = 0;
    int wifi_dbm = 0, wifi_link = 0;
    bool has_net = false;                      // the fields below (newer RCBot3)
    double wifi_mbps = 0, tx_kbps = 0, rx_kbps = 0;
    std::string ip, ssid;
};
// ROBU3H (once a second from RCBot3) and what the remote measures itself
struct Health {
    bool has = false;                          // a recent ROBU3H
    double arm_mhz = 0, arm_max_mhz = 0, core_v = 0, sd_used = 0, sd_total = 0;
    unsigned pings = 0, echoes = 0, far = 0, cmd_rx = 0, cmd_expected = 0;
    double rtt_ms = -1;                        // last round trip, -1 none recent
    int down_rx = 0, down_expected = 0;        // telemetry received / sent in the last second
    long edges_l = -1, edges_r = -1;           // encoder edges since RCBot3 started, -1 unknown
    int stalled = 0;                           // bit 1 left, bit 2 right
    bool cam_on = false;
    double fps = 0, drops_s = 0, light = -1, motion = -1;   // light, motion: 0-1, -1 unknown
};

static double edges_to_m(long edges) { return edges / EDGES_PER_TURN * M_PI * WHEEL_DIAMETER_MM / 1000; }

#endif
