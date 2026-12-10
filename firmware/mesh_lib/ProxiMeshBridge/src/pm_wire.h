/* pm_wire: ProxiMesh wire codec (IF-WIRE v2). C99, no dynamic allocation,
 * explicit little-endian encoding. See protocol/README.md for field choices. */
#ifndef PM_WIRE_H
#define PM_WIRE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Return codes: >= 0 success (length where noted), < 0 error. */
#define PM_OK 0
#define PM_E_SHORT (-1)   /* buffer too small / input truncated */
#define PM_E_MAGIC (-2)
#define PM_E_VERSION (-3)
#define PM_E_LEN (-4)     /* length inconsistent or out of range */
#define PM_E_FIELD (-5)   /* field value invalid */
#define PM_E_CRC (-6)
#define PM_E_COBS (-7)
#define PM_E_KIND (-8)    /* wrong sub-kind for this message */

#define PM_MAGIC 0x5058u
#define PM_VERSION 2u
#define PM_HEADER_LEN 20u
#define PM_MAX_PAYLOAD 230u
#define PM_MAX_FRAME 250u

/* Header flags */
#define PM_F_E2E_ACK_REQ 0x01u
#define PM_F_IS_RETX 0x02u
#define PM_F_FRAG 0x04u
#define PM_F_AGE_SATURATED 0x08u
#define PM_F_CLASS_SHIFT 4 /* bits 4-5: 0 CONTROL, 1 STATE, 2 BULK */
#define PM_F_GATED 0x40u

/* Node ID roles */
#define PM_NODE_COORDINATOR 254u
#define PM_NODE_BROADCAST 255u

/* Message types (IF-WIRE 4.2) */
#define PM_T_HELLO 0x01u
#define PM_T_RANGE_OBS 0x10u
#define PM_T_POSITION_EST 0x11u
#define PM_T_ZONE_REQUEST 0x31u
#define PM_T_ZONE_GRANT_WAIT 0x32u /* GRANT and WAIT share one code */
#define PM_T_ZONE_RENEW 0x33u
#define PM_T_ZONE_RELEASE 0x35u
#define PM_T_ZONE_CLEARANCE 0x36u
#define PM_T_ZONE_STATUS 0x37u
#define PM_T_ACK 0x3Fu

/* POSE mode / state */
#define PM_MODE_MULTILAT_2D 1u
#define PM_MODE_HALFPLANE_2D 2u
#define PM_MODE_ROUTE_1D 3u
#define PM_MODE_SNAPSHOT_ONLY 4u
#define PM_MODE_SURROGATE 5u
#define PM_STATE_LOST 0u
#define PM_STATE_DEGRADED 1u
#define PM_STATE_VALID 2u

/* Zone sub-kinds / enums */
#define PM_ZK_GRANT 1u
#define PM_ZK_WAIT 2u
#define PM_LEASE_NONE 0u

/* ZONE_STATUS zone_state (IF-COORDINATION 4.10) */
#define PM_ZS_BOOT_GRACE 0u
#define PM_ZS_FREE 1u
#define PM_ZS_GRANTED 2u
#define PM_ZS_CLEARING 3u
#define PM_ZS_UNCERTAIN 4u

/* WAIT reason (IF-COORDINATION 4.9) */
#define PM_WAIT_GRANTED_OTHER 0u
#define PM_WAIT_OCCUPANCY_UNCERTAIN 1u
#define PM_WAIT_REQUESTER_POSE_INVALID 2u
#define PM_WAIT_BOOT_GRACE 3u
#define PM_WAIT_INTRUSION 4u
#define PM_WAIT_QUEUE 5u

/* ZONE_RELEASE reason */
#define PM_REL_EXITED 1u
#define PM_REL_ABORTED_BEFORE_ENTRY 2u

/* ZONE_CLEARANCE basis */
#define PM_CLR_RELEASE_POSITION 1u
#define PM_CLR_RESTART_POSITION 2u
#define PM_CLR_OPERATOR 3u

/* ZONE_STATUS health entry: the coordinator's view of a mobile's estimate.
 * Same codes as the POSE state; a stale estimate reports LOST. */
#define PM_HEALTH_LOST PM_STATE_LOST
#define PM_HEALTH_DEGRADED PM_STATE_DEGRADED
#define PM_HEALTH_VALID PM_STATE_VALID

/* ACK status */
#define PM_ACK_OK 0u
#define PM_ACK_IGNORED 1u /* received and deliberately not acted on */

typedef struct {
    uint8_t net_id, type, flags, origin, dst, tx_node, next_hop;
    uint8_t hop_count, hop_limit;
    uint16_t seq, age_ms, lifetime_ms;
    uint8_t origin_epoch;
    uint8_t payload_len; /* set by pm_frame_encode; checked by decode */
} pm_header;

int pm_header_encode(const pm_header *h, uint8_t *out, size_t cap);
int pm_header_decode(const uint8_t *in, size_t len, pm_header *h);
/* Returns total frame length. */
int pm_frame_encode(const pm_header *h, const uint8_t *payload, size_t n,
                    uint8_t *out, size_t cap);
/* Validates header and exact total length; *payload points into `in`. */
int pm_frame_decode(const uint8_t *in, size_t len, pm_header *h,
                    const uint8_t **payload);

/* ---- Payloads. encode returns payload length; decode returns PM_OK and
 * requires the exact payload length. ---- */

typedef struct {
    uint8_t role_bitmap;
    uint16_t capabilities;
    uint16_t fw_version; /* major<<8 | minor */
    uint32_t uptime_s;
    uint8_t battery_pct, neighbor_count;
    int8_t tx_power_dbm;
    uint8_t rate, channel;
} pm_hello;

typedef struct {
    uint16_t obs_seq;
    uint8_t observer, peer, source, quality;
    int32_t raw_mm, filt_mm; /* filt_mm INT32_MIN if none */
    uint16_t std_mm;
    uint32_t age_us, age_unc_us, origin_ts_us;
    uint8_t clock_dom;
} pm_range_rec;

#define PM_RANGE_MAX 7
typedef struct {
    uint8_t count; /* 1..7 */
    pm_range_rec rec[PM_RANGE_MAX];
} pm_range_obs;

typedef struct {
    uint8_t target, frame_id, mode, state, n_refs;
    uint16_t ref_bitmap;
    int32_t x_mm, y_mm, z_mm;
    uint32_t cov_xx, cov_yy;
    int32_t cov_xy;
    uint32_t age_us, span_us;
    uint16_t age_unc_10us;
    uint8_t estimator_id, est_seq;
} pm_pose_rec;

#define PM_POSE_MAX 2
typedef struct {
    uint8_t count; /* 1..2 */
    pm_pose_rec rec[PM_POSE_MAX];
} pm_position_est;

/* Compact POSE summary carried by zone messages (12 bytes). */
typedef struct {
    uint8_t mode, state;
    int32_t x_mm, y_mm; /* ROUTE_1D: x = along-route s */
    uint16_t age_ms;
} pm_pose_sum;

typedef struct {
    uint32_t req_id;
    uint8_t vehicle, zone, entry_arm, exit_arm;
    uint32_t eta_ms, dwell_ms;
    uint32_t held_lease; /* PM_LEASE_NONE (0) = none */
    pm_pose_sum pose;
    uint16_t req_expiry_ms;
} pm_zone_request;

typedef struct {
    uint32_t req_id, lease_id, lease_ms;
    uint16_t enter_by_ms;
    uint32_t must_exit_by_ms;
} pm_zone_grant;

typedef struct {
    uint32_t req_id;
    uint8_t reason, queue_pos;
    uint16_t retry_after_ms;
} pm_zone_wait;

typedef struct {
    uint32_t held_lease, req_id;
    pm_pose_sum pose;
} pm_zone_renew;

typedef struct {
    uint32_t lease_id;
    uint8_t reason; /* 1 EXITED, 2 ABORTED_BEFORE_ENTRY */
    pm_pose_sum pose;
} pm_zone_release;

typedef struct {
    uint32_t lease_id; /* PM_LEASE_NONE allowed */
    uint8_t basis;     /* 1 RELEASE+POSITION, 2 RESTART+POSITION, 3 OPERATOR */
    uint32_t time_ms;  /* coordinator clock, informational */
} pm_zone_clearance;

typedef struct { uint8_t node, health; } pm_input_health;

#define PM_STATUS_MAX_QUEUE 4
#define PM_STATUS_MAX_HEALTH 8
typedef struct {
    uint16_t epoch, hb_seq;
    uint8_t zone_state, holder; /* holder 0 = none */
    uint32_t lease_id, lease_remaining_ms;
    uint8_t run_enable; /* 0 / 1: the car's only motion permission */
    uint8_t queue_n;
    uint8_t queue[PM_STATUS_MAX_QUEUE];
    uint8_t health_n;
    pm_input_health health[PM_STATUS_MAX_HEALTH];
} pm_zone_status;

typedef struct {
    uint8_t acked_origin, epoch;
    uint16_t acked_id;
    uint8_t acked_type, status;
} pm_ack;

#define PM_DECL(T, name) \
    int pm_##name##_encode(const T *m, uint8_t *out, size_t cap); \
    int pm_##name##_decode(const uint8_t *in, size_t len, T *m)

PM_DECL(pm_hello, hello);
PM_DECL(pm_range_obs, range_obs);
PM_DECL(pm_position_est, position_est);
PM_DECL(pm_zone_request, zone_request);
PM_DECL(pm_zone_grant, zone_grant);
PM_DECL(pm_zone_wait, zone_wait);
PM_DECL(pm_zone_renew, zone_renew);
PM_DECL(pm_zone_release, zone_release);
PM_DECL(pm_zone_clearance, zone_clearance);
PM_DECL(pm_zone_status, zone_status);
PM_DECL(pm_ack, ack);

/* ---- NEIGHBOR_REPORT (0x02, STATE class): u8 count (0..16), then count entries of
 * 6 bytes. Default hop_limit 2 and lifetime 2000 ms (IF-WIRE 4.2); senders may use a
 * larger hop_limit. Maximum payload 1 + 16 * 6 = 97 bytes. ---- */
#define PM_T_NEIGHBOR_REPORT 0x02u
#define PM_NR_MAX 16
#define PM_NR_DEFAULT_HOP_LIMIT 2u
#define PM_NR_LIFETIME_MS 2000u
#define PM_NR_RSSI_UNKNOWN (-128) /* rssi_ewma_dbm: no estimate */
#define PM_NR_HOPS_DIRECT 1u      /* hops: 1 = direct neighbour, >= 2 = routing-table entry */

typedef struct {
    uint8_t node;
    int8_t rssi_ewma_dbm; /* PM_NR_RSSI_UNKNOWN (-128) if unknown */
    uint8_t pdr_q8;       /* 0..255 maps to 0..1; 0 = unknown */
    uint16_t age_ms;      /* since last heard, saturating at 65535 */
    uint8_t hops;
} pm_nbr_entry;

typedef struct {
    uint8_t count; /* 0..16 */
    pm_nbr_entry entry[PM_NR_MAX];
} pm_neighbor_report;

PM_DECL(pm_neighbor_report, neighbor_report);

/* ---- Serial framing: COBS( [link_type][flags][len u16 LE][payload][crc16 LE] ) 0x00 ----
 * CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over link_type..payload. */
#define PM_LINK_MESH_FRAME 1u
#define PM_LINK_BRIDGE_STATUS 2u
#define PM_LINK_HOST_CMD 3u
#define PM_LINK_HOST_TELEMETRY 4u
#define PM_LINK_LOG 5u
#define PM_SERIAL_MAX_PAYLOAD 1024u

uint16_t pm_crc16(const uint8_t *data, size_t n);
/* Both return output length (encode includes the trailing 0x00 delimiter). */
int pm_cobs_encode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);
int pm_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);
/* Worst-case wire size for a payload of n bytes. */
#define PM_SERIAL_WIRE_MAX(n) ((n) + 6u + ((n) + 6u) / 254u + 2u)
int pm_serial_encode(uint8_t link_type, uint8_t flags, const uint8_t *payload,
                     size_t n, uint8_t *out, size_t cap);
/* `in` is one frame, with or without the trailing 0x00. payload copied to
 * `payload` (capacity cap); returns payload length. */
int pm_serial_decode(const uint8_t *in, size_t n, uint8_t *link_type,
                     uint8_t *flags, uint8_t *payload, size_t cap);

/* ---- COMMAND (0x34, CONTROL class; IF-WIRE 4.2, 4.6) ----
 * Payload: command_id u16, target u8 (node ID; 255 = all), opcode u8, args_len u8,
 * args[args_len] with args_len <= 200. A command's identity is (header origin,
 * origin_epoch, command_id); copies of one command carry the same command_id and a
 * receiver acts on each identity at most once. Opcode 1 STOP: args = reason u8.
 * Other opcodes are unassigned. */
#define PM_T_COMMAND 0x34u
#define PM_CMD_MAX_ARGS 200u
#define PM_CMD_TARGET_ALL PM_NODE_BROADCAST

#define PM_OP_STOP 1u
/* STOP reason (args[0]) */
#define PM_STOP_EMERGENCY_BUTTON 1u
#define PM_STOP_OPERATOR 2u

typedef struct {
    uint16_t command_id;
    uint8_t target;   /* node ID, PM_CMD_TARGET_ALL (255) = every node */
    uint8_t opcode;
    uint8_t args_len; /* 0..PM_CMD_MAX_ARGS */
    uint8_t args[PM_CMD_MAX_ARGS];
} pm_command;

PM_DECL(pm_command, command);

#ifdef __cplusplus
}
#endif
#endif
