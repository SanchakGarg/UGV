#include "pm_wire.h"

#include <string.h>

/* ---- little-endian cursor helpers ---- */
typedef struct { uint8_t *p; size_t cap, pos; int err; } W;
typedef struct { const uint8_t *p; size_t len, pos; int err; } R;

static void w8(W *w, uint32_t v) {
    if (w->pos + 1 > w->cap) { w->err = PM_E_SHORT; return; }
    w->p[w->pos++] = (uint8_t)v;
}
static void w16(W *w, uint32_t v) { w8(w, v); w8(w, v >> 8); }
static void w32(W *w, uint32_t v) { w16(w, v); w16(w, v >> 16); }

static uint32_t r8(R *r) {
    if (r->pos + 1 > r->len) { r->err = PM_E_SHORT; return 0; }
    return r->p[r->pos++];
}
static uint32_t r16(R *r) { uint32_t a = r8(r); return a | (r8(r) << 8); }
static uint32_t r32(R *r) { uint32_t a = r16(r); return a | (r16(r) << 16); }
static int32_t ri32(R *r) { return (int32_t)r32(r); }

static int wend(const W *w) { return w->err ? w->err : (int)w->pos; }
/* Decoders require the exact payload length. */
static int rend(const R *r) {
    if (r->err) return r->err;
    return r->pos == r->len ? PM_OK : PM_E_LEN;
}

/* ---- frame header ---- */
int pm_header_encode(const pm_header *h, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w16(&w, PM_MAGIC); w8(&w, PM_VERSION); w8(&w, h->net_id);
    w8(&w, h->type); w8(&w, h->flags); w8(&w, h->origin); w8(&w, h->dst);
    w8(&w, h->tx_node); w8(&w, h->next_hop); w8(&w, h->hop_count);
    w8(&w, h->hop_limit); w16(&w, h->seq); w16(&w, h->age_ms);
    w16(&w, h->lifetime_ms); w8(&w, h->origin_epoch); w8(&w, h->payload_len);
    if (!w.err && h->payload_len > PM_MAX_PAYLOAD) return PM_E_LEN;
    return wend(&w);
}

int pm_header_decode(const uint8_t *in, size_t len, pm_header *h) {
    R r = {in, len, 0, 0};
    if (len < PM_HEADER_LEN) return PM_E_SHORT;
    if (r16(&r) != PM_MAGIC) return PM_E_MAGIC;
    if (r8(&r) != PM_VERSION) return PM_E_VERSION;
    h->net_id = (uint8_t)r8(&r); h->type = (uint8_t)r8(&r);
    h->flags = (uint8_t)r8(&r); h->origin = (uint8_t)r8(&r);
    h->dst = (uint8_t)r8(&r); h->tx_node = (uint8_t)r8(&r);
    h->next_hop = (uint8_t)r8(&r); h->hop_count = (uint8_t)r8(&r);
    h->hop_limit = (uint8_t)r8(&r); h->seq = (uint16_t)r16(&r);
    h->age_ms = (uint16_t)r16(&r); h->lifetime_ms = (uint16_t)r16(&r);
    h->origin_epoch = (uint8_t)r8(&r); h->payload_len = (uint8_t)r8(&r);
    if (h->payload_len > PM_MAX_PAYLOAD) return PM_E_LEN;
    if (len != PM_HEADER_LEN + (size_t)h->payload_len) return PM_E_LEN;
    if (h->origin == 0 || h->lifetime_ms == 0) return PM_E_FIELD;
    return PM_OK;
}

int pm_frame_encode(const pm_header *h, const uint8_t *payload, size_t n,
                    uint8_t *out, size_t cap) {
    pm_header t = *h;
    if (n > PM_MAX_PAYLOAD) return PM_E_LEN;
    if (cap < PM_HEADER_LEN + n) return PM_E_SHORT;
    t.payload_len = (uint8_t)n;
    int rc = pm_header_encode(&t, out, cap);
    if (rc < 0) return rc;
    if (n) memcpy(out + PM_HEADER_LEN, payload, n);
    return (int)(PM_HEADER_LEN + n);
}

int pm_frame_decode(const uint8_t *in, size_t len, pm_header *h,
                    const uint8_t **payload) {
    int rc = pm_header_decode(in, len, h);
    if (rc < 0) return rc;
    *payload = in + PM_HEADER_LEN;
    return (int)(PM_HEADER_LEN + h->payload_len);
}

/* ---- payloads ---- */
int pm_hello_encode(const pm_hello *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w8(&w, m->role_bitmap); w16(&w, m->capabilities); w16(&w, m->fw_version);
    w32(&w, m->uptime_s); w8(&w, m->battery_pct); w8(&w, m->neighbor_count);
    w8(&w, (uint8_t)m->tx_power_dbm); w8(&w, m->rate); w8(&w, m->channel);
    return wend(&w);
}
int pm_hello_decode(const uint8_t *in, size_t len, pm_hello *m) {
    R r = {in, len, 0, 0};
    m->role_bitmap = (uint8_t)r8(&r); m->capabilities = (uint16_t)r16(&r);
    m->fw_version = (uint16_t)r16(&r); m->uptime_s = r32(&r);
    m->battery_pct = (uint8_t)r8(&r); m->neighbor_count = (uint8_t)r8(&r);
    m->tx_power_dbm = (int8_t)r8(&r); m->rate = (uint8_t)r8(&r);
    m->channel = (uint8_t)r8(&r);
    return rend(&r);
}

int pm_range_obs_encode(const pm_range_obs *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    if (m->count < 1 || m->count > PM_RANGE_MAX) return PM_E_FIELD;
    w8(&w, m->count); w8(&w, 0);
    for (unsigned i = 0; i < m->count; i++) {
        const pm_range_rec *x = &m->rec[i];
        w16(&w, x->obs_seq); w8(&w, x->observer); w8(&w, x->peer);
        w8(&w, x->source); w8(&w, x->quality); w32(&w, (uint32_t)x->raw_mm);
        w32(&w, (uint32_t)x->filt_mm); w16(&w, x->std_mm); w32(&w, x->age_us);
        w32(&w, x->age_unc_us); w32(&w, x->origin_ts_us); w8(&w, x->clock_dom);
    }
    return wend(&w);
}
int pm_range_obs_decode(const uint8_t *in, size_t len, pm_range_obs *m) {
    R r = {in, len, 0, 0};
    m->count = (uint8_t)r8(&r);
    if (r.err) return r.err;
    if (m->count < 1 || m->count > PM_RANGE_MAX) return PM_E_FIELD;
    if (r8(&r) != 0) return PM_E_FIELD;
    for (unsigned i = 0; i < m->count; i++) {
        pm_range_rec *x = &m->rec[i];
        x->obs_seq = (uint16_t)r16(&r); x->observer = (uint8_t)r8(&r);
        x->peer = (uint8_t)r8(&r); x->source = (uint8_t)r8(&r);
        x->quality = (uint8_t)r8(&r); x->raw_mm = ri32(&r);
        x->filt_mm = ri32(&r); x->std_mm = (uint16_t)r16(&r);
        x->age_us = r32(&r); x->age_unc_us = r32(&r);
        x->origin_ts_us = r32(&r); x->clock_dom = (uint8_t)r8(&r);
    }
    return rend(&r);
}

int pm_position_est_encode(const pm_position_est *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    if (m->count < 1 || m->count > PM_POSE_MAX) return PM_E_FIELD;
    w8(&w, m->count); w8(&w, 0);
    for (unsigned i = 0; i < m->count; i++) {
        const pm_pose_rec *x = &m->rec[i];
        w8(&w, x->target); w8(&w, x->frame_id); w8(&w, x->mode);
        w8(&w, x->state); w8(&w, x->n_refs); w16(&w, x->ref_bitmap);
        w32(&w, (uint32_t)x->x_mm); w32(&w, (uint32_t)x->y_mm);
        w32(&w, (uint32_t)x->z_mm); w32(&w, x->cov_xx); w32(&w, x->cov_yy);
        w32(&w, (uint32_t)x->cov_xy); w32(&w, x->age_us); w32(&w, x->span_us);
        w16(&w, x->age_unc_10us); w8(&w, x->estimator_id); w8(&w, x->est_seq);
    }
    return wend(&w);
}
int pm_position_est_decode(const uint8_t *in, size_t len, pm_position_est *m) {
    R r = {in, len, 0, 0};
    m->count = (uint8_t)r8(&r);
    if (r.err) return r.err;
    if (m->count < 1 || m->count > PM_POSE_MAX) return PM_E_FIELD;
    if (r8(&r) != 0) return PM_E_FIELD;
    for (unsigned i = 0; i < m->count; i++) {
        pm_pose_rec *x = &m->rec[i];
        x->target = (uint8_t)r8(&r); x->frame_id = (uint8_t)r8(&r);
        x->mode = (uint8_t)r8(&r); x->state = (uint8_t)r8(&r);
        x->n_refs = (uint8_t)r8(&r); x->ref_bitmap = (uint16_t)r16(&r);
        x->x_mm = ri32(&r); x->y_mm = ri32(&r); x->z_mm = ri32(&r);
        x->cov_xx = r32(&r); x->cov_yy = r32(&r); x->cov_xy = ri32(&r);
        x->age_us = r32(&r); x->span_us = r32(&r);
        x->age_unc_10us = (uint16_t)r16(&r);
        x->estimator_id = (uint8_t)r8(&r); x->est_seq = (uint8_t)r8(&r);
    }
    return rend(&r);
}

static void w_pose(W *w, const pm_pose_sum *p) {
    w8(w, p->mode); w8(w, p->state); w32(w, (uint32_t)p->x_mm);
    w32(w, (uint32_t)p->y_mm); w16(w, p->age_ms);
}
static void r_pose(R *r, pm_pose_sum *p) {
    p->mode = (uint8_t)r8(r); p->state = (uint8_t)r8(r); p->x_mm = ri32(r);
    p->y_mm = ri32(r); p->age_ms = (uint16_t)r16(r);
}

int pm_zone_request_encode(const pm_zone_request *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w32(&w, m->req_id); w8(&w, m->vehicle); w8(&w, m->zone);
    w8(&w, m->entry_arm); w8(&w, m->exit_arm); w32(&w, m->eta_ms);
    w32(&w, m->dwell_ms); w32(&w, m->held_lease); w_pose(&w, &m->pose);
    w16(&w, m->req_expiry_ms);
    return wend(&w);
}
int pm_zone_request_decode(const uint8_t *in, size_t len, pm_zone_request *m) {
    R r = {in, len, 0, 0};
    m->req_id = r32(&r); m->vehicle = (uint8_t)r8(&r); m->zone = (uint8_t)r8(&r);
    m->entry_arm = (uint8_t)r8(&r); m->exit_arm = (uint8_t)r8(&r);
    m->eta_ms = r32(&r); m->dwell_ms = r32(&r); m->held_lease = r32(&r);
    r_pose(&r, &m->pose); m->req_expiry_ms = (uint16_t)r16(&r);
    return rend(&r);
}

int pm_zone_grant_encode(const pm_zone_grant *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w8(&w, PM_ZK_GRANT); w32(&w, m->req_id); w32(&w, m->lease_id);
    w32(&w, m->lease_ms); w16(&w, m->enter_by_ms); w32(&w, m->must_exit_by_ms);
    return wend(&w);
}
int pm_zone_grant_decode(const uint8_t *in, size_t len, pm_zone_grant *m) {
    R r = {in, len, 0, 0};
    if (r8(&r) != PM_ZK_GRANT) return r.err ? r.err : PM_E_KIND;
    m->req_id = r32(&r); m->lease_id = r32(&r); m->lease_ms = r32(&r);
    m->enter_by_ms = (uint16_t)r16(&r); m->must_exit_by_ms = r32(&r);
    return rend(&r);
}

int pm_zone_wait_encode(const pm_zone_wait *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w8(&w, PM_ZK_WAIT); w32(&w, m->req_id); w8(&w, m->reason);
    w8(&w, m->queue_pos); w16(&w, m->retry_after_ms);
    return wend(&w);
}
int pm_zone_wait_decode(const uint8_t *in, size_t len, pm_zone_wait *m) {
    R r = {in, len, 0, 0};
    if (r8(&r) != PM_ZK_WAIT) return r.err ? r.err : PM_E_KIND;
    m->req_id = r32(&r); m->reason = (uint8_t)r8(&r);
    m->queue_pos = (uint8_t)r8(&r); m->retry_after_ms = (uint16_t)r16(&r);
    return rend(&r);
}

int pm_zone_renew_encode(const pm_zone_renew *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w32(&w, m->held_lease); w32(&w, m->req_id); w_pose(&w, &m->pose);
    return wend(&w);
}
int pm_zone_renew_decode(const uint8_t *in, size_t len, pm_zone_renew *m) {
    R r = {in, len, 0, 0};
    m->held_lease = r32(&r); m->req_id = r32(&r); r_pose(&r, &m->pose);
    return rend(&r);
}

int pm_zone_release_encode(const pm_zone_release *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w32(&w, m->lease_id); w8(&w, m->reason); w_pose(&w, &m->pose);
    return wend(&w);
}
int pm_zone_release_decode(const uint8_t *in, size_t len, pm_zone_release *m) {
    R r = {in, len, 0, 0};
    m->lease_id = r32(&r); m->reason = (uint8_t)r8(&r); r_pose(&r, &m->pose);
    return rend(&r);
}

int pm_zone_clearance_encode(const pm_zone_clearance *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w32(&w, m->lease_id); w8(&w, m->basis); w32(&w, m->time_ms);
    return wend(&w);
}
int pm_zone_clearance_decode(const uint8_t *in, size_t len, pm_zone_clearance *m) {
    R r = {in, len, 0, 0};
    m->lease_id = r32(&r); m->basis = (uint8_t)r8(&r); m->time_ms = r32(&r);
    return rend(&r);
}

int pm_zone_status_encode(const pm_zone_status *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    if (m->queue_n > PM_STATUS_MAX_QUEUE || m->health_n > PM_STATUS_MAX_HEALTH)
        return PM_E_FIELD;
    w16(&w, m->epoch); w16(&w, m->hb_seq); w8(&w, m->zone_state);
    w8(&w, m->holder); w32(&w, m->lease_id); w32(&w, m->lease_remaining_ms);
    w8(&w, m->run_enable); w8(&w, m->queue_n);
    for (unsigned i = 0; i < m->queue_n; i++) w8(&w, m->queue[i]);
    w8(&w, m->health_n);
    for (unsigned i = 0; i < m->health_n; i++) {
        w8(&w, m->health[i].node); w8(&w, m->health[i].health);
    }
    return wend(&w);
}
int pm_zone_status_decode(const uint8_t *in, size_t len, pm_zone_status *m) {
    R r = {in, len, 0, 0};
    m->epoch = (uint16_t)r16(&r); m->hb_seq = (uint16_t)r16(&r);
    m->zone_state = (uint8_t)r8(&r); m->holder = (uint8_t)r8(&r);
    m->lease_id = r32(&r); m->lease_remaining_ms = r32(&r);
    m->run_enable = (uint8_t)r8(&r); m->queue_n = (uint8_t)r8(&r);
    if (r.err) return r.err;
    if (m->queue_n > PM_STATUS_MAX_QUEUE) return PM_E_FIELD;
    for (unsigned i = 0; i < m->queue_n; i++) m->queue[i] = (uint8_t)r8(&r);
    m->health_n = (uint8_t)r8(&r);
    if (r.err) return r.err;
    if (m->health_n > PM_STATUS_MAX_HEALTH) return PM_E_FIELD;
    for (unsigned i = 0; i < m->health_n; i++) {
        m->health[i].node = (uint8_t)r8(&r);
        m->health[i].health = (uint8_t)r8(&r);
    }
    return rend(&r);
}

int pm_ack_encode(const pm_ack *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    w8(&w, m->acked_origin); w8(&w, m->epoch); w16(&w, m->acked_id);
    w8(&w, m->acked_type); w8(&w, m->status);
    return wend(&w);
}
int pm_ack_decode(const uint8_t *in, size_t len, pm_ack *m) {
    R r = {in, len, 0, 0};
    m->acked_origin = (uint8_t)r8(&r); m->epoch = (uint8_t)r8(&r);
    m->acked_id = (uint16_t)r16(&r); m->acked_type = (uint8_t)r8(&r);
    m->status = (uint8_t)r8(&r);
    return rend(&r);
}

/* ---- NEIGHBOR_REPORT: [count u8][count x {node u8, rssi i8, pdr_q8 u8, age_ms u16, hops u8}] ---- */
int pm_neighbor_report_encode(const pm_neighbor_report *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    if (m->count > PM_NR_MAX) return PM_E_FIELD;
    w8(&w, m->count);
    for (unsigned i = 0; i < m->count; i++) {
        const pm_nbr_entry *x = &m->entry[i];
        w8(&w, x->node); w8(&w, (uint8_t)x->rssi_ewma_dbm); w8(&w, x->pdr_q8);
        w16(&w, x->age_ms); w8(&w, x->hops);
    }
    return wend(&w);
}
int pm_neighbor_report_decode(const uint8_t *in, size_t len, pm_neighbor_report *m) {
    R r = {in, len, 0, 0};
    m->count = (uint8_t)r8(&r);
    if (r.err) return r.err;
    if (m->count > PM_NR_MAX) return PM_E_FIELD;
    for (unsigned i = 0; i < m->count; i++) {
        pm_nbr_entry *x = &m->entry[i];
        x->node = (uint8_t)r8(&r); x->rssi_ewma_dbm = (int8_t)r8(&r);
        x->pdr_q8 = (uint8_t)r8(&r); x->age_ms = (uint16_t)r16(&r);
        x->hops = (uint8_t)r8(&r);
    }
    return rend(&r);
}

/* ---- CRC-16/CCITT-FALSE ---- */
uint16_t pm_crc16(const uint8_t *d, size_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*d++ << 8);
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

/* ---- COBS ---- */
int pm_cobs_encode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
    size_t o = 1, code_at = 0;
    uint8_t code = 1;
    if (cap < 1) return PM_E_SHORT;
    for (size_t i = 0; i < n; i++) {
        if (in[i] == 0) {
            out[code_at] = code; code = 1; code_at = o;
            if (o >= cap) return PM_E_SHORT;
            o++;
        } else {
            if (o >= cap) return PM_E_SHORT;
            out[o++] = in[i]; code++;
            if (code == 0xFF) {
                out[code_at] = code; code = 1; code_at = o;
                if (o >= cap) return PM_E_SHORT;
                o++;
            }
        }
    }
    out[code_at] = code;
    if (o >= cap) return PM_E_SHORT;
    out[o++] = 0; /* delimiter */
    return (int)o;
}

int pm_cobs_decode(const uint8_t *in, size_t n, uint8_t *out, size_t cap) {
    size_t i = 0, o = 0;
    if (n && in[n - 1] == 0) n--;
    while (i < n) {
        uint8_t code = in[i++];
        if (code == 0) return PM_E_COBS;
        for (uint8_t k = 1; k < code; k++) {
            if (i >= n || in[i] == 0) return PM_E_COBS;
            if (o >= cap) return PM_E_SHORT;
            out[o++] = in[i++];
        }
        if (code != 0xFF && i < n) {
            if (o >= cap) return PM_E_SHORT;
            out[o++] = 0;
        }
    }
    return (int)o;
}

int pm_serial_encode(uint8_t link_type, uint8_t flags, const uint8_t *payload,
                     size_t n, uint8_t *out, size_t cap) {
    uint8_t raw[PM_SERIAL_MAX_PAYLOAD + 6];
    if (n > PM_SERIAL_MAX_PAYLOAD) return PM_E_LEN;
    raw[0] = link_type; raw[1] = flags;
    raw[2] = (uint8_t)n; raw[3] = (uint8_t)(n >> 8);
    if (n) memcpy(raw + 4, payload, n);
    uint16_t crc = pm_crc16(raw, 4 + n);
    raw[4 + n] = (uint8_t)crc; raw[5 + n] = (uint8_t)(crc >> 8);
    return pm_cobs_encode(raw, n + 6, out, cap);
}

int pm_serial_decode(const uint8_t *in, size_t n, uint8_t *link_type,
                     uint8_t *flags, uint8_t *payload, size_t cap) {
    uint8_t raw[PM_SERIAL_MAX_PAYLOAD + 6];
    int rc = pm_cobs_decode(in, n, raw, sizeof raw);
    if (rc < 0) return rc;
    size_t m = (size_t)rc;
    if (m < 6) return PM_E_SHORT;
    size_t len = raw[2] | ((size_t)raw[3] << 8);
    if (m != len + 6) return PM_E_LEN;
    uint16_t crc = (uint16_t)(raw[m - 2] | (raw[m - 1] << 8));
    if (pm_crc16(raw, m - 2) != crc) return PM_E_CRC;
    if (len > cap) return PM_E_SHORT;
    *link_type = raw[0]; *flags = raw[1];
    if (len) memcpy(payload, raw + 4, len);
    return (int)len;
}

/* ---- COMMAND: [command_id u16][target u8][opcode u8][args_len u8][args] ---- */
int pm_command_encode(const pm_command *m, uint8_t *out, size_t cap) {
    W w = {out, cap, 0, 0};
    if (m->args_len > PM_CMD_MAX_ARGS) return PM_E_FIELD;
    w16(&w, m->command_id); w8(&w, m->target); w8(&w, m->opcode); w8(&w, m->args_len);
    for (unsigned i = 0; i < m->args_len; i++) w8(&w, m->args[i]);
    return wend(&w);
}
int pm_command_decode(const uint8_t *in, size_t len, pm_command *m) {
    R r = {in, len, 0, 0};
    m->command_id = (uint16_t)r16(&r); m->target = (uint8_t)r8(&r);
    m->opcode = (uint8_t)r8(&r); m->args_len = (uint8_t)r8(&r);
    if (r.err) return r.err;
    if (m->args_len > PM_CMD_MAX_ARGS) return PM_E_FIELD;
    for (unsigned i = 0; i < m->args_len; i++) m->args[i] = (uint8_t)r8(&r);
    return rend(&r);
}
