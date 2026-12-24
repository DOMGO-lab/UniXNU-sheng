/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure C helpers for ADSP TX queue message lifecycle. Shared by AdspProbe.cpp and host tests so
 * MsgSending/cancel/Again/Fail/deadline races are exercised against the same state machine as production. */
#ifndef SHENG_ADSP_QUEUE_H
#define SHENG_ADSP_QUEUE_H
#include <stdint.h>

enum {
    SHENG_ADSP_MSG_QUEUED = 0,
    SHENG_ADSP_MSG_SENDING = 1,
    SHENG_ADSP_MSG_CANCELLED = 2
};

enum {
    SHENG_ADSP_SEND_OK = 0,
    SHENG_ADSP_SEND_AGAIN = 1,
    SHENG_ADSP_SEND_FAIL = 2
};

enum {
    SHENG_ADSP_AFTER_KEEP = 0,      /* re-queue (MsgQueued) ONLY for recoverable AGAIN */
    SHENG_ADSP_AFTER_DROP = 1,      /* cancelled / stale / unrecoverable FAIL: drop without re-queue */
    SHENG_ADSP_AFTER_DEQUEUE = 2    /* successfully submitted */
};

/* B5-3: distinguish confirmed pre-submit removal from in-flight MsgSending cancellation. */
enum {
    SHENG_ADSP_CANCEL_NONE = 0,      /* current_req_id not found in queue */
    SHENG_ADSP_CANCEL_REMOVED = 1,   /* confirmed MsgQueued -> removed before GLINK submit */
    SHENG_ADSP_CANCEL_IN_FLIGHT = 2  /* was MsgSending -> cancel_pending set; outcome unknown on wire */
};

typedef struct {
    uint32_t length;
    uint8_t  state;
    uint8_t  cancel_pending;
    uint64_t epoch;
    uint64_t tag;
    uint64_t req_id;
    uint64_t deadline_ms;
} ShengAdspMsgMeta;

static inline int sheng_adsp_msg_is_stale(const ShengAdspMsgMeta *m, int link_up, uint64_t link_epoch,
                                          uint64_t now_ms)
{
    if (!m) return 1;
    if (m->state == SHENG_ADSP_MSG_CANCELLED || m->length == 0u) return 1;
    if (m->cancel_pending) return 1;
    if (m->epoch != 0u && (!link_up || m->epoch != link_epoch)) return 1;
    if (m->deadline_ms != 0u && now_ms != 0u && now_ms >= m->deadline_ms) return 1;
    return 0;
}

/* B5-3: MsgQueued sets *current_cancelled_out = SHENG_ADSP_CANCEL_REMOVED;
 * MsgSending sets cancel_pending = 1 and *current_cancelled_out = SHENG_ADSP_CANCEL_IN_FLIGHT
 * so callers NEVER treat an in-flight TX as cleanly unsent before wire outcome is known. */
static inline int sheng_adsp_msg_request_cancel(ShengAdspMsgMeta *m, uint64_t tag, uint64_t keep_tag,
                                                int cancel_other, uint64_t current_req_id,
                                                int *current_cancelled_out)
{
    if (!m || m->length == 0u) return 0;
    if (m->state != SHENG_ADSP_MSG_QUEUED && m->state != SHENG_ADSP_MSG_SENDING) return 0;
    if (m->tag == 0u) return 0;
    if (cancel_other) {
        if (m->tag == keep_tag) return 0;
    } else {
        if (m->tag != tag) return 0;
    }
    const int is_cur = (current_cancelled_out && current_req_id != 0u && m->req_id == current_req_id);
    if (m->state == SHENG_ADSP_MSG_SENDING) {
        m->cancel_pending = 1u;
        if (is_cur) *current_cancelled_out = SHENG_ADSP_CANCEL_IN_FLIGHT;
        return 1;
    }
    if (is_cur) *current_cancelled_out = SHENG_ADSP_CANCEL_REMOVED;
    m->state = SHENG_ADSP_MSG_CANCELLED;
    m->length = 0u;
    m->tag = 0u;
    m->req_id = 0u;
    m->cancel_pending = 0u;
    m->deadline_ms = 0u;
    return 1;
}

/* I5-10: ONLY SHENG_ADSP_SEND_AGAIN may re-queue; SHENG_ADSP_SEND_FAIL always drops. */
/* I6-3: validates message tag against live pm_desired word right before GLINK FIFO submit.
 * Returns 1 if valid to submit, 0 if stale (must drop). */
static inline int sheng_adsp_msg_tag_valid(const ShengAdspMsgMeta *m, uint64_t pm_desired,
                                           uint64_t normal_tag_bit)
{
    if (!m || m->tag == 0u) return 1;
    const uint64_t gen_mask = (UINT64_C(1) << 56) - 1u;
    const uint32_t want_sleep = (uint32_t)(pm_desired & 1u);
    const uint64_t pm_gen = (pm_desired >> 1) & gen_mask;
    if (normal_tag_bit != 0u && (m->tag & normal_tag_bit) != 0u) {
        /* I7-5: normal policy write carries its awake generation in bits 0..55;
         * coalesced sleep->wake advances pm_gen and invalidates stale pre-sleep normal writes! */
        const uint64_t msg_gen = m->tag & gen_mask;
        if (want_sleep != 0u) return 0;
        /* I8-4: strict generation match including gen 0 so pre-sleep gen 0 writes cannot cross first sleep/wake! */
        if (msg_gen != pm_gen) return 0;
        return 1;
    }
    /* Sleep-tagged packet: valid ONLY while PM still wants sleep for this exact generation. */
    return (want_sleep != 0u && pm_gen == m->tag) ? 1 : 0;
}

/* I6-4: cancels one specific req_id; returns SHENG_ADSP_CANCEL_NONE / REMOVED / IN_FLIGHT. */
static inline int sheng_adsp_msg_request_cancel_req_id(ShengAdspMsgMeta *m, uint64_t req_id)
{
    if (!m || req_id == 0u || m->length == 0u || m->req_id != req_id) return SHENG_ADSP_CANCEL_NONE;
    if (m->state == SHENG_ADSP_MSG_QUEUED) {
        m->state = SHENG_ADSP_MSG_CANCELLED;
        m->length = 0u;
        m->cancel_pending = 0u;
        m->tag = 0u;
        m->req_id = 0u;
        m->deadline_ms = 0u;
        return SHENG_ADSP_CANCEL_REMOVED;
    }
    if (m->state == SHENG_ADSP_MSG_SENDING) {
        m->cancel_pending = 1u;
        return SHENG_ADSP_CANCEL_IN_FLIGHT;
    }
    return SHENG_ADSP_CANCEL_NONE;
}

static inline int sheng_adsp_msg_after_send(ShengAdspMsgMeta *m, int send_rc, int link_up,
                                            uint64_t link_epoch, uint64_t now_ms)
{
    if (!m) return SHENG_ADSP_AFTER_DROP;
    if (send_rc == SHENG_ADSP_SEND_OK) {
        m->state = SHENG_ADSP_MSG_CANCELLED;
        m->length = 0u;
        m->cancel_pending = 0u;
        return SHENG_ADSP_AFTER_DEQUEUE;
    }
    if (send_rc != SHENG_ADSP_SEND_AGAIN || m->cancel_pending ||
        sheng_adsp_msg_is_stale(m, link_up, link_epoch, now_ms)) {
        m->state = SHENG_ADSP_MSG_CANCELLED;
        m->length = 0u;
        m->tag = 0u;
        m->req_id = 0u;
        m->cancel_pending = 0u;
        m->deadline_ms = 0u;
        return SHENG_ADSP_AFTER_DROP;
    }
    m->state = SHENG_ADSP_MSG_QUEUED;
    return SHENG_ADSP_AFTER_KEEP;
}

#endif
