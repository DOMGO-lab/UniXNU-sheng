/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Clients of the audio DSP (AdspProbe.cpp): a client registers a GLINK channel by name at any time (before or after the DSP is up) and
 * gets its state and messages through nonblocking DSP callbacks. IPCRTR has a dedicated worker for file operations.
 * Sends are queued and go out from the DSP thread, so a caller never waits for the DSP. */
#ifndef SHENG_ADSP_H
#define SHENG_ADSP_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define SHENG_ADSP_MAX_MESSAGE 1200u

typedef struct ShengAdspChannel ShengAdspChannel;
typedef struct {
    void (*state)(void *context, int up);
    void (*receive)(void *context, const uint8_t *data, uint32_t length);
} ShengAdspClient;

/* Registers the channel; intent_size/intent_count are the receive buffers offered to the DSP. initiator: we open it (otherwise we answer
 * the DSP's open). Returns null when out of slots or memory. Optional clients weak-import each entry point they use. */
ShengAdspChannel *sheng_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count, int initiator,
                                     const ShengAdspClient *client, void *context);
/* Returns the current non-zero link epoch while the channel is up, or 0 while disconnected. */
uint64_t sheng_adsp_channel_epoch(ShengAdspChannel *channel);
/* The single published word is zero while down, otherwise the live epoch. */
void sheng_adsp_channel_snapshot(ShengAdspChannel *channel, int *link_up_out, uint64_t *epoch_out);
/* Queues one message (at most SHENG_ADSP_MAX_MESSAGE bytes): 0 queued, -1 queue full or too big, -2 bad arguments.
 * Legacy entry (epoch/tag/req_id/deadline all zero). Prefer send_tagged / send_epoch for reconnect-safe traffic. */
int sheng_adsp_send(ShengAdspChannel *channel, const void *data, uint32_t length);
/* Queues one message bound to a REQUIRED non-zero link epoch, group tag, and per-request id.
 * Returns -3 if epoch is 0, or the channel is down / on a different epoch (I4-3). */
int sheng_adsp_send_tagged(ShengAdspChannel *channel, const void *data, uint32_t length,
                           uint64_t epoch, uint64_t tag, uint64_t req_id);
/* Same as send_tagged plus an absolute deadline_ms (0 = none) checked at actual GLINK submit (I4-7). */
int sheng_adsp_send_tagged_deadline(ShengAdspChannel *channel, const void *data, uint32_t length,
                                    uint64_t epoch, uint64_t tag, uint64_t req_id, uint64_t deadline_ms);
/* Queues with required non-zero epoch and zero tag (UCSI / DP / notify / FastRPC). */
int sheng_adsp_send_epoch(ShengAdspChannel *channel, const void *data, uint32_t length, uint64_t epoch);
/* One outstanding request per ticket. The caller keeps it alive until a terminal
 * result or synchronous cancellation. Only the DSP publishes SUBMITTED.
 * Optional version and status words must match at FIFO commit. Their owners
 * serialize changes through the policy lock and keep both words alive. */
enum { SHENG_TX_IDLE, SHENG_TX_QUEUED, SHENG_TX_SUBMITTED, SHENG_TX_DROPPED };
typedef struct {
    volatile uint32_t result;
    uint64_t submitted_id;
    const volatile uint64_t *version;
    uint64_t expected;
    const volatile uint64_t *status;
    uint64_t pending;
} ShengAdspTx;
static inline uint32_t sheng_adsp_result(const ShengAdspTx *tx)
{
    return __atomic_load_n(&tx->result, __ATOMIC_ACQUIRE);
}
static inline void sheng_adsp_complete(ShengAdspTx *tx, uint32_t result)
{
    if (tx) __atomic_store_n(&tx->result, result, __ATOMIC_RELEASE);
}
int sheng_adsp_send_tracked(ShengAdspChannel *, const void *, uint32_t, uint64_t epoch,
                            uint64_t tag, uint64_t req_id, uint64_t deadline_ms, ShengAdspTx *);
void sheng_adsp_request_reopen(ShengAdspChannel *, uint64_t epoch);
/* Serialize policy publication with the nonblocking GLINK FIFO commit. */
void sheng_adsp_policy_lock(void);
void sheng_adsp_policy_unlock(void);

/* Cancels MsgQueued matches immediately and marks MsgSending with cancel_pending (B4-1). */
int sheng_adsp_cancel_tag(ShengAdspChannel *channel, uint64_t tag,
                          uint64_t current_req_id, int *current_cancelled_out);
/* Cancels any non-zero tag != keep_tag (including MsgSending via cancel_pending). */
int sheng_adsp_cancel_other_tags(ShengAdspChannel *channel, uint64_t keep_tag,
                                 uint64_t current_req_id, int *current_cancelled_out);
/* Cancels every queued/sending message on the channel (I4-5 / M4-1 reclaim). */
int sheng_adsp_cancel_all(ShengAdspChannel *channel);
/* I6-4: cancels one specific req_id; returns SHENG_ADSP_CANCEL_NONE / REMOVED / IN_FLIGHT. */
int sheng_adsp_cancel_req_id(ShengAdspChannel *channel, uint64_t req_id);
/* I6-3: registers an optional atomic pm_desired word checked at GLINK submit boundary. */
void sheng_adsp_set_tag_guard(ShengAdspChannel *channel, const volatile uint64_t *pm_desired_ptr,
                              uint64_t normal_tag);

#ifdef __cplusplus
}
#endif
#endif
