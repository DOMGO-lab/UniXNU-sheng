/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Clients of the audio DSP (AdspProbe.cpp): a client registers a GLINK channel by name at any time (before or after the DSP is up) and
 * gets its state and messages through callbacks that run on the DSP thread; they must not block (copy what they need and wake their own
 * thread). Sends are queued and go out from the DSP thread, so a caller never waits for the DSP. */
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
 * the DSP's open). Returns null when out of slots or memory. Weak-imported by clients: the DSP code may be absent from a build. */
ShengAdspChannel *sheng_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count, int initiator,
                                     const ShengAdspClient *client, void *context);
/* Returns the current non-zero link epoch while the channel is up, or 0 while disconnected. */
uint64_t sheng_adsp_channel_epoch(ShengAdspChannel *channel);
/* Queues one message (at most SHENG_ADSP_MAX_MESSAGE bytes): 0 queued, -1 queue full or too big, -2 bad arguments. */
int sheng_adsp_send(ShengAdspChannel *channel, const void *data, uint32_t length);
/* Queues one message bound to link epoch (0 disables epoch check), group tag, and per-request id.
 * Returns -3 if epoch != 0 and the channel is down or on a different epoch. */
int sheng_adsp_send_tagged(ShengAdspChannel *channel, const void *data, uint32_t length,
                           uint64_t epoch, uint64_t tag, uint64_t req_id);
/* Cancels queued (not yet sending) messages with the given non-zero tag. Sets *current_cancelled_out = 1
 * only if the specific message with current_req_id (non-zero) was cancelled. */
int sheng_adsp_cancel_tag(ShengAdspChannel *channel, uint64_t tag,
                          uint64_t current_req_id, int *current_cancelled_out);
/* Cancels queued (not yet sending) messages with any non-zero tag != keep_tag (handles coalesced gen hops). */
int sheng_adsp_cancel_other_tags(ShengAdspChannel *channel, uint64_t keep_tag,
                                 uint64_t current_req_id, int *current_cancelled_out);

#ifdef __cplusplus
}
#endif
#endif
