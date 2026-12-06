#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct vbi_ipc_node vbi_ipc_node_t;
typedef struct vbi_ipc_pub vbi_ipc_pub_t;
typedef struct vbi_ipc_sub vbi_ipc_sub_t;

/// Create an iceoryx2 IPC node. Returns NULL on failure.
vbi_ipc_node_t* vbi_ipc_node_create(const char* root_path, const char* node_name);
void vbi_ipc_node_destroy(vbi_ipc_node_t* node);

/// Sleep/wait on iceoryx2 node events up to millis. Returns 1 normally, 0 on interrupt/error.
int vbi_ipc_node_wait_ms(vbi_ipc_node_t* node, uint64_t millis);

/// Open or create a VBI raw pub/sub service and return a publisher handle (or NULL on failure).
vbi_ipc_pub_t* vbi_ipc_pub_open(vbi_ipc_node_t* node, const char* topic, const char* encoding,
                                const char* schema, const char* schema_hash,
                                const char* source_name, uint64_t initial_max_slice_len,
                                uint64_t subscriber_max_buffer_size);
void vbi_ipc_pub_destroy(vbi_ipc_pub_t* pub);

/// Publish raw bytes with 64-byte MsgHeader metadata. Returns 1 on success, 0 on failure.
int vbi_ipc_pub_send(vbi_ipc_pub_t* pub, const void* payload, size_t payload_len,
                     uint64_t sensor_ts_ns, uint64_t trace_id, uint64_t* out_seq);

/// Publish raw bytes with explicit publish timestamp (0 falls back to now_boottime_ns).
int vbi_ipc_pub_send_with_ts(vbi_ipc_pub_t* pub, const void* payload, size_t payload_len,
                             uint64_t sensor_ts_ns, uint64_t pub_ts_ns, uint64_t trace_id,
                             uint64_t* out_seq);

/// Open or create a VBI raw pub/sub service and return a subscriber handle (or NULL on failure).
vbi_ipc_sub_t* vbi_ipc_sub_open(vbi_ipc_node_t* node, const char* topic, const char* encoding,
                                const char* schema, const char* schema_hash,
                                uint64_t subscriber_max_buffer_size);
void vbi_ipc_sub_destroy(vbi_ipc_sub_t* sub);

/// Receive one valid sample from shared memory.
/// Returns:
///   1  : sample copied into out_hdr_64b (if non-null) and out_payload; *out_payload_len set.
///   0  : no sample available.
///  -2  : payload exceeds payload_cap (*out_payload_len updated with required byte size).
///  -1  : invalid arguments or receive error.
int vbi_ipc_sub_receive(vbi_ipc_sub_t* sub, void* out_hdr_64b, void* out_payload,
                        size_t payload_cap, size_t* out_payload_len);

/// Initialize, flush, and shutdown vbi::trace Perfetto tracing for C/Python callers.
int vbi_trace_init(int in_process, size_t ring_capacity);
size_t vbi_trace_export_pending(size_t max_records);
void vbi_trace_shutdown(void);

#ifdef __cplusplus
}
#endif
