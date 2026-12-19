/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <stdint.h>

/* Fixed Rubens preview geometry. One MDLA invocation covers Y and the
 * deinterleaved U/V planes. Replicate one pixel around each plane. */
#define NR_PITCH 1664
#define NR_HEIGHT 1200
#define NR_ROWS (NR_HEIGHT + NR_HEIGHT / 2 + 4)
#define NR_BYTES (NR_PITCH * NR_ROWS)
#define NR_Y (NR_PITCH + 16)
#define NR_U ((NR_HEIGHT + 3) * NR_PITCH + 16)
#define NR_V (NR_U + NR_PITCH / 2)

/* Wire protocol matching src/npu-mt6895/include/npu_proto.h. */
#define NPU_PROTO_MAGIC      0x524e5055u /* "RNPU" */
#define NPU_PROTO_VERSION    1u
#define NPU_DEFAULT_SOCK     "/run/npu-mt6895/npu.sock"
#define NPU_MAX_NAME         64u
#define NPU_MAX_IO           16u
#define NPU_MAX_MODELS       32u
#define NPU_MAX_DIMS         8u
#define NPU_STREAM_RUBENS_NR "rubens-preview-nr"

enum {
	NPU_MSG_STREAM_OPEN = 7,
	NPU_MSG_STREAM_RUN  = 8,
};

struct npu_tensor_desc {
	uint64_t bytes;
	uint32_t rank;
	uint32_t dims[NPU_MAX_DIMS];
	uint32_t dtype;
	uint32_t layout;
	float    scale;
	int32_t  zero_point;
	uint32_t flags;
	uint32_t reserved;
};

struct npu_req {
	uint32_t magic;
	uint32_t version;
	uint32_t type;
	uint32_t flags;
	uint64_t session_id;
	uint64_t alloc_bytes;
	uint32_t num_inputs;
	uint32_t num_outputs;
	char     model_id[NPU_MAX_NAME];
};

struct npu_resp_list {
	uint32_t count;
	char     names[NPU_MAX_MODELS][NPU_MAX_NAME];
};

struct npu_resp_info {
	uint64_t session_id;
	uint32_t num_inputs;
	uint32_t num_outputs;
	uint32_t dmabuf_direct;
	uint32_t reserved;
	struct npu_tensor_desc inputs[NPU_MAX_IO];
	struct npu_tensor_desc outputs[NPU_MAX_IO];
};

struct npu_resp {
	uint32_t magic;
	uint32_t version;
	int32_t  status;
	uint32_t flags;
	uint64_t exec_us;
	union {
		struct npu_resp_list list;
		struct npu_resp_info info;
	} payload;
};
