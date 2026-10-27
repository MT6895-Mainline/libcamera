/* SPDX-License-Identifier: GPL-2.0 */
/*
 * CQ descriptor emitter, reconstructed from libccd.so
 * cq_append_desc / cq_append_with_values / cq_append_with_pairs /
 * cq_append_desc_end (isp/ghidra/ccd_cq.txt).
 *
 * Layout inside one work-buffer entry: descriptors grow up from the base,
 * values are packed down from the end.  A descriptor is 12 bytes:
 *   u32 hdr   = reg | ((n-1) << 16) | (flags << 27)
 *   u64 iova  = bus address of the first value word
 * Registers are coalesced by the caller (cq_append_with_pairs); runs longer
 * than 511 values are split into chained descriptors with reg += 4*511.
 */
#ifndef XAGA_CQ_H
#define XAGA_CQ_H

#include <stdint.h>
#include <stddef.h>

struct cq {
	uint8_t *base;
	uint64_t iova;
	unsigned int size;
	uint8_t *desc;		/* next descriptor slot */
	uint8_t *val;		/* next free value slot (grows down) */
};

int cq_init(struct cq *c, void *va, uint64_t iova, unsigned int size);
int cq_append(struct cq *c, uint32_t reg, const uint32_t *vals,
	      unsigned int n, unsigned int flags);
int cq_append_at(struct cq *c, uint32_t reg, unsigned int n,
		 uint64_t val_iova, unsigned int flags);
int cq_append_pairs(struct cq *c, const uint32_t *pairs, unsigned int n,
		    unsigned int flags);
int cq_end(struct cq *c);
unsigned int cq_desc_size(const struct cq *c);
unsigned int cq_value_bytes(const struct cq *c);

#endif
