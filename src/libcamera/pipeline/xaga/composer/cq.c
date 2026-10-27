// SPDX-License-Identifier: GPL-2.0
#include <errno.h>
#include <string.h>
#include "cq.h"

#define CQ_MAX_VALUES	511u

int cq_init(struct cq *c, void *va, uint64_t iova, unsigned int size)
{
	c->base = va;
	c->iova = iova;
	c->size = size;
	c->desc = va;
	c->val = (uint8_t *)va + size;
	return 0;
}

static int cq_header(struct cq *c, uint32_t reg, unsigned int n,
		     uint64_t val_iova, unsigned int flags)
{
	uint32_t hdr;

	if (n == 0 || n > CQ_MAX_VALUES)
		return -EINVAL;
	if (c->desc + 12 > c->val)
		return -ENOSPC;
	hdr = (reg & 0xffff) | ((n - 1) << 16) | (flags << 27);
	memcpy(c->desc, &hdr, 4);
	memcpy(c->desc + 4, &val_iova, 8);
	c->desc += 12;
	return 0;
}

int cq_append_at(struct cq *c, uint32_t reg, unsigned int n,
		 uint64_t val_iova, unsigned int flags)
{
	while (n) {
		unsigned int chunk = n > CQ_MAX_VALUES ? CQ_MAX_VALUES : n;
		int ret = cq_header(c, reg, chunk, val_iova, flags);

		if (ret)
			return ret;
		reg += chunk * 4;
		val_iova += chunk * 4;
		n -= chunk;
	}
	return 0;
}

int cq_append(struct cq *c, uint32_t reg, const uint32_t *vals,
	      unsigned int n, unsigned int flags)
{
	uint8_t *p;
	uint64_t viova;

	if (n == 0)
		return 0;
	if (n > CQ_MAX_VALUES) {
		int ret = cq_append(c, reg, vals, CQ_MAX_VALUES, flags);

		if (ret)
			return ret;
		return cq_append(c, reg + CQ_MAX_VALUES * 4,
				 vals + CQ_MAX_VALUES, n - CQ_MAX_VALUES,
				 flags);
	}
	p = c->val - n * 4;
	if (p < c->desc + 12)
		return -ENOSPC;
	memcpy(p, vals, n * 4);
	c->val = p;
	viova = c->iova + (uint64_t)(p - c->base);
	return cq_header(c, reg, n, viova, flags);
}

int cq_append_pairs(struct cq *c, const uint32_t *pairs, unsigned int n,
		    unsigned int flags)
{
	unsigned int i = 0;

	while (i < n) {
		unsigned int j = i;

		/* coalesce while addr advances by 4 */
		while (j + 1 < n && pairs[2 * j + 2] == pairs[2 * j] + 4)
			j++;
		if (cq_append(c, pairs[2 * i], &pairs[2 * i + 1],
			      j - i + 1, flags))
			return -ENOSPC;
		i = j + 1;
	}
	return 0;
}

int cq_end(struct cq *c)
{
	uint32_t hdr = 0x06000000;
	uint32_t zero[2] = { 0, 0 };

	if (c->desc + 12 > c->val)
		return -ENOSPC;
	memcpy(c->desc, &hdr, 4);
	memcpy(c->desc + 4, zero, 8);
	c->desc += 12;
	return 0;
}

unsigned int cq_desc_size(const struct cq *c)
{
	return (unsigned int)(c->desc - c->base);
}

unsigned int cq_value_bytes(const struct cq *c)
{
	return (unsigned int)((uint8_t *)c->base + c->size - c->val);
}
