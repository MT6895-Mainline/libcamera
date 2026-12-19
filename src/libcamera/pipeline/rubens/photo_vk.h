/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <memory>

namespace libcamera {

struct RubensFusion;

/* A separate device context owned by the still worker. The mapped result
 * stays valid until the next merge or destruction of this instance. */
class RubensVulkanFusion
{
public:
	RubensVulkanFusion();
	~RubensVulkanFusion();

	const float *merge(const RubensFusion &burst);

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} /* namespace libcamera */
