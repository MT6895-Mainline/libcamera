/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "photo_worker.h"
#include "devices.h"

#include <utility>

#include <libcamera/framebuffer.h>

#include "libcamera/internal/dma_buf_allocator.h"
#include "libcamera/internal/mapped_framebuffer.h"

namespace libcamera {

RubensPhotoWorker::~RubensPhotoWorker()
{
	stop();
}

void RubensPhotoWorker::start(const Size &size, unsigned int srcStride, unsigned int dstStride,
			      std::function<void()> notify)
{
	stop();
	stopping_ = false;
	thread_ = std::thread([this, size, srcStride, dstStride, notify = std::move(notify)] {
		RubensPhoto fusion;
		for (;;) {
			Job job;
			{
				std::unique_lock lock(mutex_);
				wake_.wait(lock, [this] { return stopping_ || !pending_.empty(); });
				if (stopping_)
					return;
				job = std::move(pending_.front());
				pending_.pop();
			}

			size_t bytesY = 0;
			size_t total = rubensNv12Length(job.buffer, dstStride, size);
			if (total && job.buffer->planes().size() == 2) {
				MappedFrameBuffer dst(job.buffer, MappedFrameBuffer::MapFlag::ReadWrite);
				if (dst.isValid()) {
					DmaSyncer write(job.buffer->planes()[0].fd, DmaSyncer::SyncType::Write);
					if (fusion.fuseSnapshot(job.frames, size, srcStride,
								dst.planes()[0].data(), total, dstStride))
						bytesY = size_t(dstStride) * size.height;
				}
			}
			job.frames.clear();
			{
				std::lock_guard lock(mutex_);
				results_.push({ job.request, job.buffer, bytesY });
			}
			/* Only post a wakeup. stop() can drain all results synchronously. */
			notify();
		}
	});
}

void RubensPhotoWorker::enqueue(Request *request, FrameBuffer *buffer, RubensPhoto::Burst frames)
{
	{
		std::lock_guard lock(mutex_);
		pending_.push({ request, buffer, std::move(frames) });
	}
	wake_.notify_one();
}

std::queue<RubensPhotoWorker::Result> RubensPhotoWorker::takeResults()
{
	std::lock_guard lock(mutex_);
	return std::exchange(results_, {});
}

void RubensPhotoWorker::stop()
{
	if (!thread_.joinable())
		return;
	{
		std::lock_guard lock(mutex_);
		stopping_ = true;
	}
	wake_.notify_one();
	thread_.join();
	/* The in-flight job finished first. Return unstarted jobs for cancellation. */
	while (!pending_.empty()) {
		const Job &job = pending_.front();
		results_.push({ job.request, job.buffer, 0 });
		pending_.pop();
	}
}

} /* namespace libcamera */
