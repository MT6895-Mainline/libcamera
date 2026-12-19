/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <condition_variable>
#include <functional>
#include <mutex>
#include <queue>
#include <thread>

#include "photo.h"

namespace libcamera {

class FrameBuffer;
class Request;

/* The camera thread owns requests and their metadata. The worker only
 * writes pixels and reports completed buffers back in submission order. */
class RubensPhotoWorker
{
public:
	struct Result {
		Request *request;
		FrameBuffer *buffer;
		size_t bytesY;
	};

	~RubensPhotoWorker();
	void start(const Size &size, unsigned int srcStride, unsigned int dstStride,
		   std::function<void()> notify);
	void enqueue(Request *request, FrameBuffer *buffer, RubensPhoto::Burst frames);
	std::queue<Result> takeResults();
	void stop();

private:
	struct Job {
		Request *request;
		FrameBuffer *buffer;
		RubensPhoto::Burst frames;
	};

	std::thread thread_;
	std::mutex mutex_;
	std::condition_variable wake_;
	std::queue<Job> pending_;
	std::queue<Result> results_;
	bool stopping_ = false;
};

} /* namespace libcamera */
