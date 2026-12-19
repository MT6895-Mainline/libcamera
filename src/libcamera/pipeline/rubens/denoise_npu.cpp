/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* MT6895 preview NR. The isolated Android worker owns the model and the
 * two shared DMA-BUFs. The camera buffer always stays in libcamera. */

#include "denoise_npu.h"
#include "denoise_motion.h"
#include "npu_protocol.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <functional>
#include <mutex>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#ifdef __aarch64__
#include <arm_neon.h>
#endif

#include <libcamera/base/log.h>
#include <libcamera/base/unique_fd.h>
#include <libcamera/base/utils.h>

namespace libcamera {

LOG_DECLARE_CATEGORY(Rubens)

namespace {

/* Prefer the four fast MT6895 CPUs for the vector loops, within the
 * permitted cpuset. Leave libcamera's event thread policy alone. */
class FusionThread
{
public:
	~FusionThread()
	{
		if (!started_)
			return;
		{
			std::lock_guard lock(mutex_);
			stop_ = true;
		}
		cv_.notify_one();
		pthread_join(thread_, nullptr);
	}

	bool start(int cpu)
	{
		cpu_ = cpu;
		started_ = !pthread_create(&thread_, nullptr, [](void *arg) -> void * {
			static_cast<FusionThread *>(arg)->loop();
			return nullptr;
		}, this);
		return started_;
	}

	void submit(std::function<void()> function)
	{
		std::unique_lock lock(mutex_);
		job_ = std::move(function);
		cv_.notify_one();
	}

	void wait()
	{
		std::unique_lock lock(mutex_);
		cv_.wait(lock, [this] { return !job_; });
	}

private:
	void loop()
	{
		pthread_setname_np(pthread_self(), "rubens-nr");
		cpu_set_t cpus;
		if (!sched_getaffinity(0, sizeof(cpus), &cpus)) {
			if (CPU_ISSET(cpu_, &cpus)) {
				CPU_ZERO(&cpus);
				CPU_SET(cpu_, &cpus);
				sched_setaffinity(0, sizeof(cpus), &cpus);
			}
		}
		std::unique_lock lock(mutex_);
		while (true) {
			cv_.wait(lock, [this] { return stop_ || job_; });
			if (stop_)
				return;
			job_();
			job_ = nullptr;
			cv_.notify_one();
		}
	}

	int cpu_ = 0;
	pthread_t thread_{};
	std::mutex mutex_;
	std::condition_variable cv_;
	std::function<void()> job_;
	bool started_ = false;
	bool stop_ = false;
};

bool syncBuffer(int fd, uint64_t flags)
{
	dma_buf_sync sync{ flags };
	int ret;
	do {
		ret = ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
	} while (ret < 0 && errno == EINTR);
	return ret == 0;
}

#ifdef __aarch64__
/* The previous convolution is a spatially filtered reference. A pixel
 * that disagrees with the aligned reference is refreshed from the sensor. */
template<bool chroma>
inline uint8x16_t combine(uint8x16_t raw, uint8x16_t low, uint8x16_t threshold,
			 int level, uint8x16_t &feedback)
{
	uint8x16_t a = vrhaddq_u8(raw, vrev16q_u8(raw));
	uint8x16_t b = vrhaddq_u8(low, vrev16q_u8(low));
	uint8x16_t delta = vabdq_u8(vrhaddq_u8(a, vrev32q_u8(a)), vrhaddq_u8(b, vrev32q_u8(b)));
	uint8x16_t contrast = vabdq_u8(a, vrev32q_u8(a));
	uint8x16_t moving = vcgtq_u8(delta, threshold);
	uint8x16_t edge = vaddq_u8(vaddq_u8(threshold, threshold), threshold);
	uint8x16_t sharp = vorrq_u8(vcgeq_u8(contrast, edge),
				    vcgtq_u8(vabdq_u8(raw, low), vaddq_u8(edge, threshold)));
	uint8x16_t avg = vrhaddq_u8(vhaddq_u8(raw, a), low);
	uint8x16_t fresh = vbslq_u8(sharp, raw, vhaddq_u8(raw, a));
	uint8x16_t replace = vorrq_u8(moving, sharp);
	feedback = vbslq_u8(replace, fresh, avg);
	uint8x16_t still = level == 2 ? vhaddq_u8(avg, low)
				      : (level == 1 ? avg : vhaddq_u8(raw, avg));
	if constexpr (chroma) {
		if (level == 2)
			still = vrhaddq_u8(still, low);
	}
	return vbslq_u8(replace, fresh, still);
}

/* Replicate edges so the 3x3 convolution can't read a different plane. */
void pad(uint8_t *plane, int width, int height)
{
	std::memcpy(plane - NR_PITCH - 1, plane - 1, width + 2);
	std::memcpy(plane + height * NR_PITCH - 1, plane + (height - 1) * NR_PITCH - 1, width + 2);
}

template<bool chroma>
void updatePlane(uint8_t *frame, uint8_t *next, const uint8_t *guide,
		 int width, unsigned int stride, int level, Point shift, bool reset, int start, int end)
{
	uint8_t limits[NR_PITCH / 64];
	int dx = chroma ? shift.x / 2 : shift.x;
	int dy = chroma ? shift.y / 2 : shift.y;
	int height = chroma ? NR_HEIGHT / 2 : NR_HEIGHT;
	int offset = chroma ? NR_U : NR_Y;
	for (int y = start; y < end; ++y) {
		/* Estimate noise once per 64x16 region. Limit mixed derivatives
		 * by the diagonal differences so checkerboards keep their detail. */
		if ((y - start) % 16 == 0) {
			constexpr int step = chroma ? 2 : 1;
			for (int block = 0; block * 64 < width; ++block) {
				const uint8_t *p = frame + y * stride + std::min(width - 64, block * 64) * step;
				uint8x16x4_t top = vld4q_u8(p), bot = vld4q_u8(p + stride);
				uint8x16_t tl = top.val[0], tr = top.val[step];
				uint8x16_t bl = bot.val[0], br = bot.val[step];
				uint8x16_t diff = vabdq_u8(vrhaddq_u8(tl, br), vrhaddq_u8(tr, bl));
				uint8x16_t diag = vmaxq_u8(vabdq_u8(tl, br), vabdq_u8(tr, bl));
				int noise = vaddlvq_u8(vminq_u8(diff, diag));
				int texture = vaddlvq_u8(vqsubq_u8(diff, diag));
				limits[block] = texture > 16 * 12 ? 0 :
					std::clamp((noise + 3) / 7, 5 + level * 2, 32);
			}
		}
		uint8_t *src = frame + y * stride;
		uint8_t *dst = next + offset + y * NR_PITCH;
		int hy = y + dy;
		bool inside = !reset && hy >= 0 && hy < height;
		const uint8_t *ref = guide + offset + std::clamp(hy, 0, height - 1) * NR_PITCH;

		/* The last 4 Y or 2 UV samples don't fill a vector. Capture
		 * the last vector before the preceding store can overwrite it. */
		uint8x16x2_t tail{};
		if constexpr (chroma)
			tail = vld2q_u8(src + 2 * (width - 16));
		else
			tail.val[0] = vld1q_u8(src + width - 16);
#ifdef __clang__
#pragma clang loop unroll_count(2)
#endif
		for (int x = 0; x < width; x += 16) {
			int i = std::min(x, width - 16);
			int hx = i + dx;
			bool use = inside && hx >= 0 && hx + 16 <= width;
			uint8x16x2_t v{};
			if (x + 16 >= width)
				v = tail;
			else if constexpr (chroma)
				v = vld2q_u8(src + x * 2);
			else
				v.val[0] = vld1q_u8(src + x);
			for (int k = 0; k < (chroma ? 2 : 1); ++k) {
				int base = k * NR_PITCH / 2;
				uint8x16_t raw = v.val[k], feedback;
				uint8x16_t low = use ? vld1q_u8(ref + base + hx) : raw;
				v.val[k] = combine<chroma>(raw, low, vdupq_n_u8(limits[i / 64]), level, feedback);
				vst1q_u8(dst + base + i, feedback);
			}
			if constexpr (chroma)
				vst2q_u8(src + 2 * i, v);
			else
				vst1q_u8(src + i, v.val[0]);
		}
		dst[-1] = dst[0];
		dst[width] = dst[width - 1];
		if constexpr (chroma) {
			dst += NR_PITCH / 2;
			dst[-1] = dst[0];
			dst[width] = dst[width - 1];
		}
	}
}
#endif

} /* namespace */

struct RubensNpuDenoise::Impl {
	UniqueFD sock, buffers[2];
	uint64_t sessionId = 0;
	uint8_t *input = nullptr, *output = nullptr;
	bool pending = false;
	bool warming = false;
	std::chrono::steady_clock::time_point deadline;
	unsigned int lastWidth = 0;
	int lastGain = 0, lastLines = 0;
	uint64_t lastTs = 0;
	RubensMotionGrid grid;
	FusionThread fusion[4];

	~Impl()
	{
		if (input)
			munmap(input, NR_BYTES);
		if (output)
			munmap(output, NR_BYTES);
	}

	bool connectWorker(const char *path)
	{
		sockaddr_un addr{};
		if (!path || path[0] != '/' || std::strlen(path) >= sizeof(addr.sun_path))
			return false;
		addr.sun_family = AF_UNIX;
		std::strcpy(addr.sun_path, path);
		sock = UniqueFD(socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0));
		if (!sock.isValid())
			return false;
		timeval timeout{ 0, 250000 };
		if (setsockopt(sock.get(), SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) ||
		    setsockopt(sock.get(), SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) ||
		    ::connect(sock.get(), reinterpret_cast<sockaddr *>(&addr), sizeof(addr)))
			return false;

		ucred peer{};
		socklen_t len = sizeof(peer);
		if (getsockopt(sock.get(), SOL_SOCKET, SO_PEERCRED, &peer, &len) || peer.uid)
			return false;

		return true;
	}

	bool sendOpen()
	{
		npu_req req{};
		req.magic = NPU_PROTO_MAGIC;
		req.version = NPU_PROTO_VERSION;
		req.type = NPU_MSG_STREAM_OPEN;
		std::strncpy(req.model_id, NPU_STREAM_RUBENS_NR, sizeof(req.model_id) - 1);
		return send(sock.get(), &req, sizeof(req), MSG_NOSIGNAL) == sizeof(req);
	}

	bool receiveBuffers()
	{
		npu_resp resp{};
		iovec iov{ &resp, sizeof(resp) };
		alignas(cmsghdr) char control[CMSG_SPACE(2 * sizeof(int))]{};
		msghdr msg{};
		msg.msg_iov = &iov;
		msg.msg_iovlen = 1;
		msg.msg_control = control;
		msg.msg_controllen = sizeof(control);
		ssize_t n = recvmsg(sock.get(), &msg, MSG_CMSG_CLOEXEC | MSG_DONTWAIT);
		auto *cm = CMSG_FIRSTHDR(&msg);
		if (!cm || cm->cmsg_level != SOL_SOCKET || cm->cmsg_type != SCM_RIGHTS)
			return false;
		const auto *fds = reinterpret_cast<const int *>(CMSG_DATA(cm));
		unsigned int count = (cm->cmsg_len - CMSG_LEN(0)) / sizeof(int);
		for (unsigned int i = 0; i < count && i < 2; ++i)
			buffers[i].reset(fds[i]);
		if (count != 2 || (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) ||
		    n != sizeof(resp) || resp.magic != NPU_PROTO_MAGIC ||
		    resp.version != NPU_PROTO_VERSION || resp.status != 0 ||
		    !resp.payload.info.session_id)
			return false;
		sessionId = resp.payload.info.session_id;
		for (unsigned int i = 0; i < 2; ++i) {
			struct stat st{};
			if (fstat(buffers[i].get(), &st) || st.st_size < NR_BYTES)
				return false;
			void *p = mmap(nullptr, NR_BYTES, PROT_READ | (i ? 0 : PROT_WRITE),
				       MAP_SHARED, buffers[i].get(), 0);
			if (p == MAP_FAILED)
				return false;
			(i ? output : input) = static_cast<uint8_t *>(p);
		}
		for (int i = 0; i < 4; ++i) {
			if (!fusion[i].start(7 - i))
				return false;
		}
		return true;
	}

	bool submit()
	{
		npu_req req{};
		req.magic = NPU_PROTO_MAGIC;
		req.version = NPU_PROTO_VERSION;
		req.type = NPU_MSG_STREAM_RUN;
		req.session_id = sessionId;
		return send(sock.get(), &req, sizeof(req), MSG_NOSIGNAL) == sizeof(req);
	}

	bool wait(int flags = 0)
	{
		npu_resp resp{};
		ssize_t n;
		do {
			n = recv(sock.get(), &resp, sizeof(resp), MSG_TRUNC | flags);
		} while (n < 0 && errno == EINTR);
		if (n < 0)
			return false;
		if (n == sizeof(resp) && resp.magic == NPU_PROTO_MAGIC &&
		    resp.version == NPU_PROTO_VERSION && resp.status == 0)
			return true;
		errno = EPROTO;
		return false;
	}
};

RubensNpuDenoise::RubensNpuDenoise() = default;
RubensNpuDenoise::~RubensNpuDenoise() = default;

void RubensNpuDenoise::reset()
{
	impl_.reset();
}

bool RubensNpuDenoise::fail(const char *where)
{
	LOG(Rubens, Warning) << "NPU denoising unavailable at " << where << ", using Vulkan";
	reset();
	return false;
}

void RubensNpuDenoise::start()
{
#ifdef __aarch64__
	const char *path = utils::secure_getenv("RUBENS_NPU_SOCKET");
	if (!path || !*path)
		path = NPU_DEFAULT_SOCK;

	impl_ = std::make_unique<Impl>();
	/* Queue stream open immediately. Socket activation, compilation and
	 * buffer binding can then overlap camera initialization. */
	if (!impl_->connectWorker(path) || !impl_->sendOpen()) {
		fail("worker connection");
		return;
	}
	impl_->warming = true;
	impl_->deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
#else
	fail("unsupported architecture");
#endif
}

bool RubensNpuDenoise::process(int fd, uint8_t *nv12, size_t length, const Size &size,
			      unsigned int stride, uint64_t timestamp, int lines, int gain,
			      int unity, bool resetHistory)
{
#ifdef __aarch64__
	if (!impl_ || !nv12 || fd < 0 || (size.width != 1604 && size.width != 1600) ||
	    size.height != NR_HEIGHT || stride < size.width || stride > INT32_MAX / NR_HEIGHT ||
	    length < size_t(stride) * NR_HEIGHT * 3 / 2)
		return fail("camera buffer layout");

	Impl &s = *impl_;
	resetHistory |= !s.lastWidth || s.lastWidth != size.width || timestamp <= s.lastTs ||
			timestamp - s.lastTs > 150000000ULL;
	if (s.lastGain > 0 && gain > 0)
		resetHistory |= std::max(s.lastGain, gain) > 1.35f * std::min(s.lastGain, gain);
	if (s.lastLines > 0 && lines > 0)
		resetHistory |= std::max(s.lastLines, lines) > 1.5f * std::min(s.lastLines, lines);

	/* The first MDLA job can take tens of ms to power up. While the
	 * dummy job runs, pass through raw frames and never touch its buffers. */
	if (s.warming) {
		if (!s.input) {
			pollfd peer{ s.sock.get(), POLLIN, 0 };
			int ret = poll(&peer, 1, 0);
			if (!ret && std::chrono::steady_clock::now() < s.deadline)
				return true;
			if (ret <= 0 || !s.receiveBuffers())
				return fail("worker handshake");
			if (!s.submit())
				return fail("warm-up submit");
		}
		if (!s.wait(MSG_DONTWAIT)) {
			if ((errno == EAGAIN || errno == EWOULDBLOCK) &&
			    std::chrono::steady_clock::now() < s.deadline)
				return true;
			return fail("warm-up");
		}
		s.warming = false;
	}
	Point shift;
	if (s.pending && !s.wait())
		return fail("previous inference");
	s.pending = false;

	int input = s.buffers[0].get(), output = s.buffers[1].get();
	if (!syncBuffer(input, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE))
		return fail("input map");
	if (!syncBuffer(output, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ)) {
		syncBuffer(input, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
		return fail("output map");
	}
	if (!syncBuffer(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_RW)) {
		syncBuffer(input, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
		syncBuffer(output, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
		return fail("camera map");
	}
	s.fusion[0].submit([&] { shift = s.grid.estimate(nv12, stride, size, resetHistory); });
	s.fusion[0].wait();
	int level = gain >= 4 * unity ? 2 : gain >= 2 * unity ? 1 : 0;
	for (int i = 0; i < 4; ++i) {
		s.fusion[i].submit([&, i] {
			constexpr int rows = NR_HEIGHT / 4;
			updatePlane<false>(nv12, s.input, s.output, size.width, stride, level,
					   shift, resetHistory, i * rows, (i + 1) * rows);
			updatePlane<true>(nv12 + NR_HEIGHT * stride, s.input, s.output,
					  size.width / 2, stride, level, shift, resetHistory,
					  i * rows / 2, (i + 1) * rows / 2);
		});
	}
	for (auto &thread : s.fusion)
		thread.wait();
	pad(s.input + NR_Y, size.width, NR_HEIGHT);
	pad(s.input + NR_U, size.width / 2, NR_HEIGHT / 2);
	pad(s.input + NR_V, size.width / 2, NR_HEIGHT / 2);
	bool ok = syncBuffer(input, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
	ok &= syncBuffer(output, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
	ok &= syncBuffer(fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_RW);
	if (!ok || !s.submit()) {
		/* This frame is already filtered. Switch back on the next one. */
		fail("submission");
		return true;
	}
	s.pending = true;
	if (!s.lastWidth)
		LOG(Rubens, Info) << "NPU denoising active on mtk-mdla";
	s.lastWidth = size.width;
	s.lastTs = timestamp;
	s.lastGain = gain;
	s.lastLines = lines;
	return true;
#else
	return false;
#endif
}
} /* namespace libcamera */
