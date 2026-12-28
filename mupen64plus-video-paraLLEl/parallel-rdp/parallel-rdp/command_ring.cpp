/* Copyright (c) 2020 Themaister
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the
 * "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
 * IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
 * SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include <algorithm>
#include <chrono>
#include "command_ring.hpp"
#include "rdp_device.hpp"
#include "thread_id.hpp"
#include <assert.h>
#include <atomic>
#ifdef __APPLE__
#include <time.h>
#endif

namespace RDP
{
static std::atomic<uint64_t> work_wall, work_cpu, handed;

CommandRing::Times CommandRing::times()
{
	return { work_wall, work_cpu, handed };
}

void CommandRing::reset_times()
{
	work_wall = work_cpu = handed = 0;
}

uint64_t CommandRing::wall_ns()
{
#ifdef __APPLE__
	return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
#else
	return std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
}

static uint64_t cpu_ns()
{
#ifdef __APPLE__
	return clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID);
#else
	return 0;
#endif
}

void CommandRing::init(
#ifdef PARALLEL_RDP_SHADER_DIR
		Granite::Global::GlobalManagersHandle global_handles_,
#endif
		CommandProcessor *processor_, unsigned count)
{
	assert((count & (count - 1)) == 0);
	teardown_thread();
	processor = processor_;
	ring.resize(count);
	write_count = 0;
	read_count = 0;
	completed_count = 0;
	queued_count = 0;
	seen_read_count = 0;
#ifdef PARALLEL_RDP_SHADER_DIR
	global_handles = std::move(global_handles_);
#endif
	thr = std::thread(&CommandRing::thread_loop, this);
}

void CommandRing::teardown_thread()
{
	if (thr.joinable())
	{
		enqueue_command(0, nullptr);
		submit();
		thr.join();
	}
}

CommandRing::~CommandRing()
{
	teardown_thread();
}

void CommandRing::drain()
{
	submit();
	std::unique_lock<std::mutex> holder{lock};
	cond.wait(holder, [this]() {
		return write_count == completed_count;
	});
}

int CommandRing::set_frame_group(void *group)
{
	if (!has_thread())
		return 0;
	drain();
	FrameGroupErrand asked(group);
	std::unique_lock<std::mutex> holder{lock};
	errand = &asked;
	cond.notify_one();
	cond.wait(holder, [&asked]() { return asked.done; });
	return asked.refused;
}

void CommandRing::enqueue_command(unsigned num_words, const uint32_t *words)
{
	if (queued_count + num_words + 1 > seen_read_count + ring.size())
		make_room(num_words + 1);

	size_t mask = ring.size() - 1;
	ring[queued_count++ & mask] = num_words;
	for (unsigned i = 0; i < num_words; i++)
		ring[queued_count++ & mask] = words[i];
}

void CommandRing::submit()
{
	// only this thread writes write_count
	if (write_count == queued_count)
		return;

	std::lock_guard<std::mutex> holder{lock};
	hand_over();
	seen_read_count = read_count;
}

void CommandRing::hand_over()
{
	write_count = queued_count;
	handed++;
	cond.notify_one();
}

void CommandRing::make_room(unsigned num_words)
{
	std::unique_lock<std::mutex> holder{lock};
	auto fits = [this, num_words]() {
		return queued_count + num_words <= read_count + ring.size();
	};
	if (!fits())
	{
		// what is in the ring has to be the thread's to take, or no room ever comes
		if (write_count != queued_count)
			hand_over();
		cond.wait(holder, fits);
	}
	seen_read_count = read_count;
}

void CommandRing::thread_loop()
{
	Util::register_thread_index(0);

#ifdef PARALLEL_RDP_SHADER_DIR
	// Here to let the RDP play nice with full Granite.
	// When we move to standalone Granite, we won't need to interact with global subsystems like this.
	Granite::Global::set_thread_context(*global_handles);
	global_handles.reset();
#endif

	std::vector<uint32_t> taken;
	taken.reserve(ring.size());
	size_t mask = ring.size() - 1;
	bool working = false;
	uint64_t began_wall = 0, began_cpu = 0;
	FrameGroup frame_group;

	for (;;)
	{
		bool is_idle = false;
		{
			std::unique_lock<std::mutex> holder{lock};
			if (working && write_count == read_count)
			{
				work_wall += wall_ns() - began_wall;
				work_cpu += cpu_ns() - began_cpu;
				working = false;
			}
			if (cond.wait_for(holder, std::chrono::microseconds(500), [this]() { return write_count > read_count || errand; }))
			{
				if (errand)
				{
					errand->refused = frame_group.change(errand->group);
					errand->done = true;
					errand = nullptr;
					cond.notify_one();
					continue;
				}
				if (!working)
				{
					began_wall = wall_ns();
					began_cpu = cpu_ns();
					working = true;
				}
				// all there is, in one or two stretches, which gives its room back at once
				size_t begin = read_count & mask;
				size_t count = write_count - read_count;
				size_t first = std::min(count, ring.size() - begin);
				taken.assign(ring.begin() + begin, ring.begin() + begin + first);
				taken.insert(taken.end(), ring.begin(), ring.begin() + (count - first));
				read_count = write_count;
				cond.notify_one();
			}
			else
			{
				// If we don't receive commands at a steady pace,
				// notify rendering thread that we should probably kick some work.
				is_idle = true;
			}
		}

		if (is_idle)
		{
			const uint32_t idle = uint32_t(Op::MetaIdle) << 24;
			processor->enqueue_command_direct(1, &idle);
			continue;
		}

		for (size_t i = 0; i < taken.size(); i += taken[i] + 1)
		{
			if (taken[i] == 0)
				return;
			processor->enqueue_command_direct(taken[i], &taken[i + 1]);
		}

		std::lock_guard<std::mutex> holder{lock};
		completed_count = read_count;
		cond.notify_one();
	}
}
}
