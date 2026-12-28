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

#pragma once

#include <thread>
#include <mutex>
#include <condition_variable>
#include <vector>
#include "frame_group.hpp"

#ifdef PARALLEL_RDP_SHADER_DIR
#include "global_managers.hpp"
#endif

namespace RDP
{
class CommandProcessor;
class CommandRing
{
public:
	void init(
#ifdef PARALLEL_RDP_SHADER_DIR
			Granite::Global::GlobalManagersHandle global_handles,
#endif
			CommandProcessor *processor, unsigned count);
	~CommandRing();
	void drain();

	// Puts a command in the ring, for one thread alone to call. The ring's thread sees it at the next submit(), or
	// sooner where the ring is full, so a stretch of commands costs one lock and one wake-up.
	void enqueue_command(unsigned num_words, const uint32_t *words);
	void submit();

	// The ring's thread leaves the workgroup it is in and joins `group`, if any (frame_group.hpp), once what was
	// submitted has run; it has when this returns. For the thread that enqueues. 0, or the errno of a refusal.
	int set_frame_group(void *group);
	bool has_thread() const { return thr.joinable(); }

	// retro-trainer PLAN RT-150, over every ring since the last reset: the thread's work in nanoseconds, by the
	// wall's clock and its CPU's (0 off Apple), each stretch from finding commands to finding none; and how many
	// times commands were handed to it
	struct Times
	{
		uint64_t wall, cpu, handed;
	};
	static Times times();
	static void reset_times();
	// the clock they are by: on Apple rsp_core.c's, which stops while the device sleeps
	static uint64_t wall_ns();

private:
	CommandProcessor *processor = nullptr;
	std::thread thr;
	std::mutex lock;
	std::condition_variable cond;

	std::vector<uint32_t> ring;
	// under the lock: what the thread may read, has copied out, and has run
	uint64_t write_count = 0;
	uint64_t read_count = 0;
	uint64_t completed_count = 0;
	FrameGroupErrand *errand = nullptr;
	// the enqueuing thread's: what it has written, and read_count as it last saw it
	uint64_t queued_count = 0;
	uint64_t seen_read_count = 0;

	void make_room(unsigned num_words);
	void hand_over(); // under the lock
	void thread_loop();
	void teardown_thread();
#ifdef PARALLEL_RDP_SHADER_DIR
	Granite::Global::GlobalManagersHandle global_handles;
#endif
};
}
