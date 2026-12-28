// CommandRing on its own, with no GPU: every command arrives whole and in order, and a kick costs one hand-over
// (retro-trainer PLAN RT-150), and its thread joins and leaves a workgroup as it is told (RT-133). sh command_ring_test.sh builds and runs it.
#include "command_ring.hpp"
#include "rdp_device.hpp"
#ifdef __APPLE__
#include <AudioToolbox/AudioToolbox.h>
#include <mach/mach_time.h>
#endif
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

static std::vector<uint32_t> arrived;
static unsigned slow_every;
#ifdef __APPLE__
static os_workgroup_t other; // asked for by the ring's thread at each command, where there is one
static std::atomic<int> in_a_group;
#endif

namespace RDP
{
// In place of rdp_device.cpp's: what the ring's thread calls with each command. An idle ring's own MetaIdle is dropped.
void CommandProcessor::enqueue_command_direct(unsigned num_words, const uint32_t *words)
{
	if (num_words == 1 && words[0] == uint32_t(Op::MetaIdle) << 24)
		return;
#ifdef __APPLE__
	// A thread in a group is refused another: that is how it is seen from outside to be in one.
	if (other)
	{
		os_workgroup_join_token_s token;
		int refused = os_workgroup_join(other, &token);
		in_a_group = refused == EALREADY;
		if (!refused)
			os_workgroup_leave(other, &token);
	}
#endif
	arrived.push_back(num_words);
	arrived.insert(arrived.end(), words, words + num_words);
	static unsigned count;
	if (slow_every && ++count % slow_every == 0)
		std::this_thread::sleep_for(std::chrono::microseconds(200));
}
}

static int failures;

static void check(const char *name, unsigned ring_words, const std::vector<std::vector<unsigned>> &kicks,
                  unsigned slow, uint64_t most_handed)
{
	arrived.clear();
	slow_every = slow;
	std::vector<uint32_t> sent;
	RDP::CommandRing::reset_times();
	uint64_t handed;
	{
		RDP::CommandRing ring;
		// never dereferenced: enqueue_command_direct above reads no member
		alignas(16) static char processor[16];
		ring.init(reinterpret_cast<RDP::CommandProcessor *>(processor), ring_words);
		uint32_t word = 1;
		for (auto &kick : kicks)
		{
			for (unsigned n : kick)
			{
				std::vector<uint32_t> command(n);
				for (auto &w : command)
					w = word++;
				sent.push_back(n);
				sent.insert(sent.end(), command.begin(), command.end());
				ring.enqueue_command(n, command.data());
			}
			ring.submit();
		}
		ring.drain();
		handed = RDP::CommandRing::times().handed;
		if (arrived != sent)
		{
			size_t at = 0;
			while (at < arrived.size() && at < sent.size() && arrived[at] == sent[at])
				at++;
			printf("RED %s: %zu words arrived of %zu, the first wrong one at %zu\n", name, arrived.size(), sent.size(), at);
			failures++;
			return;
		}
	}
	if (handed > most_handed)
	{
		printf("RED %s: handed over %llu times for %zu kicks, at most %llu wanted\n", name,
		       (unsigned long long)handed, kicks.size(), (unsigned long long)most_handed);
		failures++;
		return;
	}
	printf("ok  %s (%llu hand-overs)\n", name, (unsigned long long)handed);
}

#ifdef __APPLE__
static os_workgroup_t new_group()
{
	return AudioWorkIntervalCreate("test", OS_CLOCK_MACH_ABSOLUTE_TIME, nullptr);
}

#define CHECK(what, ok) \
	do { if (!(ok)) { printf("RED the frame's group: %s (line %d)\n", what, __LINE__); failures++; } } while (0)

static void check_frame_group()
{
	arrived.clear();
	slow_every = 0;
	alignas(16) static char processor[16];
	os_workgroup_t a = new_group(), b = new_group();
	unsigned sent = 0;
	RDP::CommandRing ring;
	auto runs_in_a_group = [&]() {
		const uint32_t word = 1;
		ring.enqueue_command(1, &word);
		ring.drain();
		sent += 2;
		return in_a_group == 1;
	};
	CHECK("no thread yet", ring.set_frame_group(a) == 0 && !ring.has_thread());
	ring.init(reinterpret_cast<RDP::CommandProcessor *>(processor), 64);
	other = new_group();
	CHECK("in none until told", !runs_in_a_group());
	CHECK("joins", ring.set_frame_group(a) == 0 && runs_in_a_group());
	std::this_thread::sleep_for(std::chrono::milliseconds(2)); // it wakes by itself when idle
	CHECK("stays in", runs_in_a_group());
	CHECK("changes groups", ring.set_frame_group(b) == 0 && runs_in_a_group());
	CHECK("leaves", ring.set_frame_group(nullptr) == 0 && !runs_in_a_group());
	os_workgroup_cancel(b);
	CHECK("a refusal is told, and it is in none", ring.set_frame_group(b) == EINVAL && !runs_in_a_group());
	other = nullptr;

	// As on a device: this thread in the group, its interval under way, commands still running when it is told.
	os_workgroup_join_token_s token;
	CHECK("this thread joins", os_workgroup_join(a, &token) == 0);
	for (unsigned k = 0; k < 3000; k++)
	{
		uint64_t now = mach_absolute_time();
		CHECK("a frame starts", os_workgroup_interval_start(static_cast<os_workgroup_interval_t>(a), now, now + 100000, nullptr) == 0);
		const uint32_t word = k;
		ring.enqueue_command(1, &word);
		ring.submit();
		sent += 2;
		if (k % 3 == 0)
			CHECK("told in a frame", ring.set_frame_group(k % 2 ? nullptr : a) == 0);
		ring.drain();
		CHECK("a frame ends", os_workgroup_interval_finish(static_cast<os_workgroup_interval_t>(a), nullptr) == 0);
	}
	os_workgroup_leave(a, &token);
	CHECK("every command once", arrived.size() == sent);

	// The asker's own hold given up while the thread is in: the thread's keeps the group.
	for (unsigned k = 0; k < 200; k++)
	{
		os_workgroup_t mine = new_group();
		CHECK("joins", ring.set_frame_group(mine) == 0);
		os_release(mine);
		CHECK("leaves", ring.set_frame_group(nullptr) == 0);
	}
	if (!failures)
		printf("ok  the ring's thread joins and leaves the frame's workgroup\n");
}
#endif

int main()
{
	// a deadlock is a failure, not a hang
	std::thread([] {
		std::this_thread::sleep_for(std::chrono::seconds(20));
		printf("RED: 20 seconds and not done: the ring and its thread wait for each other\n");
		fflush(stdout);
		_Exit(1);
	}).detach();
	setvbuf(stdout, nullptr, _IOLBF, 0);

	using Kicks = std::vector<std::vector<unsigned>>;
	check("a kick is one hand-over", 8192, Kicks(100, { 2, 2, 8, 44, 2, 12 }), 0, 100);
	check("a kick crosses the ring's end, at every offset", 64, Kicks(400, { 1, 12, 2, 4 }), 0, 800);
	check("a kick larger than the free space", 64, Kicks(50, { 20, 20 }), 7, 100);
	check("a kick larger than the ring", 64, Kicks(3, std::vector<unsigned>(500, 11)), 100, 3 * 501);
	check("a command that fills the ring", 64, Kicks(20, { 63 }), 5, 40);
	check("nothing submitted, nothing handed over", 64, Kicks(10, std::vector<unsigned>()), 0, 0);
#ifdef __APPLE__
	check_frame_group();
#endif
	return failures != 0;
}
