// CommandRing on its own, with no GPU: every command arrives whole and in order, and a kick costs one hand-over
// (retro-trainer PLAN RT-150). sh command_ring_test.sh builds and runs it.
#include "command_ring.hpp"
#include "rdp_device.hpp"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

static std::vector<uint32_t> arrived;
static unsigned slow_every;

namespace RDP
{
// In place of rdp_device.cpp's: what the ring's thread calls with each command. An idle ring's own MetaIdle is dropped.
void CommandProcessor::enqueue_command_direct(unsigned num_words, const uint32_t *words)
{
	if (num_words == 1 && words[0] == uint32_t(Op::MetaIdle) << 24)
		return;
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
	return failures != 0;
}
