/* retro-trainer's frame group (its PLAN RT-133): the core's own threads that a frame waits for, in the workgroup of
 * the thread that runs the emulation. FBNeo's fork has the same one for its drawing thread (src/burn/rt_frame_group.h,
 * devices/thready.h), under the same contract.
 *
 * iOS picks a thread's core by the workgroup it is in, so a helper thread left out of the frontend's stays on a slow
 * core while the emulation waits for it. The exported `rt_frame_group(group)` (libretro.c) has each such thread leave
 * the group it is in and join `group`, an os_workgroup_t, or none for NULL. They have done so when it returns: how
 * many are now in `group`, or minus the errno of what refused, and then none is in it.
 *
 * It is called on the thread that runs the emulation, outside retro_run; an interval of the group's may be under way.
 *
 * The threads are the command ring's and the timeline's, which waits for the GPU and copies what it drew to the
 * N64's memory. They are the video context's, not the game's, so rdp.cpp keeps the group, and a new context's threads
 * are told of it. Nothing off Apple's systems. */
#pragma once

#ifdef __APPLE__
#include <errno.h>
#include <os/workgroup.h>
#endif

namespace RDP
{
/* One thread's place in a group. change() is that thread's own to call, and it calls change(nullptr) before it ends. */
class FrameGroup
{
public:
	/* Leaves the group it is in and joins `group`, if any, which it holds while it is in it. 0, or the errno of a refusal. */
	int change(void *group)
	{
#ifdef __APPLE__
		if (__builtin_available(macOS 11.0, iOS 14.0, *))
		{
			if (joined)
			{
				os_workgroup_leave(joined, &token);
				os_release(joined);
				joined = nullptr;
			}
			if (group)
			{
				auto wanted = static_cast<os_workgroup_t>(group);
				int refused = os_workgroup_join(wanted, &token);
				if (refused)
					return refused;
				os_retain(wanted);
				joined = wanted;
			}
			return 0;
		}
		return group ? ENOTSUP : 0;
#else
		(void)group;
		return 0;
#endif
	}

private:
#ifdef __APPLE__
	os_workgroup_t joined = nullptr;
	os_workgroup_join_token_s token = {};
#endif
};

/* What a thread is asked, on the asker's stack: it is `done` under the lock the asker waits by. */
struct FrameGroupErrand
{
	void *group;
	int refused = 0;
	bool done = false;
	explicit FrameGroupErrand(void *group_) : group(group_) {}
};
}
