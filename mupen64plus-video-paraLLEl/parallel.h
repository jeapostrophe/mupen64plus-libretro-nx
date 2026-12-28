#ifndef PARALLEL_H__
#define PARALLEL_H__

#include <volk.h>
#include <libretro.h>
#include <libretro_vulkan.h>

#ifdef __cplusplus
extern "C" {
#endif

void parallel_set_vulkan_interface(const struct retro_hw_render_interface_vulkan *vulkan);
bool parallel_init(void);
void parallel_deinit(void);
bool parallel_frame_is_valid(void);
unsigned parallel_frame_width(void);
unsigned parallel_frame_height(void);
void parallel_begin_frame(void);
void parallel_set_synchronous_rdp(bool enable);

void parallel_set_divot_filter(bool enable);
void parallel_set_gamma_dither(bool enable);
void parallel_set_vi_aa(bool enable);
void parallel_set_vi_scale(bool enable);
void parallel_set_dither_filter(bool enable);
void parallel_set_interlacing(bool enable);

void parallel_set_upscaling(unsigned factor, bool super_sampled_read_back);
void parallel_set_super_sampled_read_back_dither(bool enable);
void parallel_set_downscaling_steps(unsigned steps);
void parallel_set_native_texture_lod(bool enable);
void parallel_set_native_tex_rect(bool enable);

void parallel_set_overscan_crop(unsigned pixels);

/* retro-trainer PLAN RT-150, since the last reset, in nanoseconds: the emulation thread's waits for the GPU at a frame's
 * end (synchronous RDP); the command thread's work, by the wall's clock and its CPU's (0 off Apple); and how many times
 * the emulation thread handed it commands, a lock and a wake-up each. */
void parallel_times(uint64_t out[4]);
void parallel_times_reset(void);
uint64_t parallel_gpu_wait(void);

/* retro-trainer's rt_frame_group (parallel-rdp/frame_group.hpp). */
int parallel_frame_group(void *group);

void parallel_profile_video_refresh_begin(void);
void parallel_profile_video_refresh_end(void);

void parallel_get_geometry(struct retro_game_geometry *geom);

const VkApplicationInfo *parallel_get_application_info(void);
bool parallel_create_device(struct retro_vulkan_context *context,
      VkInstance instance,
      VkPhysicalDevice gpu,
      VkSurfaceKHR surface,
      PFN_vkGetInstanceProcAddr get_instance_proc_addr,
      const char **required_device_extensions,
      unsigned num_required_device_extensions,
      const char **required_device_layers,
      unsigned num_required_device_layers,
      const VkPhysicalDeviceFeatures *required_features);
bool parallel_create_device2(struct retro_vulkan_context *context,
      VkInstance instance,
      VkPhysicalDevice gpu,
      VkSurfaceKHR surface,
      PFN_vkGetInstanceProcAddr get_instance_proc_addr,
      retro_vulkan_create_device_wrapper_t create_device_wrapper,
      void *opaque);

#ifdef __cplusplus
}
#endif

#endif
