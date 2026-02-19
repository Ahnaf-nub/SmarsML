#include <Traffic_Lights_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"

#include "esp_heap_caps.h"

#include <limits>
#include <cstring>

static bool debug_nn = false;

static uint8_t *rgb_buf = nullptr;
static size_t rgb_buf_size = 0;

static uint8_t *resized_buf = nullptr;
static constexpr size_t RESIZED_W = EI_CLASSIFIER_INPUT_WIDTH;
static constexpr size_t RESIZED_H = EI_CLASSIFIER_INPUT_HEIGHT;
static constexpr size_t RESIZED_BPP = 3;
static constexpr size_t RESIZED_SIZE = RESIZED_W * RESIZED_H * RESIZED_BPP;

static uint8_t *alloc_8bit_prefer_psram(size_t size) {
  void *p = nullptr;
  if (psramFound()) {
    p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) return static_cast<uint8_t *>(p);
  }
  p = heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (p) return static_cast<uint8_t *>(p);
  return static_cast<uint8_t *>(heap_caps_malloc(size, MALLOC_CAP_DEFAULT));
}

extern bool mlDetectedPerson;
extern uint32_t mlPersonSize;
extern int16_t mlPersonXOffset;

bool ei_camera_capture(camera_fb_t *fb, uint32_t img_width, uint32_t img_height, uint8_t *out_buf);
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr);

void *ei_malloc(size_t size) {
  void *p = nullptr;
  if (psramFound()) {
    p = heap_caps_aligned_alloc(16, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) return p;
  }
  p = heap_caps_aligned_alloc(16, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (p) return p;
  return heap_caps_aligned_alloc(16, size, MALLOC_CAP_DEFAULT);
}

void *ei_calloc(size_t nitems, size_t size) {
  if (nitems != 0 && size > (std::numeric_limits<size_t>::max() / nitems)) {
    return nullptr;
  }
  const size_t total = nitems * size;
  void *p = nullptr;
  if (psramFound()) {
    p = heap_caps_aligned_alloc(16, total, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p) {
      memset(p, 0, total);
      return p;
    }
  }
  p = heap_caps_aligned_alloc(16, total, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (p) {
    memset(p, 0, total);
    return p;
  }
  p = heap_caps_aligned_alloc(16, total, MALLOC_CAP_DEFAULT);
  if (p) {
    memset(p, 0, total);
  }
  return p;
}

void ei_free(void *ptr) {
  heap_caps_free(ptr);
}

void ei_edge_impulse(camera_fb_t *fb) {
  if (ei_sleep(5) != EI_IMPULSE_OK) {
    return;
  }

  if (!fb) {
    ei_printf("ERR: null camera framebuffer\n");
    return;
  }

  if (!resized_buf) {
    resized_buf = alloc_8bit_prefer_psram(RESIZED_SIZE);
    if (!resized_buf) {
      ei_printf("ERR: Failed to allocate resized buffer (%u bytes)\n", (unsigned)RESIZED_SIZE);
      return;
    }
  }

  const size_t required_rgb = (size_t)fb->width * (size_t)fb->height * 3u;
  if (!rgb_buf || rgb_buf_size < required_rgb) {
    if (rgb_buf) {
      heap_caps_free(rgb_buf);
      rgb_buf = nullptr;
      rgb_buf_size = 0;
    }
    rgb_buf = alloc_8bit_prefer_psram(required_rgb);
    if (!rgb_buf) {
      ei_printf("ERR: Failed to allocate rgb buffer (%u bytes)\n", (unsigned)required_rgb);
      return;
    }
    rgb_buf_size = required_rgb;
  }

  ei::signal_t signal;
  signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
  signal.get_data = &ei_camera_get_data;

  if (!ei_camera_capture(fb, (size_t)EI_CLASSIFIER_INPUT_WIDTH, (size_t)EI_CLASSIFIER_INPUT_HEIGHT, resized_buf)) {
    ei_printf("Failed to capture image\n");
    return;
  }

  ei_impulse_result_t result = {0};
  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
  if (err != EI_IMPULSE_OK) {
    ei_printf("ERR: Failed to run classifier (%d)\n", err);
    return;
  }

  mlDetectedPerson = false;
  mlPersonSize = 0;
  mlPersonXOffset = 0;

  for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
    ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
    if (bb.value == 0) continue;

    if (bb.value > 0.7f && strcmp(bb.label, "person") == 0) {
      const uint32_t boxArea = bb.width * bb.height;
      if (boxArea >= mlPersonSize) {
        const int32_t cx = (int32_t)bb.x + ((int32_t)bb.width / 2);
        int32_t offset = (cx - (int32_t)RESIZED_W / 2) * 100 / (int32_t)RESIZED_W;
        if (offset > 100) offset = 100;
        if (offset < -100) offset = -100;
        mlDetectedPerson = true;
        mlPersonSize = boxArea;
        mlPersonXOffset = (int16_t)offset;
      }
    }
  }
}

bool ei_camera_capture(camera_fb_t *fb, uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
  if (!fb || !out_buf || !rgb_buf) {
    ei_printf("Camera capture failed (null)\n");
    return false;
  }

  const pixformat_t fmt = (fb->format == PIXFORMAT_JPEG) ? PIXFORMAT_JPEG : fb->format;
  bool converted = fmt2rgb888(fb->buf, fb->len, fmt, rgb_buf);
  if (!converted) {
    ei_printf("Conversion failed (format=%d len=%u)\n", (int)fb->format, (unsigned)fb->len);
    return false;
  }

  ei::image::processing::crop_and_interpolate_rgb888(
      rgb_buf,
      (int)fb->width,
      (int)fb->height,
      out_buf,
      (int)img_width,
      (int)img_height);

  return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
  const size_t total_pixels = RESIZED_W * RESIZED_H;
  if (offset >= total_pixels) {
    return 0;
  }
  if (offset + length > total_pixels) {
    length = total_pixels - offset;
  }

  size_t pixel_ix = offset * 3;
  size_t pixels_left = length;
  size_t out_ptr_ix = 0;

  while (pixels_left != 0) {
    out_ptr[out_ptr_ix] = (resized_buf[pixel_ix + 2] << 16) + (resized_buf[pixel_ix + 1] << 8) + resized_buf[pixel_ix];
    out_ptr_ix++;
    pixel_ix += 3;
    pixels_left--;
  }
  return 0;
}