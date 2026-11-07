/*
 * SPDX-FileCopyrightText: 2025 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstdint>
#include <cstddef>
#include <string>

#include <core/display_interface.h>
#include <cutils/native_handle.h>
#include <hardware/hwcomposer_defs.h>
#include <hidl/HidlSupport.h>

namespace android {
namespace hardware {
namespace graphics {
namespace common {
namespace V1_1 {
enum class RenderIntent : int32_t;
}
namespace V1_2 {
enum class ColorMode : int32_t;
}
}  // namespace common
}  // namespace graphics
}  // namespace hardware
}  // namespace android

namespace pxlw {

// Legacy configuration returned by the inspected HIDL wrapper.
//
// Do not replace this with the current generated V1_1::IrisFixedConfig:
// that version contains additional fields before "reserved".
struct IrisFixedConfig {
  int32_t hdrFormal;
  android::hardware::hidl_vec<int32_t> hdrLut;
  int32_t memcEnable;
  int32_t memcLevel;
  int32_t dualChannel;
  int32_t movingLayer;
  int32_t memcVideoLayer;
  int32_t inMemcState;
  int32_t videoFps;
  int32_t videoInMemory;
  int32_t gameMode;
  int32_t captureDisable;
  int32_t dualPrepare;
  int32_t inOsdSwitch;
  int32_t dualPreload;
  int32_t metadataDone;
  android::hardware::hidl_vec<int32_t> reserved;
};

// Call-only declaration of the vendor-owned interface.
//
// Keep virtual methods in the exact order below.
// Offsets are relative to the AArch64 vtable address point.
//
// Obtain the object through GetInstance(). Do not construct, copy,
// subclass, or delete it using this declaration: its private object
// layout is intentionally not reproduced here.
class PxlwIrisWrapper {
 public:
  // Exported non-virtual helpers: these occupy no vtable slots.
  static PxlwIrisWrapper *GetInstance();

  void SetRefreshCB(void (*callback)(void *), void *context);
  void SetCaliPatternCB(int (*callback)(void *, uint32_t), void *context);
  void SetDisplayInterface(int32_t display_id, sdm::DisplayInterface *display_intf);
  int32_t GetIrisDisplayType(int32_t display_id, int32_t display_type);

  // 0x00, 0x08: complete and deleting destructors.
  virtual ~PxlwIrisWrapper();

  // 0x10
  virtual void SetAP2ndPowerCB(void (*callback)(void *, bool), void *context);

  // 0x18
  virtual bool HasIris() = 0;

  // 0x20
  virtual bool HasIrisDual() = 0;

  // 0x28
  virtual bool HasSoftIris() = 0;

  // 0x30
  virtual bool HasIrisDualWithoutCSC() = 0;

  // 0x38
  virtual void BuildLayerStack(int32_t display_id, int32_t display_type, sdm::LayerStack *stack,
                               int32_t *out_values) = 0;

  // 0x40
  virtual int32_t Present(int32_t display_id, int32_t display_type, bool &needs_commit,
                          sdm::LayerStack *stack) = 0;

  // 0x48
  virtual void SetActiveConfig(int32_t display_id, int32_t display_type,
                               sdm::DisplayConfigVariableInfo *config) = 0;

  // 0x50
  virtual void SetActiveConfig(int32_t display_id, int32_t display_type, uint32_t config_id,
                               sdm::DisplayConfigVariableInfo *config) = 0;

  // 0x58
  virtual void HandleEvent(int32_t display_id, int32_t display_type, sdm::DisplayEvent event,
                           int32_t value) = 0;

  // 0x60
  virtual void SetFrameBufferResolution(int32_t display_id, int32_t display_type, uint32_t width,
                                        uint32_t height) = 0;

  // 0x68
  virtual int32_t BeforeCommitLayerStack(int32_t display_id, int32_t display_type,
                                         int32_t &output1) = 0;

  // 0x70
  virtual int32_t BeforeCommitLayerStack(int32_t display_id, int32_t display_type, int32_t &output1,
                                         int32_t &output2) = 0;

  // 0x78
  virtual int32_t BeforeCommitLayerStack(int32_t display_id, int32_t display_type, int32_t &output1,
                                         int32_t &output2, int32_t &output3) = 0;

  // 0x80
  virtual int32_t AfterCommitLayerStack(int32_t display_id, int32_t display_type, int32_t value1,
                                        int32_t value2) = 0;

  // 0x88
  virtual std::string Dump(int32_t display_id, int32_t display_type, int32_t flags) = 0;

  // 0x90
  virtual void SetColorModeWithRenderIntent(
      int32_t display_id, int32_t display_type,
      android::hardware::graphics::common::V1_2::ColorMode color_mode,
      android::hardware::graphics::common::V1_1::RenderIntent render_intent) = 0;

  // 0x98
  virtual void SetPanelBrightness(int32_t display_id, int32_t display_type, float brightness) = 0;

  // 0xa0
  virtual void InitPrimaryDisplay(int32_t vsync_period_ns, uint32_t width, uint32_t height) = 0;

  // 0xa8
  virtual void CreateLayer(uint64_t display_id, uint64_t layer_id) = 0;

  // 0xb0
  virtual void DestroyLayer(uint64_t display_id, uint64_t layer_id) = 0;

  // 0xb8
  virtual void SetLayerPerFrameMetadata(uint64_t display_id, uint64_t layer_id,
                                        uint32_t num_elements, const int32_t *keys,
                                        const float *metadata) = 0;

  // 0xc0
  virtual void SetClientTarget(uint64_t display_id, int32_t acquire_fence) = 0;

  // 0xc8
  virtual void SetLayerBuffer(uint64_t display_id, uint64_t layer_id, const native_handle_t *buffer,
                              int32_t acquire_fence) = 0;

  // 0xd0
  virtual void SetLayerCompositionType(uint64_t display_id, uint64_t layer_id, int32_t type) = 0;

  // 0xd8
  virtual void SetLayerDisplayFrame(uint64_t display_id, uint64_t layer_id, hwc_rect_t frame) = 0;

  // 0xe0
  // This HIDL wrapper takes an integer hwc_rect_t, not hwc_frect_t.
  virtual void SetLayerSourceCrop(uint64_t display_id, uint64_t layer_id, hwc_rect_t crop) = 0;

  // 0xe8
  virtual void SetLayerTransform(uint64_t display_id, uint64_t layer_id, int32_t transform) = 0;

  // 0xf0
  virtual void SetLayerZOrder(uint64_t display_id, uint64_t layer_id, uint32_t z) = 0;

  // 0xf8
  virtual void BeforeSetPowerMode(uint64_t display_id, int32_t mode, bool flag) = 0;

  // 0x100
  virtual void AfterSetPowerMode(uint64_t display_id, int32_t mode, bool flag) = 0;

  // 0x108
  virtual void SetLayerSetEmpty(int32_t display_id, int32_t display_type, bool empty) = 0;

  // 0x110
  virtual void ChangeLayerType(uint64_t, int32_t, int32_t) = 0;

  // 0x118
  virtual void SetDisplayConnected(uint64_t display_id, bool connected) = 0;

  // 0x120
  virtual IrisFixedConfig GetCurrentIrisConfig() = 0;

  // 0x128
  virtual int32_t SetOsdAutoRefresh(int32_t value) = 0;

  // 0x130
  virtual void ReportDualChannelStatus(int32_t status) = 0;

  // 0x138
  virtual int32_t GetOsdState() = 0;

  // 0x140
  virtual int32_t GetOsdOverFlow() = 0;

  // 0x148
  virtual int32_t PresentDisplay(uint64_t display_id) = 0;

  // 0x150
  virtual int32_t setIrisColorTransform(float *matrix, bool flag) = 0;

  // 0x158
  virtual int32_t HandleToneMap(int32_t display_id, int32_t display_type,
                                sdm::LayerStack *stack) = 0;

 private:
  PxlwIrisWrapper() = default;

  PxlwIrisWrapper(const PxlwIrisWrapper &) = delete;
  PxlwIrisWrapper &operator=(const PxlwIrisWrapper &) = delete;
};

class PxlwSoftirisWrapper {
 public:
  PxlwSoftirisWrapper();
  virtual ~PxlwSoftirisWrapper();

  bool HasSoftIris();
  void InitPrimaryDisplay(int32_t vsync_period_ns, uint32_t width, uint32_t height);

  // out_brightness receives panel brightness from the service.
  // out_unknown receives an optional service value whose meaning is not yet established.
  // Stock soft-iris leaves out_unused unused; its role in other Iris wrappers is unknown.
  void BeforeCommitLayerStack(int display_id, int display_type, int &out_brightness,
                              int &out_unknown, int &out_unused);

  void SetColorModeWithRenderIntent(
      int32_t display_id, int32_t display_type,
      android::hardware::graphics::common::V1_2::ColorMode color_mode,
      android::hardware::graphics::common::V1_1::RenderIntent render_intent);

 private:
  friend class PxlwIrisWrapper;
};

// HW Iris 5 (HIDL-based) wrapper entry points exported by vendor libpwirishalwrapper.so.
class PxlwIris5Wrapper {
 public:
  void InitPrimaryDisplay(int32_t vsync_period_ns, uint32_t width, uint32_t height);
  void SetColorModeWithRenderIntent(
      int32_t display_id, int32_t display_type,
      android::hardware::graphics::common::V1_2::ColorMode color_mode,
      android::hardware::graphics::common::V1_1::RenderIntent render_intent);

 private:
  PxlwIris5Wrapper() = default;
  friend class PxlwIrisWrapper;
};

// HW Iris 7 (HIDL-based) wrapper entry points exported by vendor libpwirishalwrapper.so.
class PxlwIris7Wrapper {
 public:
  void InitPrimaryDisplay(int32_t vsync_period_ns, uint32_t width, uint32_t height);
  void SetColorModeWithRenderIntent(
      int32_t display_id, int32_t display_type,
      android::hardware::graphics::common::V1_2::ColorMode color_mode,
      android::hardware::graphics::common::V1_1::RenderIntent render_intent);

 private:
  PxlwIris7Wrapper() = default;
  friend class PxlwIrisWrapper;
};

}  // namespace pxlw
