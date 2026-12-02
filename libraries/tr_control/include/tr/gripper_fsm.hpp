#pragma once

#include <cstdint>

namespace tr {

// Port abstrak untuk aktuator motor gripper (PWM/DIR diimplementasikan di master/)
class IGripperActuator {
 public:
  virtual ~IGripperActuator() = default;
  virtual void open() = 0;
  virtual void close() = 0;
  virtual void hold() = 0;
  virtual void stop() = 0;
};

// Port abstrak untuk sensor posisi lift (bisa pakai stub timer dulu di master/)
class ILiftFeedback {
 public:
  virtual ~ILiftFeedback() = default;
  virtual bool is_valid() const = 0;
  virtual bool is_at_carry_pose() const = 0;
  virtual bool is_at_home() const = 0;
};

enum class GripperState : uint8_t {
  kIdle = 0,
  kPickingBlock,
  kPickingMustika,
  kHolding,
  kReleasingBlock,
  kHandoverArmed,
  kHandoverReleasing,
  kFaultHold,
};

enum class GripperResult : uint8_t {
  kOk = 0,
  kRejectedBusy,
  kRejectedMaxBlocks,
  kRejectedMixedLoad,
  kRejectedNoLoad,
  kRejectedInvalidZone,
  kRejectedNotStationary,
  kRejectedFault,
};

struct GripperConfig {
  uint8_t max_blocks = 3;
  uint32_t pick_duration_ms = 400;
  uint32_t release_duration_ms = 350;
  uint32_t handover_chord_ms = 300;
  uint32_t action_timeout_ms = 2000;
};

struct GripperContext {
  bool in_allowed_release_zone = false;
  bool in_transfer_area = false;
  bool chassis_stationary = false;
  bool handover_chord_held = false;  // R1 + Right Action
};

class GripperFsm {
 public:
  GripperFsm(IGripperActuator& actuator, const ILiftFeedback& lift,
             const GripperConfig& cfg = {})
      : actuator_(actuator), lift_(lift), cfg_(cfg) {}

  GripperResult request_pick_block(uint32_t now_ms) {
    if (state_ == GripperState::kFaultHold) return GripperResult::kRejectedFault;
    if (state_ != GripperState::kIdle && state_ != GripperState::kHolding) {
      return GripperResult::kRejectedBusy;
    }
    if (has_mustika_) return GripperResult::kRejectedMixedLoad;
    if (block_count_ >= cfg_.max_blocks) return GripperResult::kRejectedMaxBlocks;

    actuator_.close();
    enter_state(GripperState::kPickingBlock, now_ms);
    return GripperResult::kOk;
  }

  GripperResult request_pick_mustika(uint32_t now_ms) {
    if (state_ == GripperState::kFaultHold) return GripperResult::kRejectedFault;
    if (state_ != GripperState::kIdle) return GripperResult::kRejectedBusy;
    if (block_count_ > 0 || has_mustika_) return GripperResult::kRejectedMixedLoad;

    actuator_.close();
    enter_state(GripperState::kPickingMustika, now_ms);
    return GripperResult::kOk;
  }

  GripperResult request_release_block(uint32_t now_ms, const GripperContext& ctx) {
    if (state_ == GripperState::kFaultHold) return GripperResult::kRejectedFault;
    if (state_ != GripperState::kHolding) return GripperResult::kRejectedBusy;
    if (block_count_ == 0) return GripperResult::kRejectedNoLoad;
    if (!ctx.in_allowed_release_zone) return GripperResult::kRejectedInvalidZone;

    actuator_.open();
    enter_state(GripperState::kReleasingBlock, now_ms);
    return GripperResult::kOk;
  }

  GripperResult request_handover_mustika(uint32_t now_ms,
                                         const GripperContext& ctx) {
    if (state_ == GripperState::kFaultHold) return GripperResult::kRejectedFault;
    if (state_ != GripperState::kHolding) return GripperResult::kRejectedBusy;
    if (!has_mustika_) return GripperResult::kRejectedNoLoad;
    if (!ctx.in_transfer_area) return GripperResult::kRejectedInvalidZone;
    if (!ctx.chassis_stationary) return GripperResult::kRejectedNotStationary;

    chord_start_ms_ = now_ms;
    enter_state(GripperState::kHandoverArmed, now_ms);
    return GripperResult::kOk;
  }

  // Retry: batalkan aksi aktif, pertahankan objek yang sedang dipegang
  void trigger_retry(uint32_t now_ms) {
    actuator_.hold();
    if (block_count_ > 0 || has_mustika_) {
      enter_state(GripperState::kHolding, now_ms);
    } else {
      enter_state(GripperState::kIdle, now_ms);
    }
  }

  void clear_fault(uint32_t now_ms) {
    if (state_ == GripperState::kFaultHold) {
      trigger_retry(now_ms);
    }
  }

  // Panggil berkala pada loop utama (mis. 100 Hz)
  void tick(uint32_t now_ms, const GripperContext& ctx) {
    const uint32_t elapsed = now_ms - state_enter_ms_;

    switch (state_) {
      case GripperState::kPickingBlock:
        if (elapsed >= cfg_.pick_duration_ms) {
          actuator_.hold();
          block_count_++;
          enter_state(GripperState::kHolding, now_ms);
        } else if (elapsed >= cfg_.action_timeout_ms) {
          fault_hold(now_ms);
        }
        break;

      case GripperState::kPickingMustika:
        if (elapsed >= cfg_.pick_duration_ms) {
          actuator_.hold();
          has_mustika_ = true;
          enter_state(GripperState::kHolding, now_ms);
        } else if (elapsed >= cfg_.action_timeout_ms) {
          fault_hold(now_ms);
        }
        break;

      case GripperState::kReleasingBlock:
        if (elapsed >= cfg_.release_duration_ms) {
          actuator_.stop();
          if (block_count_ > 0) block_count_--;
          enter_state(block_count_ > 0 ? GripperState::kHolding
                                       : GripperState::kIdle,
                      now_ms);
        } else if (elapsed >= cfg_.action_timeout_ms) {
          fault_hold(now_ms);
        }
        break;

      case GripperState::kHandoverArmed:
        // Jika chord lepas atau robot bergerak sebelum 300 ms -> batal aman
        if (!ctx.handover_chord_held || !ctx.chassis_stationary ||
            !ctx.in_transfer_area) {
          actuator_.hold();
          enter_state(GripperState::kHolding, now_ms);
        } else if ((now_ms - chord_start_ms_) >= cfg_.handover_chord_ms) {
          actuator_.open();
          enter_state(GripperState::kHandoverReleasing, now_ms);
        }
        break;

      case GripperState::kHandoverReleasing:
        if (elapsed >= cfg_.release_duration_ms) {
          actuator_.stop();
          has_mustika_ = false;
          enter_state(GripperState::kIdle, now_ms);
        } else if (elapsed >= cfg_.action_timeout_ms) {
          fault_hold(now_ms);
        }
        break;

      case GripperState::kIdle:
      case GripperState::kHolding:
      case GripperState::kFaultHold:
        break;
    }
  }

  // Interlock gerak: saat membawa beban, gerak penuh hanya diizinkan jika lift valid & di pose carry
  bool is_carry_pose_safe() const {
    if (block_count_ == 0 && !has_mustika_) return true;
    return lift_.is_valid() && lift_.is_at_carry_pose();
  }

  GripperState state() const { return state_; }
  uint8_t block_count() const { return block_count_; }
  bool has_mustika() const { return has_mustika_; }

 private:
  void enter_state(GripperState next, uint32_t now_ms) {
    state_ = next;
    state_enter_ms_ = now_ms;
  }

  void fault_hold(uint32_t now_ms) {
    actuator_.hold();
    enter_state(GripperState::kFaultHold, now_ms);
  }

  IGripperActuator& actuator_;
  const ILiftFeedback& lift_;
  GripperConfig cfg_;
  GripperState state_ = GripperState::kIdle;
  uint32_t state_enter_ms_ = 0;
  uint32_t chord_start_ms_ = 0;
  uint8_t block_count_ = 0;
  bool has_mustika_ = false;
};

}  // namespace tr