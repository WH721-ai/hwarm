// Copyright 2026 hw_arm
// Licensed under the Apache License, Version 2.0

#include "hw_arm_hardware/hw_arm_hardware.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <Eigen/Core>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace hw_arm_hardware {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace {

// 单调时钟秒数（用于重力斜坡）
double steady_now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

rclcpp::Logger logger() { return rclcpp::get_logger("HwArmHW"); }
rclcpp::Clock& throttle_clock() {
  static rclcpp::Clock clock(RCL_STEADY_TIME);
  return clock;
}

bool to_bool(std::string v, bool fallback) {
  // ::tolower 对负值是 UB（非 ASCII 字符高位），先转 unsigned char
  std::transform(v.begin(), v.end(), v.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  // ⚠️ xacro 的布尔属性会渲染成 Python 风格的 "True"/"False"，
  //    而这里原来只认 "true"/"false" —— 于是 gravity_compensation=True
  //    被当成非法值、退回 fallback=false，表现为"参数明明传了却不生效"
  //    （2026-11-26 真机踩到：日志显示"重力补偿: 关"）。
  if (v == "true" || v == "1" || v == "yes") return true;
  if (v == "false" || v == "0" || v == "no") return false;
  return fallback;
}

// MIT 协议的硬性量程（openarm_can 的 double_to_uint 会**静默 clamp**，
// 超出范围不报错，实际增益被截断 —— 所以必须在入口拦住）
constexpr double kKpMin = 0.0, kKpMax = 500.0;   // 12 bit
constexpr double kKdMin = 0.0, kKdMax = 5.0;     // 12 bit

// 安全解析：失败时报错并返回 false，不让 std::stod 抛出去炸掉 controller_manager
bool parse_double(const std::string& key, const std::string& raw, double& out) {
  try {
    size_t pos = 0;
    const double v = std::stod(raw, &pos);
    if (pos != raw.size()) throw std::invalid_argument("trailing characters");
    out = v;
    return true;
  } catch (const std::exception&) {
    RCLCPP_ERROR(logger(), "<param name=\"%s\">\"%s\" 不是合法数字", key.c_str(), raw.c_str());
    return false;
  }
}

/// 解析"1 个或 N 个用空格分隔的数"
bool parse_doubles(const std::string& key, const std::string& raw,
                   std::vector<double>& out) {
  out.clear();
  std::istringstream is(raw);
  double v;
  while (is >> v) out.push_back(v);
  if (out.empty()) {
    RCLCPP_ERROR(rclcpp::get_logger("HwArmHW"), "%s 解析失败: '%s'", key.c_str(), raw.c_str());
    return false;
  }
  return true;
}

// 硬故障：总线已经不可用，继续发帧没有意义
bool hard_bus_fault(const openarm::canbus::BusStatus& s) {
  return s.bus_off || s.error_passive || s.write_net_down;
}

// 打印总线状态（只在出问题时调用）
void log_bus_status(const openarm::canbus::BusStatus& s, const char* when) {
  RCLCPP_ERROR(logger(),
               "[总线异常 @ %s] bus_off=%lu err_passive=%lu err_warn=%lu ack_err=%lu "
               "tx_ovf=%lu rx_ovf=%lu tx_timeout=%lu net_down=%lu no_buf=%lu other=%lu "
               "err_frames=%lu ok_writes=%lu TEC=%u REC=%u last_errno=%d",
               when, static_cast<unsigned long>(s.bus_off.count),
               static_cast<unsigned long>(s.error_passive.count),
               static_cast<unsigned long>(s.error_warning.count),
               static_cast<unsigned long>(s.ack_error.count),
               static_cast<unsigned long>(s.tx_overflow.count),
               static_cast<unsigned long>(s.rx_overflow.count),
               static_cast<unsigned long>(s.tx_timeout.count),
               static_cast<unsigned long>(s.write_net_down.count),
               static_cast<unsigned long>(s.write_no_buffer.count),
               static_cast<unsigned long>(s.write_other.count),
               static_cast<unsigned long>(s.error_frames),
               static_cast<unsigned long>(s.writes_ok), s.tec, s.rec, s.last_write_errno);
}
}  // namespace

// 按空白切分（" +1 -1 -1 " → {"+1","-1","-1"}）
static std::vector<std::string> split_ws(const std::string& s) {
  std::vector<std::string> out;
  std::istringstream iss(s);
  std::string tok;
  while (iss >> tok) out.push_back(tok);
  return out;
}

// ────────────────────────────────────────────────────────── 配置解析
bool HwArmHW::parse_config(const hardware_interface::HardwareInfo& info) {
  const auto& p = info.hardware_parameters;
  auto get = [&p](const std::string& k) {
    auto it = p.find(k);
    return it == p.end() ? std::string{} : it->second;
  };

  if (!get("can_interface").empty()) can_interface_ = get("can_interface");
  // 默认 false：实测达妙电机不响应 CANFD 帧（只认经典 CAN）
  if (!get("can_fd").empty()) can_fd_ = to_bool(get("can_fd"), false);
  if (!get("require_all_motors").empty())
    require_all_motors_ = to_bool(get("require_all_motors"), false);
  if (!get("return_to_zero").empty())
    return_to_zero_ = to_bool(get("return_to_zero"), true);

  // refresh_per_cycle：每周期刷新几台电机（轮转覆盖全部）。
  // 0 = 完全不发 refresh（依赖电机自动上报）；默认 2。
  if (!get("refresh_per_cycle").empty()) {
    int v = -1;
    try { v = std::stoi(get("refresh_per_cycle")); } catch (const std::exception&) { v = -1; }
    if (v < 0 || v > 16) {
      RCLCPP_ERROR(logger(), "refresh_per_cycle=%s 非法（应为 0~16）",
                   get("refresh_per_cycle").c_str());
      return false;
    }
    refresh_per_cycle_ = v;
  }
  // 兼容旧参数名
  if (!get("refresh_divider").empty()) {
    int d = 4;
    try { d = std::stoi(get("refresh_divider")); } catch (const std::exception&) { d = 4; }
    if (d >= 1 && !active_idx_.empty()) {
      refresh_per_cycle_ = std::max<int>(1, static_cast<int>(active_idx_.size() + d - 1) / d);
      RCLCPP_WARN(logger(), "refresh_divider 已弃用，换算成 refresh_per_cycle=%d",
                  refresh_per_cycle_);
    }
  }

  // active_joints：实际接了电机的关节（1-based，逗号分隔）。默认全部 6 个。
  // 例：只有 joint1 时传 "1"；有 1~5 时传 "1,2,3,4,5"。
  active_idx_.clear();
  const std::string active_raw = get("active_joints");
  if (active_raw.empty()) {
    for (size_t i = 0; i < ARM_DOF; ++i) active_idx_.push_back(i);
  } else {
    std::stringstream ss(active_raw);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
      if (tok.empty()) continue;
      try {
        const int n = std::stoi(tok);
        if (n < 1 || n > static_cast<int>(ARM_DOF)) {
          RCLCPP_ERROR(logger(), "active_joints 里的 %d 超范围 [1, %zu]", n, ARM_DOF);
          return false;
        }
        active_idx_.push_back(static_cast<size_t>(n - 1));
      } catch (const std::exception&) {
        RCLCPP_ERROR(logger(), "active_joints 含非法项 \"%s\"", tok.c_str());
        return false;
      }
    }
    std::sort(active_idx_.begin(), active_idx_.end());
    active_idx_.erase(std::unique(active_idx_.begin(), active_idx_.end()), active_idx_.end());
    if (active_idx_.empty()) {
      RCLCPP_ERROR(logger(), "active_joints 解析为空");
      return false;
    }
  }
  if (require_all_motors_ && active_idx_.size() != ARM_DOF) {
    RCLCPP_ERROR(logger(), "require_all_motors=true 但 active_joints 只给了 %zu 个", active_idx_.size());
    return false;
  }
  {
    std::string list;
    for (size_t i : active_idx_) list += (list.empty() ? "" : ",") + std::to_string(i + 1);
    RCLCPP_INFO(logger(), "  实际挂载的关节: [%s]（%zu/%zu）", list.c_str(), active_idx_.size(), ARM_DOF);
  }

  // 增益：URDF 没给 → 用内置默认值但打 WARN（不静默）；
  //       给了 → 安全解析 + 范围校验（超范围直接失败，避免被驱动静默截断）
  for (size_t i = 0; i < ARM_DOF; ++i) {
    const std::string kp_key = "kp" + std::to_string(i + 1);
    const std::string kd_key = "kd" + std::to_string(i + 1);

    if (p.count(kp_key)) {
      if (!parse_double(kp_key, get(kp_key), kp_[i])) return false;
      if (kp_[i] < kKpMin || kp_[i] > kKpMax) {
        RCLCPP_ERROR(logger(), "%s=%.3f 超出 MIT 协议范围 [%.0f, %.0f]，会被驱动静默截断",
                     kp_key.c_str(), kp_[i], kKpMin, kKpMax);
        return false;
      }
    } else {
      RCLCPP_WARN(logger(), "%s 未在 URDF 中提供，使用内置默认值 %.3f", kp_key.c_str(), kp_[i]);
    }

    if (p.count(kd_key)) {
      if (!parse_double(kd_key, get(kd_key), kd_[i])) return false;
      if (kd_[i] < kKdMin || kd_[i] > kKdMax) {
        RCLCPP_ERROR(logger(), "%s=%.3f 超出 MIT 协议范围 [%.0f, %.0f]，会被驱动静默截断",
                     kd_key.c_str(), kd_[i], kKdMin, kKdMax);
        return false;
      }
    } else {
      RCLCPP_WARN(logger(), "%s 未在 URDF 中提供，使用内置默认值 %.3f", kd_key.c_str(), kd_[i]);
    }

    // ── direction：电机转向（C-02）
    // 支持两种写法：
    //   <param name="direction">+1 -1 -1 +1 +1 +1</param>   ← 一个参数覆盖全部
    //   <param name="direction1">+1</param> ...             ← 逐个给（优先）
    {
      const std::string one = "direction" + std::to_string(i + 1);
      std::string txt;
      if (p.count(one)) {
        txt = get(one);
      } else if (direction_vec_.empty() && p.count("direction")) {
        direction_vec_ = split_ws(get("direction"));   // 懒解析一次
        if (direction_vec_.size() != ARM_DOF) {
          RCLCPP_ERROR(logger(), "direction 需要 %zu 个值，实际 %zu 个：\"%s\"",
                       ARM_DOF, direction_vec_.size(), get("direction").c_str());
          return false;
        }
      }
      if (!txt.empty()) {
        double v = 0.0;
        if (!parse_double(one, txt, v)) return false;
        direction_[i] = v;
      } else if (!direction_vec_.empty()) {
        double v = 0.0;
        if (!parse_double(one, direction_vec_[i], v)) return false;
        direction_[i] = v;
      } else {
        RCLCPP_WARN(logger(),
                    "%s 未在 URDF 中提供，使用内置默认值 %+.0f"
                    "（先用 tools/diagnostics/mirror_check.py 实测，别猜）",
                    one.c_str(), direction_[i]);
      }
      if (direction_[i] != 1.0 && direction_[i] != -1.0) {
        RCLCPP_ERROR(logger(), "%s=%+.0f 非法，只能是 +1 或 -1",
                     one.c_str(), direction_[i]);
        return false;
      }
    }
  }

  // ── CAN ID 映射（电机装反了但不想改固件 ID 时用）
  //
  //   <param name="joint_can_ids">1 2 3 4 6 5</param>
  //       joint1..joint6 各自用哪个电机发送 ID，接收 ID 自动 = 发送 ID + 0x10
  //   <param name="joint_master_ids">0x11 0x12 0x13 0x14 0x16 0x15</param>
  //       显式指定接收 ID（Master ID 不等于 +0x10 时才需要）
  if (p.count("joint_can_ids")) {
    const auto toks = split_ws(get("joint_can_ids"));
    if (toks.size() != ARM_DOF) {
      RCLCPP_ERROR(logger(), "joint_can_ids 需要 %zu 个值，实际 %zu 个：\"%s\"",
                   ARM_DOF, toks.size(), get("joint_can_ids").c_str());
      return false;
    }
    std::vector<uint32_t> ids;
    for (const auto& t : toks) {
      char* end = nullptr;
      const unsigned long v = std::strtoul(t.c_str(), &end, 0);  // 支持 5 和 0x05
      if (end == t.c_str() || v == 0 || v > 0x7FF) {
        RCLCPP_ERROR(logger(), "joint_can_ids 里有非法 ID：\"%s\"", t.c_str());
        return false;
      }
      ids.push_back(static_cast<uint32_t>(v));
    }
    // 检查重复：同一个 ID 出现两次会互相打架
    for (size_t a = 0; a < ids.size(); ++a)
      for (size_t b = a + 1; b < ids.size(); ++b)
        if (ids[a] == ids[b]) {
          RCLCPP_ERROR(logger(), "joint_can_ids 有重复 ID 0x%02X（关节 %zu 和 %zu）",
                       ids[a], a + 1, b + 1);
          return false;
        }
    send_can_ids_ = ids;
    for (size_t i = 0; i < ARM_DOF; ++i) recv_can_ids_[i] = send_can_ids_[i] + 0x10;
    RCLCPP_INFO(logger(), "CAN ID 映射（来自 joint_can_ids）:");
    for (size_t i = 0; i < ARM_DOF; ++i)
      RCLCPP_INFO(logger(), "  joint%zu → 发送 0x%02X / 接收 0x%02X",
                  i + 1, send_can_ids_[i], recv_can_ids_[i]);
  }
  if (p.count("joint_master_ids")) {
    const auto toks = split_ws(get("joint_master_ids"));
    if (toks.size() != ARM_DOF) {
      RCLCPP_ERROR(logger(), "joint_master_ids 需要 %zu 个值，实际 %zu 个",
                   ARM_DOF, toks.size());
      return false;
    }
    for (size_t i = 0; i < ARM_DOF; ++i) {
      char* end = nullptr;
      const unsigned long v = std::strtoul(toks[i].c_str(), &end, 0);
      if (end == toks[i].c_str() || v == 0 || v > 0x7FF) {
        RCLCPP_ERROR(logger(), "joint_master_ids 里有非法 ID：\"%s\"", toks[i].c_str());
        return false;
      }
      recv_can_ids_[i] = static_cast<uint32_t>(v);
    }
  }

  // ── 重力补偿（C-04）
  if (!get("gravity_compensation").empty())
    gravity_comp_ = to_bool(get("gravity_compensation"), false);
  if (!get("gravity_dry_run").empty())
    gravity_dry_run_ = to_bool(get("gravity_dry_run"), true);
  if (!get("gravity_scale").empty()) {
    double v = 1.0;
    if (!parse_double("gravity_scale", get("gravity_scale"), v)) return false;
    if (v < 0.0 || v > 1.5) {
      RCLCPP_ERROR(logger(), "gravity_scale=%.3f 超出 [0, 1.5]", v);
      return false;
    }
    gravity_scale_ = v;
  }
  if (!get("zero_gravity").empty())
    zero_gravity_ = to_bool(get("zero_gravity"), false);
  if (!get("zero_gravity_kd").empty()) {
    double v = 1.0;
    if (!parse_double("zero_gravity_kd", get("zero_gravity_kd"), v)) return false;
    if (v < 0.0 || v > 5.0) {
      RCLCPP_ERROR(logger(), "zero_gravity_kd=%.3f 超出 MIT 范围 [0, 5]", v);
      return false;
    }
    zero_gravity_kd_ = v;
    zero_gravity_kd_v_.fill(v);
  }
  if (!get("zero_gravity_kd_each").empty()) {
    std::vector<double> v;
    if (!parse_doubles("zero_gravity_kd_each", get("zero_gravity_kd_each"), v)) return false;
    if (v.size() == 1) v.assign(ARM_DOF, v[0]);
    if (v.size() != ARM_DOF) {
      RCLCPP_ERROR(logger(), "zero_gravity_kd_each 需要 1 或 6 个值，给了 %zu", v.size());
      return false;
    }
    for (size_t i = 0; i < ARM_DOF; ++i) {
      if (v[i] < 0.0 || v[i] > 5.0) {
        RCLCPP_ERROR(logger(), "zero_gravity_kd_each[%zu]=%.2f 超出 MIT 范围 [0,5]", i + 1, v[i]);
        return false;
      }
      zero_gravity_kd_v_[i] = v[i];
    }
  }
  if (!get("torque_mode").empty()) {
    const std::string s = get("torque_mode");
    torque_mode_ = (s == "true" || s == "1" || s == "True");
  }
  if (!get("zero_gravity_kp_floor").empty()) {
    std::vector<double> v;
    if (!parse_doubles("zero_gravity_kp_floor", get("zero_gravity_kp_floor"), v)) return false;
    if (v.size() == 1) v.assign(ARM_DOF, v[0]);
    if (v.size() != ARM_DOF) {
      RCLCPP_ERROR(logger(), "zero_gravity_kp_floor 需要 1 或 6 个值，给了 %zu", v.size());
      return false;
    }
    for (size_t i = 0; i < ARM_DOF; ++i) {
      if (v[i] < 0.0 || v[i] > 50.0) {
        RCLCPP_ERROR(logger(), "zero_gravity_kp_floor[%zu]=%.2f 超出 [0, 50]", i + 1, v[i]);
        return false;
      }
      zero_gravity_kp_floor_[i] = v[i];
    }
  }
  // ── 关节阻抗（柔性推拉）：1 个值广播到 6 轴，或 6 个空格分隔的值
  auto parse6 = [&](const char* key, double lo, double hi,
                    std::array<double, ARM_DOF>& dst) -> bool {
    if (get(key).empty()) return true;
    std::vector<double> v;
    if (!parse_doubles(key, get(key), v)) return false;
    if (v.size() == 1) v.assign(ARM_DOF, v[0]);
    if (v.size() != ARM_DOF) {
      RCLCPP_ERROR(logger(), "%s 需要 1 或 6 个值，给了 %zu", key, v.size());
      return false;
    }
    for (size_t i = 0; i < ARM_DOF; ++i) {
      if (!(v[i] >= lo && v[i] <= hi)) {
        RCLCPP_ERROR(logger(), "%s[%zu]=%.3f 超出 [%.1f, %.1f]", key, i + 1, v[i], lo, hi);
        return false;
      }
      dst[i] = v[i];
    }
    return true;
  };
  if (!parse6("impedance_kp", 0.0, 100.0, imp_kp_target_)) return false;
  if (!parse6("impedance_kd", 0.0, kKdMax, imp_kd_target_)) return false;
  imp_kp_now_ = imp_kp_target_;
  imp_kd_now_ = imp_kd_target_;
  if (!get("impedance_max_dev").empty()) {
    double v = 0.35;
    if (!parse_double("impedance_max_dev", get("impedance_max_dev"), v)) return false;
    if (!(v > 0.0 && v <= 1.5)) {
      RCLCPP_ERROR(logger(), "impedance_max_dev=%.3f 超出 (0, 1.5] rad", v);
      return false;
    }
    imp_max_dev_ = v;
  }

  // ── 夹爪参数（第 7 台电机，CAN 0x07）
  //
  // 默认 enabled=false：不加参数时行为与以前**完全一致**，
  // 不会因为多了这台电机而影响 6 轴。要用时显式打开。
  if (!get("gripper_enabled").empty()) {
    const std::string s = get("gripper_enabled");
    gripper_enabled_ = (s == "true" || s == "1" || s == "True");
  }
  if (!get("gripper_joint_name").empty()) {
    gripper_joint_name_ = get("gripper_joint_name");
  }
  if (!get("gripper_can_id").empty()) {
    unsigned id = 0;
    if (std::sscanf(get("gripper_can_id").c_str(), "%u", &id) != 1 || id > 0x3F) {
      RCLCPP_ERROR(logger(), "gripper_can_id=%s 非法（应为 0..63）",
                   get("gripper_can_id").c_str());
      return false;
    }
    gripper_send_can_id_ = id;
    gripper_recv_can_id_ = id + 0x10;
  }
  if (!get("gripper_dir").empty()) {
    double v = 1.0;
    if (!parse_double("gripper_dir", get("gripper_dir"), v)) return false;
    if (v != 1.0 && v != -1.0) {
      RCLCPP_ERROR(logger(), "gripper_dir=%.1f 只能是 +1 或 -1", v);
      return false;
    }
    gripper_direction_ = v;
  }
  if (!get("gripper_kp").empty()) {
    if (!parse_double("gripper_kp", get("gripper_kp"), gripper_kp_)) return false;
    if (!(gripper_kp_ >= 0.0 && gripper_kp_ <= 500.0)) {
      RCLCPP_ERROR(logger(), "gripper_kp=%.2f 超出 [0, 500]（MIT 协议 12 bit）", gripper_kp_);
      return false;
    }
  }
  if (!get("gripper_kd").empty()) {
    if (!parse_double("gripper_kd", get("gripper_kd"), gripper_kd_)) return false;
    if (!(gripper_kd_ >= kKdMin && gripper_kd_ <= kKdMax)) {
      RCLCPP_ERROR(logger(), "gripper_kd=%.3f 超出 [%.1f, %.1f]（MIT 协议 12 bit）",
                   gripper_kd_, kKdMin, kKdMax);
      return false;
    }
  }
  if (!get("gripper_tau_limit").empty()) {
    if (!parse_double("gripper_tau_limit", get("gripper_tau_limit"), gripper_tau_limit_))
      return false;
    if (!(gripper_tau_limit_ > 0.0)) {
      RCLCPP_ERROR(logger(), "gripper_tau_limit=%.2f 必须 > 0", gripper_tau_limit_);
      return false;
    }
  }
  if (!get("gripper_speed_limit").empty()) {
    if (!parse_double("gripper_speed_limit", get("gripper_speed_limit"),
                      gripper_speed_limit_)) return false;
  }
  // 标定区间（可选；没给就是"不限制"，标定脚本会把结果写进来）
  if (!get("gripper_min").empty() &&
      !parse_double("gripper_min", get("gripper_min"), gripper_min_)) return false;
  if (!get("gripper_max").empty() &&
      !parse_double("gripper_max", get("gripper_max"), gripper_max_)) return false;
  if (gripper_min_ > gripper_max_) {
    RCLCPP_ERROR(logger(), "gripper_min=%.4f > gripper_max=%.4f", gripper_min_, gripper_max_);
    return false;
  }
  // 电机型号：默认 DM4310。写成字符串更好读，映射到 enum。
  if (!get("gripper_motor_type").empty()) {
    const std::string s = get("gripper_motor_type");
    if (s == "DM4310" || s == "4310") gripper_motor_type_ = openarm::damiao_motor::MotorType::DM4310;
    else if (s == "DM4310P" || s == "4310P") gripper_motor_type_ = openarm::damiao_motor::MotorType::DM4310P;
    else if (s == "DM4340" || s == "4340") gripper_motor_type_ = openarm::damiao_motor::MotorType::DM4340;
    else if (s == "DM3507" || s == "3507") gripper_motor_type_ = openarm::damiao_motor::MotorType::DM3507;
    else if (s == "DM6006" || s == "6006") gripper_motor_type_ = openarm::damiao_motor::MotorType::DM6006;
    else if (s == "DMH6215" || s == "6215") gripper_motor_type_ = openarm::damiao_motor::MotorType::DMH6215;
    else {
      RCLCPP_ERROR(logger(), "不认识的 gripper_motor_type=%s"
                   "（支持 DM4310/DM4310P/DM4340/DM3507/DM6006/DMH6215）", s.c_str());
      return false;
    }
  }

  if (!get("zero_gravity_allow_low_pose").empty()) {
    const std::string s = get("zero_gravity_allow_low_pose");
    zero_gravity_allow_low_pose_ = (s == "true" || s == "1" || s == "True");
  }

  if (zero_gravity_) {
    // ══ 2026-11-26 实测后的结论：**开机就进零重力是不安全的** ══
    //
    // joint3 扫掠实测（algo/data/joint3_sweep.yaml）：
    //   q3=  0°  τ实测 0.40  模型 6.09   残差 -5.69  ← 被结构托住
    //   q3= 20°  τ实测 5.38  模型 5.47   残差 -0.43  ← 自由，模型吻合
    //   q3= 55°  τ实测 2.65  模型 3.14   残差 -0.48
    // joint2 更极端：它的 URDF 下限是 -2.10°，而 q2≈0 时只有 1.4° 余量，
    // 整场都坐在机械限位上，电机只出 0.3 N·m 而模型说要 2.4~5.6。
    //
    // 也就是说：零位（return_to_zero 的目的地）恰恰是**补偿误差最大**的位形。
    // 在那儿进零重力，tau_ff 会比真实需要多出 [2.1, 5.7] N·m，
    // 按 kd=1.5 算稳态漂移 80 / 217 °/s —— 机械臂会猛地往上冲。
    //
    // ⇒ 启动时不再允许直接进零重力。必须先位置控制走到自由位形，
    //   再调用服务 ~/set_zero_gravity 进入。
    RCLCPP_ERROR(logger(),
                 "★ 拒绝在启动时进入零重力：零位是机械结构托住的位形，"
                 "那里模型的补偿误差最大（实测 joint2 +2.1 / joint3 +5.7 N·m）。");
    RCLCPP_ERROR(logger(),
                 "  正确流程：① 先以位置控制启动（zero_gravity:=false）"
                 "  ② 走到自由位形（建议 q2 ≥ 30°、q3 ≥ 20°，离开机械限位）");
    RCLCPP_ERROR(logger(),
                 "            ③ ros2 service call ~/set_zero_gravity "
                 "std_srvs/srv/SetBool \"{data: true}\"");
    RCLCPP_ERROR(logger(), "  已自动改为位置控制模式启动。");
    zero_gravity_ = false;          // 强制关掉，走位置控制
    gravity_comp_ = true;           // 但重力补偿照常开着（位置控制下更省力）
    gravity_dry_run_ = false;
  }
  if (!get("urdf_file").empty()) urdf_file_ = get("urdf_file");

  // ── 拖动示教 / 重力补偿的安全参数（C-05 之后新增）
  if (!get("gravity_params_path").empty()) gravity_params_path_ = get("gravity_params_path");

  // 恒定力矩偏置修正（N·m），例如 "0 0.30 -0.55 0 0 0"
  // 摩擦前馈（库仑）。6 个数或 1 个数；默认只给 joint3 0.9 N·m
  if (!get("friction_ff").empty()) {
    std::vector<double> v;
    for (const auto& tok : split_ws(get("friction_ff"))) {
      double d = 0.0;
      if (!parse_double("friction_ff", tok, d)) return false;
      v.push_back(d);
    }
    if (v.size() == 1) v.assign(ARM_DOF, v[0]);
    if (v.size() != ARM_DOF) {
      RCLCPP_ERROR(logger(), "friction_ff 需要 %zu 个（或 1 个）数，实际 %zu",
                   ARM_DOF, v.size());
      return false;
    }
    friction_ff_.assign(v.begin(), v.end());

  }
  if (!get("friction_eps").empty()) {
    double v = 0.01;
    if (!parse_double("friction_eps", get("friction_eps"), v)) return false;
    // 允许 0.001~1.0：小值才是我们要的（大值会把低速补偿削掉）
    if (v < 0.001 || v > 1.0) {
      RCLCPP_ERROR(logger(), "friction_eps=%.4f 超出 [0.001, 1] rad/s", v);
      return false;
    }
    friction_eps_ = v;
  }
  RCLCPP_WARN(logger(),
                "======== 摩擦前馈: [%.3f %.3f %.3f %.3f %.3f %.3f] N·m  eps=%.3f ========",
                friction_ff_[0], friction_ff_[1], friction_ff_[2],
                friction_ff_[3], friction_ff_[4], friction_ff_[5], friction_eps_);
  j3_breakaway_enabled_ = to_bool(get("j3_breakaway"), false);
  RCLCPP_INFO(logger(), "J3 起动补偿: %s", j3_breakaway_enabled_ ? "开启" : "关闭");
  if (!get("friction_debug").empty()) {
    friction_debug_ = to_bool(get("friction_debug"), false);
  }
  if (!get("gravity_trim").empty()) {
    std::vector<double> v;
    for (const auto& tok : split_ws(get("gravity_trim"))) {
      double d = 0.0;
      if (!parse_double("gravity_trim", tok, d)) return false;
      v.push_back(d);
    }
    if (v.size() != ARM_DOF) {
      RCLCPP_ERROR(logger(), "gravity_trim 需要 %zu 个数，实际 %zu", ARM_DOF, v.size());
      return false;
    }
    gravity_trim_.assign(v.begin(), v.end());
    RCLCPP_WARN(logger(), "恒定力矩偏置修正: [%.3f %.3f %.3f %.3f %.3f %.3f] N·m",
                gravity_trim_[0], gravity_trim_[1], gravity_trim_[2],
                gravity_trim_[3], gravity_trim_[4], gravity_trim_[5]);
  }
  if (!get("gravity_ramp_time").empty()) {
    double v = 3.0;
    if (!parse_double("gravity_ramp_time", get("gravity_ramp_time"), v)) return false;
    if (v < 0.0 || v > 30.0) {
      RCLCPP_ERROR(logger(), "gravity_ramp_time=%.2f 超出 [0, 30] s", v);
      return false;
    }
    gravity_ramp_time_ = v;
  }
  if (!get("tau_limit").empty()) {
    std::vector<double> v;
    for (const auto& tok : split_ws(get("tau_limit"))) {
      double d = 0.0;
      if (!parse_double("tau_limit", tok, d)) return false;
      v.push_back(d);
    }
    if (v.size() != ARM_DOF) {
      RCLCPP_ERROR(logger(), "tau_limit 需要 %zu 个数，实际 %zu", ARM_DOF, v.size());
      return false;
    }
    for (double x : v)
      if (x <= 0.0) { RCLCPP_ERROR(logger(), "tau_limit 必须为正"); return false; }
    tau_limit_.assign(v.begin(), v.end());
  }
  if (!get("zero_gravity_vel_limit").empty()) {
    double v = 2.0;
    if (!parse_double("zero_gravity_vel_limit", get("zero_gravity_vel_limit"), v)) return false;
    if (v <= 0.0 || v > 20.0) {
      RCLCPP_ERROR(logger(), "zero_gravity_vel_limit=%.2f 超出 (0, 20]", v);
      return false;
    }
    zero_gravity_vel_limit_ = v;
  }

  if (zero_gravity_) {
    RCLCPP_INFO(logger(), "模式: **零重力拖动示教**（kp=0, kd=%.2f）", zero_gravity_kd_);
  }
  if (gravity_comp_) {
    // 默认路径：<share>/hw_arm_description/urdf/hw_arm.urdf（构建期生成）
    if (urdf_file_.empty()) {
      try {
        urdf_file_ = ament_index_cpp::get_package_share_directory("hw_arm_description") +
                     "/urdf/hw_arm.urdf";
      } catch (const std::exception& e) {
        RCLCPP_ERROR(logger(), "找不到 hw_arm_description 包: %s", e.what());
        return false;
      }
    }
    model_ = std::make_unique<hw_arm_algorithms::RobotModel>();
    if (!model_->load(urdf_file_)) {
      RCLCPP_ERROR(logger(), "加载 URDF 失败: %s", urdf_file_.c_str());
      for (const auto& e : model_->validation().errors)
        RCLCPP_ERROR(logger(), "  %s", e.c_str());
      model_.reset();
      return false;
    }
    for (const auto& w : model_->validation().warnings)
      RCLCPP_WARN(logger(), "URDF 校验: %s", w.c_str());

    ws_ = std::make_unique<hw_arm_algorithms::RobotWorkspace>(*model_);
    // gravity_tau_ 是 std::array，构造即已清零，不需要 assign

      // ── 加载辨识出的重力参数（C-05）
      //   给了 gravity_params_path 就必须读成功，否则直接返回 false ——
      //   不能静默退回标称 CAD 参数（残差 0.88 N·m 是辨识后 0.18 的 5 倍），
      //   否则使用者以为自己加载了辨识结果，其实用的是 CAD 参数。
      if (!gravity_params_path_.empty()) {
        std::string err;
        if (!hw_arm_algorithms::loadGravityParams(gravity_params_path_, gparams_, &err)) {
          RCLCPP_ERROR(logger(), "读不到重力参数 %s：%s",
                       gravity_params_path_.c_str(), err.c_str());
          return false;
        }
          // ── 维度对齐（2026-12-04 夹爪电机接入后必需）
          //
          // θ̂ 是在 **6 自由度** 模型上辨识的（60 = 6 体 × 10）。
          // 夹爪电机接入后 URDF 变成 7 自由度（gripper_joint 由 fixed 改 revolute），
          // 于是 gravityParamCount() = 70、nv() = 7。
          //
          // ⚠️ 而 computeGravityFromParams() 在 theta.size() != Y.cols() 时
          //    **静默返回全 0**（不报错）—— 那等于重力补偿彻底失效，机械臂直接掉。
          //    所以这里必须显式补齐，并留日志。
          //
          // 补 10 个 0 到**末尾**是正确的：θ 布局是"按关节顺序、每体 10 个"，
          // 第 7 个位置正好对应 gripper_motor_link，它在 URDF 里**没有 inertial**
          // （质量 0），所以那 10 个 0 是它的真实参数，不是近似。
          // 实测：补零后 7 自由度模型的前 6 轴 g(q) 与 6 自由度模型
          //       最大差 0.00e+00（零位 / q2=30 q3=25 / q2=60 q3=70 / 随机位形）。
          const size_t np_expected =
              static_cast<size_t>(hw_arm_algorithms::gravityParamCount(*model_));
          if (gparams_.theta.size() != np_expected) {
            const size_t nv_expected = static_cast<size_t>(model_->nv());
            if (gparams_.theta.size() + 10 == np_expected &&
                gparams_.theta.size() == ARM_DOF * 10) {
              Eigen::VectorXd padded =
                  Eigen::VectorXd::Zero(static_cast<Eigen::Index>(np_expected));
              padded.head(static_cast<Eigen::Index>(gparams_.theta.size())) = gparams_.theta;
              gparams_.theta = padded;
              RCLCPP_WARN(logger(),
                          "重力参数被补齐：%zu -> %zu。**这不该发生！**"
                          " 说明 RobotModel 没锁住夹爪关节（URDF 里没叫 gripper_joint？），"
                          " 夹爪会混进动力学模型",
                          (size_t)ARM_DOF * 10, np_expected);
            } else {
              RCLCPP_ERROR(logger(), "重力参数维度不符：theta=%zu，期望 %zu",
                           gparams_.theta.size(), np_expected);
              return false;
            }
            // offsets / friction 同理补齐（末尾补 0）
            if (gparams_.offsets.size() != nv_expected) {
              Eigen::VectorXd o = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(nv_expected));
              const auto n = std::min<size_t>(gparams_.offsets.size(), nv_expected);
              if (n) { o.head(static_cast<Eigen::Index>(n)) =
                       gparams_.offsets.head(static_cast<Eigen::Index>(n)); }
              gparams_.offsets = o;
            }
            if (gparams_.friction.size() != nv_expected) {
              Eigen::VectorXd f = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(nv_expected));
              const auto n = std::min<size_t>(gparams_.friction.size(), nv_expected);
              if (n) { f.head(static_cast<Eigen::Index>(n)) =
                       gparams_.friction.head(static_cast<Eigen::Index>(n)); }
              gparams_.friction = f;
            }
          }
        RCLCPP_INFO(logger(),
                    "重力参数: %s\\n  rank=%d  rms=%.4f  holdout=%.4f  偏移 %zu / 摩擦 %zu",
                    gravity_params_path_.c_str(), gparams_.rank, gparams_.rms,
                    gparams_.holdout_rms, gparams_.offsets.size(),
                    gparams_.friction.size());
      } else {
        RCLCPP_WARN(logger(),
                    "未指定 gravity_params_path —— 重力前馈用 URDF 标称惯性参数");
      }
      if (gravity_ramp_time_ > 0.0)
        RCLCPP_INFO(logger(), "重力斜坡: %.1f s", gravity_ramp_time_);

    RCLCPP_INFO(logger(),
                "重力补偿: 开（scale=%.2f, dry_run=%s）URDF=%s 总质量=%.4f kg",
                gravity_scale_, gravity_dry_run_ ? "true" : "false",
                urdf_file_.c_str(), model_->totalMass());
    {
      Eigen::VectorXd q = Eigen::VectorXd::Zero(model_->nq());
      Eigen::VectorXd g(model_->nv());
      // ⚠️ 这里打的是**标称 URDF**（CAD 惯性）的重力矩，不是 θ̂ 的。
      //    2026-11-26 发现：日志只写 "g(q=0)=...（可用于核对期望值）"，
      //    很容易被误读成"θ̂ 模型在零位的预测"。
      //    q=0 处两者差很多（joint3：标称 4.02 vs θ̂ 6.09），
      //    拿标称值去和实测比会得出完全错误的结论。
      hw_arm_algorithms::computeGravity(*model_, *ws_, q, g);
      RCLCPP_INFO(logger(),
                  "  g(q=0) 标称URDF = [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f] N·m",
                  g[0], g[1], g[2], g[3], g[4], g[5]);
      if (gparams_.valid && gparams_.theta.size() == model_->nv() * 10) {
        const Eigen::VectorXd off =
            gparams_.offsets.size() == model_->nv() ? gparams_.offsets
                                                    : Eigen::VectorXd::Zero(model_->nv());
        Eigen::VectorXd gid(model_->nv());
        hw_arm_algorithms::computeGravityFromParamsAndOffset(
            *model_, *ws_, q, gparams_.theta, off, gid);
        RCLCPP_INFO(logger(),
                    "  g(q=0) θ̂模型    = [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f] N·m"
                    "  ← 这才是实际下发的前馈基础",
                    gid[0], gid[1], gid[2], gid[3], gid[4], gid[5]);
      }
    }
  } else {
    RCLCPP_INFO(logger(), "重力补偿: 关（tau_ff 只来自控制器）");
  }

  RCLCPP_INFO(logger(),
              "配置: can=%s can_fd=%s require_all=%s return_to_zero=%s refresh_per_cycle=%d",
              can_interface_.c_str(), can_fd_ ? "true" : "false",
              require_all_motors_ ? "true" : "false", return_to_zero_ ? "true" : "false",
              refresh_per_cycle_);
  return true;
}

// 关节名直接取 URDF 声明（不再用 "openarm_" + prefix + "jointN" 拼接）
void HwArmHW::resolve_joint_names(const hardware_interface::HardwareInfo& info) {
  joint_names_.clear();
  for (const auto& j : info.joints) joint_names_.push_back(j.name);
}

// ────────────────────────────────────────────────────────── on_init
CallbackReturn HwArmHW::on_init(const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (!parse_config(info)) return CallbackReturn::ERROR;

  resolve_joint_names(info);

  if (joint_names_.size() != ARM_DOF) {
    RCLCPP_ERROR(logger(), "URDF 声明了 %zu 个关节，本插件固定 6 轴（HwArmHW::ARM_DOF=%zu）",
                 joint_names_.size(), ARM_DOF);
    return CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < ARM_DOF; ++i) {
    RCLCPP_INFO(logger(), "  joint%zu: %s", i + 1, joint_names_[i].c_str());
  }

  RCLCPP_INFO(logger(), "打开 %s（CAN-FD %s）…", can_interface_.c_str(),
              can_fd_ ? "on" : "off");
  try {
    openarm_ = std::make_unique<openarm::can::socket::OpenArm>(can_interface_, can_fd_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger(), "打开 CAN 接口失败: %s", e.what());
    return CallbackReturn::ERROR;
  }

  // 只把「实际存在的电机」注册进去：openarm_can 的所有 _all 操作都作用在这批设备上，
  // 因此不会对空 ID 发帧（无 ACK 会推高 TEC 直到 bus-off）
  {
    std::vector<openarm::damiao_motor::MotorType> types;
    std::vector<uint32_t> send_ids, recv_ids;
    for (size_t i : active_idx_) {
      types.push_back(MOTOR_TYPES[i]);
      send_ids.push_back(send_can_ids_[i]);
      recv_ids.push_back(recv_can_ids_[i]);
    }
    openarm_->init_arm_motors(types, send_ids, recv_ids);
  }

  // ── 夹爪电机注册（第 7 台，独立于 6 轴）
  //
  // init_gripper_motor 内部会调 register_dm_device_collection()，
  // 把夹爪塞进 sub_dm_device_collections_，于是后面的
  // enable_all / disable_all / set_zero_all / recv_all **自动包含它**。
  if (gripper_enabled_) {
    openarm_->init_gripper_motor(gripper_motor_type_, gripper_send_can_id_,
                                 gripper_recv_can_id_);
    RCLCPP_INFO(logger(), "夹爪电机已注册: 型号=%d 发送 0x%02X / 接收 0x%02X "
                "kp=%.1f kd=%.2f tau_limit=%.2f dir=%+.0f",
                static_cast<int>(gripper_motor_type_), gripper_send_can_id_,
                gripper_recv_can_id_, gripper_kp_, gripper_kd_,
                gripper_tau_limit_, gripper_direction_);
    if (gripper_min_ < -1e8 && gripper_max_ > 1e8) {
      RCLCPP_WARN(logger(), "夹爪区间未标定（gripper_min/max 未给）—— "
                  "先跑 calibrate_gripper.py，否则没有软限位保护");
    } else {
      RCLCPP_INFO(logger(), "夹爪区间（关节坐标）: [%.4f, %.4f] rad = [%.1f, %.1f]°",
                  gripper_min_, gripper_max_,
                  gripper_min_ * 57.29577951308232, gripper_max_ * 57.29577951308232);
    }
  }

  pos_commands_.assign(ARM_DOF, 0.0);
  vel_commands_.assign(ARM_DOF, 0.0);
  tau_commands_.assign(ARM_DOF, 0.0);
  pos_states_.assign(ARM_DOF, 0.0);
  vel_states_.assign(ARM_DOF, 0.0);
  tau_states_.assign(ARM_DOF, 0.0);

  // 构建身份：日志本身成为"跑的是哪个提交"的证据
  RCLCPP_INFO(logger(), "构建身份: %s  源码指纹 %s  @ %sZ",
              HW_ARM_GIT_COMMIT, HW_ARM_SRC_HASH, HW_ARM_BUILD_TIME);
  RCLCPP_INFO(logger(), "HwArmHW 初始化完成");
  return CallbackReturn::SUCCESS;
}

// ────────────────────────────────────────────────────── on_configure
CallbackReturn HwArmHW::on_configure(const rclcpp_lifecycle::State& /*prev*/) {
  if (!openarm_) return CallbackReturn::ERROR;
  openarm_->refresh_all();
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  openarm_->recv_all();
  return CallbackReturn::SUCCESS;
}

// ──────────────────────────────────────────────── export interfaces
std::vector<hardware_interface::StateInterface> HwArmHW::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> out;
  out.reserve(ARM_DOF * 3);
  for (size_t i = 0; i < ARM_DOF; ++i) {
    out.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &pos_states_[i]);
    out.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &vel_states_[i]);
    out.emplace_back(joint_names_[i], hardware_interface::HW_IF_EFFORT, &tau_states_[i]);
    // 重力前馈的**评估值**（不同于 effort：effort 是电机实测输出）
    // 为什么导出：上层阻抗控制器需要 g(q) 作为前馈项，而且必须和硬件用
    // **同一个模型、同一份 θ̂**。各算一遍迟早会不一致。
    // 注意：本接口在 write() 里更新，控制器在下一周期的 update() 读到，
    //       延迟一个控制周期（8 ms @125 Hz），对重力这种慢变量无所谓。
    out.emplace_back(joint_names_[i], "gravity_torque", &gravity_tau_[i]);
  }
  // ── 夹爪状态（只有 enabled 时才导出，避免 URDF 里没有这个关节时
  //    controller_manager 报 "state interface not available"）
  if (gripper_enabled_) {
    out.emplace_back(gripper_joint_name_, hardware_interface::HW_IF_POSITION,
                     &gripper_pos_state_);
    out.emplace_back(gripper_joint_name_, hardware_interface::HW_IF_VELOCITY,
                     &gripper_vel_state_);
    out.emplace_back(gripper_joint_name_, hardware_interface::HW_IF_EFFORT,
                     &gripper_tau_state_);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> HwArmHW::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> out;
  out.reserve(ARM_DOF * 3);
  for (size_t i = 0; i < ARM_DOF; ++i) {
    out.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &pos_commands_[i]);
    out.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &vel_commands_[i]);
    out.emplace_back(joint_names_[i], hardware_interface::HW_IF_EFFORT, &tau_commands_[i]);
  }
  // ── 夹爪命令：位置 + 力矩（不导出 velocity，夹爪不需要速度插值）
  if (gripper_enabled_) {
    out.emplace_back(gripper_joint_name_, hardware_interface::HW_IF_POSITION,
                     &gripper_pos_command_);
    out.emplace_back(gripper_joint_name_, hardware_interface::HW_IF_EFFORT,
                     &gripper_tau_command_);
  }
  return out;
}

// ─────────────────────────────────────────────────────── on_activate
CallbackReturn HwArmHW::on_activate(const rclcpp_lifecycle::State& /*prev*/) {
  j3_breakaway_.reset();
  if (!openarm_) return CallbackReturn::ERROR;

  openarm_->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);

  // ⚠️ 关键：必须先确认能读到反馈，**再**使能。
  // 之前直接 enable_all() 的问题：此刻还没收到任何状态帧，Motor 里的 position 还是 0，
  // 于是"把命令初始化为当前位置"等于把命令初始化成 0 —— 一使能电机就被驱动到 0 位。
  // 实测就是这么把 6 台电机拉回 0 的。
  // ★ R6：逐轴校验，而不是"任一轴有响应就使能全部"。
  //
  // 旧逻辑 `position != 0 || error_code != 0` 有三个问题：
  //   ① 任一轴响应就 got_feedback=true，其余轴可能一次都没回包；
  //   ② 未响应轴的缓存是 0，使能后会拿到**基于假零位**的命令；
  //   ③ 位置合法的 0 会被当成"没反馈"，而故障码非 0 反而被当成"有反馈"。
  //
  // 新逻辑：每个要用的轴都必须 ever_responded() + 未过期 + 无故障码。
  std::vector<bool> axis_ok(active_idx_.size(), false);
  bool all_ready = false;
  for (int attempt = 0; attempt < 20 && !all_ready; ++attempt) {
    openarm_->refresh_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    openarm_->recv_all(5000);

    const auto& ms = openarm_->get_arm().get_motors();
    all_ready = true;
    for (size_t k = 0; k < active_idx_.size(); ++k) {
      bool ok = false;
      if (k < ms.size()) {
        const auto& st = openarm_->get_arm().get_link_stats(static_cast<int>(k));
        const int err = ms[k].get_error_code();
        ok = st.ever_responded() &&
             !st.is_stale(std::chrono::milliseconds(stale_warn_ms_)) &&
             (err < 0x8);
      }
      axis_ok[k] = ok;
      if (!ok) all_ready = false;
    }
  }

  if (!all_ready) {
    // 逐轴点名，指出到底哪几轴没就绪
    for (size_t k = 0; k < axis_ok.size(); ++k) {
      if (axis_ok[k]) continue;
      const size_t j = active_idx_[k];
      RCLCPP_ERROR(logger(), "  轴 %zu (%s) 未就绪：无反馈 / 反馈过期 / 有故障码",
                   j, k < joint_names_.size() ? joint_names_[j].c_str() : "?");
    }
  }
  if (!all_ready) {
    // ⚠️ 以前这里 return ERROR —— 然后 controller_manager 会抛
    //    std::runtime_error("Failed to set the initial state ... to active")，
    //    整个 ros2_control_node **SIGABRT 退出**（exit code -6），
    //    joint_state_broadcaster 也跟着没了 → RViz 一堆连杆叠在原点。
    //
    //    现在改成「软失败」：硬件保持 active 但**不使能电机**，
    //    read/write 照常跑（只读不写），这样：
    //      · RViz / joint_states 正常运行，方便排查
    //      · 电机一动不动（安全）
    //      · 日志里有明确的错误 + 总线计数
    motors_ready_ = false;
    log_bus_status(openarm_->get_bus_status(), "on_activate");
    RCLCPP_ERROR(logger(),
                 "%zu 台电机中有轴未就绪（%d 次尝试 / %.1f 秒）。"
                 "**电机保持失能**，不会动。",
                 active_idx_.size(), 20, 1.0);
    RCLCPP_ERROR(logger(),
                 "  排查：can0 是否 UP（ip -br link show can0）、bitrate 是否 1M、"
                 "电机是否上电、CAN_H/CAN_L 是否接反、终端电阻 120Ω");
    RCLCPP_ERROR(logger(),
                 "  手动验证：python3 src/hw_arm_description/scripts/scan_motors.py");
    return CallbackReturn::SUCCESS;   // ← 不再让整个节点崩掉
  }
  motors_ready_ = true;

  openarm_->enable_all();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  openarm_->recv_all();

  // 打印每台已注册电机的初始状态
  const auto& motors = openarm_->get_arm().get_motors();
  for (size_t k = 0; k < active_idx_.size() && k < motors.size(); ++k) {
    const size_t j = active_idx_[k];
    // ⚠️ 这里必须和 read() 一样做「电机坐标系 → 关节坐标系」转换。
    //    以前直接写 pos_states_[j] = get_position()（电机坐标），
    //    而 read() 写的是 direction * get_position()（关节坐标）。
    //    结果：joint2/joint3（direction=-1）激活时 pos_commands_ 是镜像值，
    //    write() 再乘一次 direction，目标就变成了 -q_motor。
    //    姿态接近零位时误差很小看不出来；一旦在大角度激活，
    //    误差可达 2·|q|，kp=70 时就是上百 N·m —— "猛冲"的来源之一。
    const double d = direction_[j];
    const double q = d * motors[k].get_position();       // 关节坐标系
    const int err = motors[k].get_error_code();
    pos_states_[j] = q;
    // 关键安全措施：命令必须初始化为「当前实测位置」。
    // 否则 ros2_control 的命令缓冲区是 0，使能后的第一帧 write() 会把 0 发下去，
    // 电机会以 kp * |q| 的力矩猛冲回零（kp=70、q=1.1rad 时就是 79 N·m）。
    pos_commands_[j] = q;
    vel_commands_[j] = 0.0;
    tau_commands_[j] = 0.0;
    RCLCPP_INFO(logger(), "  %s: q=%.4f err=0x%X（命令已初始化为当前位置）",
                joint_names_[j].c_str(), q, err);
  }
  RCLCPP_INFO(logger(), "已使能 %zu 台电机", active_idx_.size());

  // ── 夹爪：同样必须把命令初始化为**当前实测位置**
  //
  // 和 6 轴同一个道理：ros2_control 的命令缓冲初始是 0，
  // 若夹爪当前在 1.2 rad，第一帧 write() 会以 kp=20 输出 24 N·m 猛合 ——
  // 夹爪机构很容易被顶坏，或者夹到手。
  if (gripper_enabled_) {
    auto* gm = openarm_->get_gripper().get_motor();
    if (gm != nullptr) {
      const double gq = gripper_direction_ * gm->get_position();
      gripper_pos_state_ = gq;
      gripper_vel_state_ = gripper_direction_ * gm->get_velocity();
      gripper_tau_state_ = gripper_direction_ * gm->get_torque();
      gripper_pos_command_ = gq;      // ← 关键：初始化为当前位置
      gripper_tau_command_ = 0.0;
      gripper_ready_ = true;
      const int gerr = gm->get_error_code();
      RCLCPP_INFO(logger(), "  夹爪 %s: q=%.4f rad err=0x%X（命令已初始化为当前位置）",
                  gripper_joint_name_.c_str(), gq, gerr);
      if (gerr >= 0x8) {
        RCLCPP_ERROR(logger(), "  夹爪报错 0x%X（0x8+ 为故障）—— 请检查", gerr);
      }
    } else {
      gripper_ready_ = false;
      RCLCPP_ERROR(logger(), "  夹爪电机对象为空（注册失败？）");
    }

    // ⚠️ 夹爪没响应就**必须停止给它发帧**。
    //    对不存在的 CAN ID 持续发帧会没有 ACK、错误计数飙升，最后整条总线 bus-off，
    //    连带 6 个关节一起掉线。宁可夹爪不用，也不能拖垮机械臂。
    if (!gripper_ready_) {
      gripper_enabled_ = false;
      RCLCPP_ERROR(logger(),
                   "夹爪 0x%02X 无反馈 -> **已关闭夹爪输出**（不再发帧，避免拖垮总线）。"
                   "查：电机是否上电、ID 是否为 0x%02X（python3 scan_motors.py --ids 7）",
                   gripper_send_can_id_, gripper_send_can_id_);
    }
  }

  if (return_to_zero_) {
    return_to_zero();
  }

  // G02：激活时刻必须记下来，否则 ramp 恒为满额。
  //   放在 return_to_zero() **之后**：回零是个阻塞的 100 步插值，
  //   若在它之前起算，回零结束时斜坡可能已经满额，正好在操作者以为
  //   "还有 5 秒可以扶稳"的时候把重力全部加上。
  ramp_t0_ = steady_now();

  // ── 运行时切换零重力的服务
  //   用法：
  //     ros2 service call /hw_arm_hardware_interface/set_zero_gravity \
  //         std_srvs/srv/SetBool "{data: true}"    # 进入
  //         ... "{data: false}"                    # 退出
  // 每次激活都从「位置控制」开始：旧的软模式、过渡状态、未处理请求全部作废
  {
    std::lock_guard<std::mutex> lk(req_mtx_);
    pending_mode_ = ModeReq::None;
    pending_gains_ = false;
    q_snapshot_valid_ = false;
  }
  zero_gravity_srv_mode_ = false;
  impedance_srv_mode_ = false;
  soft_gains_imp_ = false;
  kp_scale_ = 1.0;

  // ── 运行时切换模式的服务（回调只登记请求，由实时线程在 write() 里应用）
  //   ros2 service call /hw_arm_hardware_interface/set_zero_gravity std_srvs/srv/SetBool "{data: true}"
  //   ros2 service call /hw_arm_hardware_interface/set_impedance    std_srvs/srv/SetBool "{data: true}"
  //   data=false 都是回到位置控制（保持当前位形）
  auto node = get_node();
  if (node && !zero_g_srv_) {
    auto make_cb = [this](ModeReq on_mode, const char* name) {
      return [this, on_mode, name](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                                   std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        std::lock_guard<std::mutex> lk(req_mtx_);
        if (req->data) {
          std::string why;
          if (!check_soft_mode_entry(why)) {
            res->success = false;
            res->message = why;
            RCLCPP_ERROR(logger(), "[%s] %s", name, why.c_str());
            return;
          }
        }
        pending_mode_ = req->data ? on_mode : ModeReq::Position;
        res->success = true;
        res->message = std::string(name) + (req->data ? " ON（已登记，下一控制周期生效）"
                                                      : " OFF → 位置控制");
      };
    };
    zero_g_srv_ = node->create_service<std_srvs::srv::SetBool>(
        "~/set_zero_gravity", make_cb(ModeReq::ZeroGravity, "zero-gravity"));
    impedance_srv_ = node->create_service<std_srvs::srv::SetBool>(
        "~/set_impedance", make_cb(ModeReq::Impedance, "impedance"));

    // 阻抗参数运行时可调：
    //   ros2 param set /hw_arm_hardware_interface impedance.kp "[15.,20.,15.,4.,2.,2.]"
    //   ros2 param set /hw_arm_hardware_interface impedance.kd "[1.3,1.4,1.0,0.5,0.3,0.3]"
    //   ros2 param set /hw_arm_hardware_interface impedance.max_dev 0.35
    // kp/kd 的变化在实时线程里按速率逼近，不会出现力矩阶跃。
    const std::vector<double> kp0(imp_kp_target_.begin(), imp_kp_target_.end());
    const std::vector<double> kd0(imp_kd_target_.begin(), imp_kd_target_.end());
    if (!node->has_parameter("impedance.kp")) node->declare_parameter("impedance.kp", kp0);
    if (!node->has_parameter("impedance.kd")) node->declare_parameter("impedance.kd", kd0);
    if (!node->has_parameter("impedance.max_dev"))
      node->declare_parameter("impedance.max_dev", imp_max_dev_);
    imp_param_cb_ = node->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& ps) {
          rcl_interfaces::msg::SetParametersResult r;
          r.successful = true;
          std::lock_guard<std::mutex> lk(req_mtx_);
          std::array<double, ARM_DOF> kp = pending_gains_ ? pending_kp_ : imp_kp_target_;
          std::array<double, ARM_DOF> kd = pending_gains_ ? pending_kd_ : imp_kd_target_;
          double md = pending_gains_ ? pending_max_dev_ : imp_max_dev_;
          bool touched = false;
          for (const auto& p : ps) {
            const std::string& n = p.get_name();
            if (n == "impedance.kp" || n == "impedance.kd") {
              touched = true;
              std::vector<double> v;
              try { v = p.as_double_array(); } catch (const std::exception&) {
                r.successful = false;
                r.reason = n + " 必须是 double 数组（写 15.0 而不是 15）";
                return r; }
              if (v.size() == 1) v.assign(ARM_DOF, v[0]);
              const double hi = (n == "impedance.kp") ? 100.0 : kKdMax;
              if (v.size() != ARM_DOF) {
                r.successful = false; r.reason = n + " 需要 1 或 6 个值"; return r; }
              for (double x : v)
                if (!(x >= 0.0 && x <= hi)) {
                  r.successful = false;
                  r.reason = n + " 超出 [0, " + std::to_string(hi) + "]";
                  return r;
                }
              auto& dst = (n == "impedance.kp") ? kp : kd;
              std::copy(v.begin(), v.end(), dst.begin());
            } else if (n == "impedance.max_dev") {
              touched = true;
              double v = 0.0;
              try { v = p.as_double(); } catch (const std::exception&) {
                r.successful = false; r.reason = "impedance.max_dev 必须是 double"; return r; }
              if (!(v > 0.0 && v <= 1.5)) {
                r.successful = false; r.reason = "impedance.max_dev 超出 (0, 1.5] rad"; return r; }
              md = v;
            }
          }
          if (!touched) return r;   // 与阻抗无关的参数（如 use_sim_time）
          pending_kp_ = kp;
          pending_kd_ = kd;
          pending_max_dev_ = md;
          pending_gains_ = true;
          return r;
        });
  }
  return CallbackReturn::SUCCESS;
}

// ───────────────────────────────────────────────────── on_deactivate
CallbackReturn HwArmHW::on_deactivate(const rclcpp_lifecycle::State& /*prev*/) {
  if (openarm_) {
    for (int i = 0; i < 3; ++i) {
      openarm_->disable_all();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      openarm_->recv_all();
    }
  }
  return CallbackReturn::SUCCESS;
}

// ───────────────────────────────────────────────────────────── read
return_type HwArmHW::read(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  if (!openarm_) return return_type::ERROR;

  // 状态刷新：每周期刷新 refresh_per_cycle_ 台，轮转覆盖，避免突发
  if (refresh_per_cycle_ > 0 && !active_idx_.empty()) {
    const size_t n = active_idx_.size();
    const size_t cnt = std::min<size_t>(static_cast<size_t>(refresh_per_cycle_), n);
    for (size_t k = 0; k < cnt; ++k) {
      openarm_->refresh_one(static_cast<int>((cycle_count_ + k) % n));
    }
  }
  ++cycle_count_;
  openarm_->recv_all();

  // ① 总线级：bus-off / error-passive / 接口掉线 —— 再发帧也没意义
  if (hard_bus_fault(openarm_->get_bus_status())) {
    RCLCPP_ERROR_THROTTLE(logger(), throttle_clock(), 2000,
                          "CAN 总线硬故障，请求去激活");
    log_bus_status(openarm_->get_bus_status(), "read");
    state_stale_any_ = true;
    fault_latched_ = true;   // 硬故障同样锁存
    return return_type::ERROR;
  }
  // ② 软故障（ack error / FIFO 溢出）：只告警，不中断控制
  if (!openarm_->is_bus_healthy()) {
    RCLCPP_WARN_THROTTLE(logger(), throttle_clock(), 5000, "CAN 总线有错误计数，详见日志");
    log_bus_status(openarm_->get_bus_status(), "read(warn)");
  }

  // ③ 电机级：把状态按 active_idx_ 映射回关节下标
  //
  // ★ R7：先查**逐轴反馈时效**再采信数据。
  //   只查总线状态不够：CAN 上其他节点还在 ACK 时，掉线的那个轴不会触发
  //   bus-off，它的 Motor 缓存里仍是旧值 —— 旧位置会被当成新位置发布。
  if (axis_stale_latched_.size() != active_idx_.size()) {
    axis_stale_latched_.assign(active_idx_.size(), false);
  }

  const auto& motors = openarm_->get_arm().get_motors();
  bool any_stale = false;
  state_stale_any_ = false;   // 每周期重新判定
  for (size_t k = 0; k < active_idx_.size(); ++k) {
    const size_t j = active_idx_[k];
    const bool has = (k < motors.size());
    const bool stale =
        !has || openarm_->get_arm()
                    .get_link_stats(static_cast<int>(k))
                    .is_stale(std::chrono::milliseconds(stale_warn_ms_));

    if (stale) {
      state_stale_any_ = true;
      fault_latched_ = true;   // 锁存，恢复后不自动重开前馈
      any_stale = true;
      if (!axis_stale_latched_[k]) {
        axis_stale_latched_[k] = true;
        RCLCPP_ERROR(logger(),
                     "%s 反馈过期（>%ld ms 没有新的状态帧）。"
                     "该轴的 pos/vel/tau 状态不再可信。",
                     joint_names_[j].c_str(), (long)stale_warn_ms_);
      }
      continue;  // 不更新该轴状态，保留旧值仅供观察，但整体会返回 ERROR
    }
    axis_stale_latched_[k] = false;

    // 电机坐标系 → 关节坐标系（C-02）
    const double d = direction_[j];
    pos_states_[j] = d * motors[k].get_position();
    vel_states_[j] = d * motors[k].get_velocity();
    tau_states_[j] = d * motors[k].get_torque();

    const int err = motors[k].get_error_code();
    if (err >= 0x8) {  // 0x0 DISABLED / 0x1 ENABLED 之外都是故障
      RCLCPP_ERROR_THROTTLE(logger(), throttle_clock(), 1000,
                            "%s 报错 0x%X（0x8+ 为故障），请求去激活",
                            joint_names_[j].c_str(), err);
      return return_type::ERROR;
    }
  }

  // ── 夹爪状态（独立于 6 轴：它不参与重力/阻抗，也不受 stale 锁存影响
  //    之外的处理 —— 但反馈过期时同样要报，否则会拿着旧位置当新位置发命令）
  if (gripper_enabled_) {
    auto* gm = openarm_->get_gripper().get_motor();
    if (gm != nullptr) {
      gripper_pos_state_ = gripper_direction_ * gm->get_position();
      gripper_vel_state_ = gripper_direction_ * gm->get_velocity();
      gripper_tau_state_ = gripper_direction_ * gm->get_torque();
      gripper_ready_ = true;
      const int gerr = gm->get_error_code();
      if (gerr >= 0x8) {
        RCLCPP_ERROR_THROTTLE(logger(), throttle_clock(), 1000,
                              "夹爪报错 0x%X（0x8+ 为故障）", gerr);
      }
    } else {
      gripper_ready_ = false;
    }
  }

  if (any_stale) {
    // 交给 ros2_control 的错误链：控制器 INACTIVE → 硬件 ERROR → on_error，
    // on_deactivate 里会把电机失能（不会带着假状态继续跑）。
    return return_type::ERROR;
  }
  return return_type::OK;
}

// ──────────────────────────────────────────────────────────── write
return_type HwArmHW::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  if (!openarm_) return return_type::ERROR;
  // 电机没就绪（读不到反馈 → 没使能）时，一个 MIT 帧都不发
  if (!motors_ready_) return return_type::OK;

  // 服务/参数回调登记的请求在这里生效（try_lock，不阻塞实时线程）
  apply_pending_requests();

  // 只给实际存在的电机发指令（顺序必须与 init_arm_motors 的注册顺序一致）
  std::vector<openarm::damiao_motor::MITParam> params;
  params.reserve(active_idx_.size());
  // ── 重力补偿（C-04）：tau_ff = scale * g(q_actual)
  //
  // 用**实测关节角**而不是命令角：命令角在轨迹跟踪时超前，
  // 用实测角算出来的重力矩才是此刻真正需要的补偿量。
  // ⚠️ 不再要求 gravity_comp_ —— 只要模型加载了就计算，供 gravity_torque 状态接口用
  const bool compute_gravity = model_ && ws_;
  // apply_gravity：是否把 tau_ff 真的**加到输出**上
  // compute_gravity：是否**计算** g(q)
  // 2026-11-28：把"算"和"用"分开 —— 上层阻抗控制器要读 gravity_torque，
  //   所以即使 gravity_compensation:=false 也要算，只是不加到输出。
  const bool apply_gravity = compute_gravity && !gravity_dry_run_ && gravity_comp_;
  // ── 过渡状态机（2026-11-26 审阅后重做）
  //
  // 旧做法：从 ramp_t0_ 起算 t，tau_scale = t/T。服务每次切换都重置
  // ramp_t0_，于是：
  //   · 已稳定位置保持（tau=1）→ 请求零重力：前馈 1→0 再爬回 1
  //     ⇒ 切换瞬间把已建立的承重力矩扔掉，机械臂先沉一下
  //   · ramp_time=0 时整个分支被跳过，kp_scale 保持 1
  //     ⇒ 名义"零重力"实际 kp 仍是满的
  //
  // 现在：持久状态 + 速率逼近
  //   · tau_scale_ 一旦建立就保持 1，切模式不会清零
  //   · kp 只在 tau_scale_ 到 1 之后才开始下降（两阶段）
  //   · ramp_time<=0 直接跳到目标
  {
    const double dt = period.seconds() > 0.0 ? period.seconds() : 0.008;
    // soft：零重力 或 关节阻抗 —— 两者都是"先建立前馈，再把 kp 降到软值"
    const bool zg = (zero_gravity_ || zero_gravity_srv_mode_ || impedance_srv_mode_);
    const double tau_target = compute_gravity ? 1.0 : 0.0;
    const double kp_target = (zg && tau_scale_ >= 1.0 - 1e-9) ? 0.0 : 1.0;
    if (gravity_ramp_time_ > 0.0) {
      const double rate = dt / gravity_ramp_time_;
      tau_scale_ += std::clamp(tau_target - tau_scale_, -rate, rate);
      if (tau_scale_ >= 1.0 - 1e-9) {
        kp_scale_ += std::clamp(kp_target - kp_scale_, -rate, rate);
      }
    } else {
      tau_scale_ = tau_target;
      kp_scale_ = zg ? 0.0 : 1.0;
    }
    tau_scale_ = std::clamp(tau_scale_, 0.0, 1.0);
    kp_scale_ = std::clamp(kp_scale_, 0.0, 1.0);

    // 阻抗增益的运行时变化按速率逼近（改参数不产生力矩阶跃）
    for (size_t i = 0; i < ARM_DOF; ++i) {
      imp_kp_now_[i] += std::clamp(imp_kp_target_[i] - imp_kp_now_[i],
                                   -imp_kp_slew_ * dt, imp_kp_slew_ * dt);
      imp_kd_now_[i] += std::clamp(imp_kd_target_[i] - imp_kd_now_[i],
                                   -imp_kd_slew_ * dt, imp_kd_slew_ * dt);
    }
  }
  const double tau_scale = tau_scale_;
  const double kp_scale = kp_scale_;
  // 过渡系数（两段式：前馈先建立，再撤 kp）。在 compute_gravity 块外声明，后面 kp 计算要用
  // 过渡系数由持久状态 tau_scale_/kp_scale_ 推进，见下方
  const bool ff_ok = apply_gravity && !state_stale_any_ && !fault_latched_;
  double j3_extra = 0.0;
  double j3_sliding = 0.0;
  if (j3_breakaway_enabled_ && ff_ok && !zero_gravity_ && !zero_gravity_srv_mode_ &&
      !impedance_srv_mode_ && !torque_mode_ && tau_scale >= 1.0 && kp_scale >= 1.0 &&
      std::binary_search(active_idx_.begin(), active_idx_.end(), 2)) {
    j3_extra = j3_breakaway_.update(pos_commands_[2], pos_states_[2],
                                    vel_commands_[2], period.seconds());
  } else {
    j3_breakaway_.reset();
  }
  if (compute_gravity) {
    // ⚠️ 必须按 model_->nq() 建，不能写死 ARM_DOF：
    //    夹爪接入后 nq=7，用 6 维 q 调 computeGravityFromParams 会维度不符，
    //    并被静默判成"参数不匹配 -> 返回全 0"。
    //    第 7 维（gripper_joint）保持 0：它是无质量连杆，取什么值都不影响前 6 轴。
    Eigen::VectorXd q = Eigen::VectorXd::Zero(model_->nq());
    for (size_t i = 0; i < ARM_DOF; ++i) q[static_cast<Eigen::Index>(i)] = pos_states_[i];
    Eigen::VectorXd g(model_->nv());
      // ── 用辨识参数（有的话）：g = Y(q)·θ̂ + offset
      if (gparams_.valid && gparams_.theta.size() == model_->nv() * 10) {
        const Eigen::VectorXd off =
            gparams_.offsets.size() == model_->nv() ? gparams_.offsets
                                                   : Eigen::VectorXd::Zero(model_->nv());
        hw_arm_algorithms::computeGravityFromParamsAndOffset(
            *model_, *ws_, q, gparams_.theta, off, g);
      } else {
        hw_arm_algorithms::computeGravity(*model_, *ws_, q, g);
      }

      // ── 平滑的库仑摩擦补偿：f_c · tanh(dq/eps)，eps = 0.05 rad/s
      if (gparams_.valid && gparams_.friction.size() == model_->nv()) {
        for (size_t i = 0; i < ARM_DOF; ++i) {
          const double dq = vel_states_[i];
          g[static_cast<Eigen::Index>(i)] +=
              gparams_.friction[static_cast<Eigen::Index>(i)] * std::tanh(dq / 0.05);
        }
      }

      // ── 重力前馈斜坡（2026-11-26 修 G02）
      //
      //  原来的 ramp_t0_ 从来没被赋值（一直是 0），而 steady_now() 返回
      //  time_since_epoch 秒（~1.79e9），所以 (1.79e9-0)/T 永远 >> 1，
      //  clamp 后恒为 1 —— **日志写着"斜坡 5.0 s"，实际一使能就满额**。
      //
      //  两段式过渡（kp 在时先把前馈建立起来，再撤 kp）：
      //    阶段 1  t ∈ [0, T)     tau_scale 0→1，kp 保持满
      //    阶段 2  t ∈ [T, 2T)    tau_scale = 1，kp 满→0（仅零重力模式）
      //  ⚠️ 绝不可以在 kp=0 时让前馈从 0 慢慢升 —— 那是欠补偿，机械臂会先掉下来。
      const bool zg_now_early = (zero_gravity_ || zero_gravity_srv_mode_);
      const double gscale = gravity_scale_ * tau_scale;
      for (size_t i = 0; i < ARM_DOF; ++i) {
        // 关节坐标系内的总前馈：重力 + 恒定偏置修正（trim 也乘过渡系数）
        // 力矩限幅：参数算错时不许把电机打满
        // 摩擦前馈用**命令速度**：粘住时实测速度=0，用它就补不上了
        // 摩擦前馈：用命令速度（JTC 的样条速度，平滑、无噪声）
        const double fr = tau_scale * friction_ff_[i] *
                          std::tanh(vel_commands_[i] / friction_eps_);
        if (i == 2) j3_sliding = fr;
        const double ff = gscale * g[static_cast<Eigen::Index>(i)] +
                          tau_scale * gravity_trim_[i] + fr + (i == 2 ? j3_extra : 0.0);
        gravity_tau_[i] = std::clamp(ff, -tau_limit_[i], tau_limit_[i]);
        gravity_g_diag_[i] = g[static_cast<Eigen::Index>(i)];
      }

    if (gravity_dry_run_) {
      RCLCPP_INFO_THROTTLE(logger(), throttle_clock(), 1000,
                           "[重力dry-run] g(q)=[%.3f %.3f %.3f %.3f %.3f %.3f] "
                           "scale=%.2f → tau_ff=[%.3f %.3f %.3f %.3f %.3f %.3f]",
                           g[0], g[1], g[2], g[3], g[4], g[5], gravity_scale_,
                           gravity_tau_[0], gravity_tau_[1], gravity_tau_[2],
                           gravity_tau_[3], gravity_tau_[4], gravity_tau_[5]);
    }
  }

  for (size_t j : active_idx_) {
    // 关节坐标系 → 电机坐标系（C-02）
    // kp/kd 不乘 direction（增益是正定的）；位置/速度/力矩都要乘。
    const double d = direction_[j];
    // ⚠️ 状态不可信时**必须切断重力前馈**（2026-11-26 事故）
    //    g(q) 用的是冻结的 q，而机械臂可能已经在动 —— 前馈越算越错，
    //    形成正反馈把手臂甩出去（现场"往上飘拉不住"，只能断电）。
    //    宁可按"掉下来"处理，也不要按"甩出去"处理。
    const bool imp_now = impedance_srv_mode_;
    const bool zg_now_diag = (zero_gravity_ || zero_gravity_srv_mode_ || imp_now);
    // 软模式的目标增益：阻抗用 impedance.kp/kd，零重力用 kp_floor/kd_each
    const double soft_kp = soft_gains_imp_ ? imp_kp_now_[j] : zero_gravity_kp_floor_[j];
    const double soft_kd = soft_gains_imp_ ? imp_kd_now_[j] : zero_gravity_kd_v_[j];
    if (!ff_ok && apply_gravity) {
      RCLCPP_WARN_THROTTLE(logger(), throttle_clock(), 1000,
                           "状态不可信，已切断重力前馈（宁掉不甩）");
    }
    const double tau_cmd = tau_commands_[j] + (ff_ok ? gravity_tau_[j] : 0.0);

    // ── 零重力下的逐轴诊断（2026-11-27 加）
    //   现场现象：joint2 往上顶、joint4/5/6 像没补偿往下掉。
    //   要判断到底是"没发出去"还是"发了但不够"，必须看到实际下发的值。
    // 先算本轴的 kp/kd，诊断日志要用（原来诊断排在 kp_use 定义之前，编译不过）
    const double kp_use_pre = kp_scale * kp_[j] + (1.0 - kp_scale) * soft_kp;
    const double kd_use_pre = zg_now_diag
        ? (soft_kd * (1.0 - kp_scale) + kd_[j] * kp_scale)
        : kd_[j];
    (void)kd_use_pre;
    if (zg_now_diag && !imp_now && j == 0) {
      RCLCPP_INFO_THROTTLE(logger(), throttle_clock(), 1000,
          "[零重力诊断] ff_ok=%d tau_scale=%.2f kp_scale=%.2f kp_now=%.1f kp_floor=%.1f kd=%.2f | "
          "g=[%.3f %.3f %.3f %.3f %.3f %.3f] "
          "trim=[%.2f %.2f %.2f %.2f %.2f %.2f] "
          "tau_ff=[%.3f %.3f %.3f %.3f %.3f %.3f]",
          ff_ok ? 1 : 0, tau_scale_, kp_scale_,
          kp_use_pre, zero_gravity_kp_floor_[j], zero_gravity_kd_v_[j],
          gravity_g_diag_[0], gravity_g_diag_[1], gravity_g_diag_[2],
          gravity_g_diag_[3], gravity_g_diag_[4], gravity_g_diag_[5],
          gravity_trim_[0], gravity_trim_[1], gravity_trim_[2],
          gravity_trim_[3], gravity_trim_[4], gravity_trim_[5],
          gravity_tau_[0], gravity_tau_[1], gravity_tau_[2],
          gravity_tau_[3], gravity_tau_[4], gravity_tau_[5]);
    }
    // 零重力模式：kp 恒 0（位置命令失效），只留速度阻尼 + 重力前馈
    // G04：统一用实际模式（含服务进入的），速度守护也用这个
    const bool zg_now = (zero_gravity_ || zero_gravity_srv_mode_ || imp_now);
    // G02：kp 按 kp_scale 过渡（阶段 2 才降到 0），不是瞬间归零
    // kp_use：过渡期从满 kp 线性降到 kp_floor（而不是 0）
    //   kp_floor = 0 时行为与旧版完全一致（完全失重）
    // torque_mode：kp/kd 全 0，只把 tau_commands_ 送下去（纯力矩控制）
    //   上层阻抗控制器用这个模式才能真正"柔顺"
    const double kp_use = torque_mode_
        ? 0.0
        : (kp_scale * kp_[j] + (1.0 - kp_scale) * soft_kp);
    // torque_mode：kp 必须为 0（否则位置环跟阻抗控制器对着干），
    // 但 **kd 绝对不能为 0**（2026-11-28 现场事故）：
    //   joint4/6 的惯量只有 9e-4 / 3e-4 kg·m²，
    //   4e-2 N·m 的模型误差就能给出 45 / 132 rad/s² 的角加速度，
    //   0.36 s 内跑到 3.6 / 4.2 rad/s —— 实测就是这样触发的 InvalidSample。
    //   所以 torque_mode 下复用零重力的逐轴 kd（zero_gravity_kd_each），
    //   它本来就是按"惯量相差三个数量级"标定出来的。
    double kd_use = torque_mode_
                        ? zero_gravity_kd_v_[j]
                        : (zg_now ? (soft_kd * (1.0 - kp_scale) + kd_[j] * kp_scale)
                                  : kd_[j]);
    // ── 零重力速度守护（2026-11-28 重做：滞回 + 速率限制）
    //
    // 旧实现的问题：|v| > limit 时 kd 一帧从 3.0 跳到 5.0。v 在阈值附近来回
    // 穿越时 kd 每 8 ms 硬切一次，对 joint6（M=3e-4）相当于 2e4 rad/s^2 的
    // 力矩阶跃 —— 现场就是"掰 j6 时电机剧烈抖动"。
    //
    // 现在：
    //   · 进入阈值 vel_limit，退出阈值 vel_limit * 0.6   → 滞回，不会在边界抖
    //   · kd 每周期最多变 guard_kd_slew_（默认 0.06 @125Hz ≈ 7.5/s）
    //   · 守护 kd 上限受 tau_limit*0.8 约束：kd*v 不许超过额定力矩的 80%
    //     （否则小惯量关节会瞬间饱和，那才是抖振的真正来源）
    const bool guard_over = std::abs(vel_states_[j]) > zero_gravity_vel_limit_;
    const bool guard_under = std::abs(vel_states_[j]) < zero_gravity_vel_limit_ * 0.6;
    if (zg_now) {
      if (!vel_guard_active_[j] && guard_over) {
        vel_guard_active_[j] = true;
        RCLCPP_WARN(logger(),
                    "零重力: joint%zu 速度 %.2f rad/s 超限 %.2f —— 平滑加大 kd 刹车",
                    j + 1, vel_states_[j], zero_gravity_vel_limit_);
      } else if (vel_guard_active_[j] && guard_under) {
        vel_guard_active_[j] = false;
        RCLCPP_INFO(logger(), "零重力: joint%zu 速度已回落 %.2f rad/s —— 守护解除",
                    j + 1, vel_states_[j]);
      }
      // 守护目标 kd：按 |v| 超限倍数线性抬升，但受力矩预算封顶
      double guard_target = 0.0;
      if (vel_guard_active_[j]) {
        const double v = std::abs(vel_states_[j]);
        // 上限：kd*v <= 0.8*tau_limit  =>  kd <= 0.8*tau_limit/v
        const double kd_cap = v > 1e-6 ? 0.8 * tau_limit_[j] / v : 5.0;
        guard_target = std::clamp(std::min(5.0, kd_cap), 0.0, 5.0);
      }
      // 速率限制逼近（这也是唯一改变 kd 的地方 —— 不存在阶跃）
      const double slew = guard_kd_slew_;
      guard_kd_state_[j] += std::clamp(guard_target - guard_kd_state_[j], -slew, slew);
      if (guard_kd_state_[j] > 0.0) {
        kd_use = std::max(kd_use, guard_kd_state_[j]);
      }
    } else {
      vel_guard_active_[j] = false;
      guard_kd_state_[j] = 0.0;
    }
    // 阻抗：弹簧目标钳在 q ± max_dev —— 推得再远，弹簧力矩也不超过 kp·max_dev；
    //       保持点（pos_commands_）本身不改，松手回到原处
    double q_des = pos_commands_[j];
    //       前馈被切断（故障/过期）时不钳：此时只剩弹簧托着，力矩不能封顶
    if (imp_now && ff_ok) {
      q_des = std::clamp(q_des, pos_states_[j] - imp_max_dev_, pos_states_[j] + imp_max_dev_);
    }
    if (j == 2 && friction_debug_) {
      RCLCPP_INFO_THROTTLE(logger(), throttle_clock(), 100,
          "[摩擦诊断] J3 q_ref=%.5f q=%.5f vel_cmd=%+.4f slide=%+.3f extra=%+.3f "
          "ff_ok=%d tau_cmd_joint=%+.3f", q_des, pos_states_[j], vel_commands_[j],
          j3_sliding, j3_extra, static_cast<int>(ff_ok), tau_cmd);
    }
    params.push_back({kp_use, kd_use,
                      d * q_des,
                      d * vel_commands_[j],
                      d * tau_cmd});
  }
  if (impedance_srv_mode_) {
    // 偏差 = 保持点 − 实测；静止没人碰时它就是该位形下的模型残差 ≈ τ_err/kp
    double dev[ARM_DOF], spring[ARM_DOF];
    for (size_t i = 0; i < ARM_DOF; ++i) {
      const double e = pos_commands_[i] - pos_states_[i];
      dev[i] = e * 57.29577951308232;
      spring[i] = imp_kp_now_[i] * std::clamp(e, -imp_max_dev_, imp_max_dev_);
    }
    RCLCPP_INFO_THROTTLE(logger(), throttle_clock(), 1000,
        "[阻抗] kp_scale=%.2f ff=%d | 偏差deg=[%.1f %.1f %.1f %.1f %.1f %.1f] "
        "弹簧Nm=[%.2f %.2f %.2f %.2f %.2f %.2f] kp=[%.1f %.1f %.1f %.1f %.1f %.1f]",
        kp_scale_, (apply_gravity && !state_stale_any_ && !fault_latched_) ? 1 : 0,
        dev[0], dev[1], dev[2], dev[3], dev[4], dev[5],
        spring[0], spring[1], spring[2], spring[3], spring[4], spring[5],
        imp_kp_now_[0], imp_kp_now_[1], imp_kp_now_[2], imp_kp_now_[3], imp_kp_now_[4],
        imp_kp_now_[5]);
  }

  openarm_->get_arm().mit_control_all(params);
  openarm_->recv_all(100);

  // 写失败（ENETDOWN / ENOBUFS / 其它 errno）说明链路出问题了
  if (!openarm_->is_bus_healthy()) {
    if (hard_bus_fault(openarm_->get_bus_status())) {
      RCLCPP_ERROR_THROTTLE(logger(), throttle_clock(), 2000, "CAN 写失败且总线硬故障，请求去激活");
      log_bus_status(openarm_->get_bus_status(), "write");
      return return_type::ERROR;
    }
    RCLCPP_WARN_THROTTLE(logger(), throttle_clock(), 5000, "CAN 写异常（非致命）");
    log_bus_status(openarm_->get_bus_status(), "write(warn)");
  }
  return return_type::OK;
}

// ───────────────────────────────────────────── 软模式进入条件（持有 req_mtx_）
bool HwArmHW::check_soft_mode_entry(std::string& why) {
  if (!gravity_comp_) { why = "拒绝：重力补偿未开启（gravity_compensation:=true）"; return false; }
  if (gravity_dry_run_) { why = "拒绝：处于 dry-run（gravity_dry_run:=false）"; return false; }
  if (!gparams_.valid) { why = "拒绝：重力参数未加载（gravity_params_path）"; return false; }
  if (!motors_ready_) { why = "拒绝：电机未就绪"; return false; }
  if (torque_mode_) { why = "拒绝：torque_mode 下 kp 恒为 0，不能用关节阻抗/零重力"; return false; }
  if (!q_snapshot_valid_) { why = "拒绝：还没有有效的关节状态"; return false; }
  // ※ 2026-11-28 事故后加：位形检查
  //   q2/q3 接近 0 时机械臂坐在机械限位/结构上，模型高估 +2.0 / +5.7 N·m。
  //   零重力下会猛抬；阻抗下多出的力超过弹簧上限 kp·max_dev 时同样会飘走。
  if (!zero_gravity_allow_low_pose_) {
    const double q2_deg = std::abs(q_snapshot_[1]) * 57.29577951308232;
    const double q3_deg = std::abs(q_snapshot_[2]) * 57.29577951308232;
    if (q2_deg < 10.0 || q3_deg < 15.0) {
      char buf[256];
      std::snprintf(buf, sizeof(buf),
                    "拒绝：位形太靠近零位（q2=%.1f deg, q3=%.1f deg；要求 |q2|>=10 且 |q3|>=15）。"
                    "零位附近模型大幅高估负载，请先 goto_pose 到自由位形。",
                    q2_deg, q3_deg);
      why = buf;
      return false;
    }
  }
  return true;
}

// ───────────────────────────────────────── 应用非实时线程登记的请求（实时线程）
void HwArmHW::apply_pending_requests() {
  std::unique_lock<std::mutex> lk(req_mtx_, std::try_to_lock);
  if (!lk.owns_lock()) return;   // 回调正持锁：本周期跳过，下周期再取

  for (size_t i = 0; i < ARM_DOF; ++i) q_snapshot_[i] = pos_states_[i];
  q_snapshot_valid_ = !state_stale_any_;

  if (pending_gains_) {
    imp_kp_target_ = pending_kp_;
    imp_kd_target_ = pending_kd_;
    imp_max_dev_ = pending_max_dev_;
    pending_gains_ = false;
    RCLCPP_WARN(logger(),
                "阻抗参数更新：kp=[%.1f %.1f %.1f %.1f %.1f %.1f] "
                "kd=[%.2f %.2f %.2f %.2f %.2f %.2f] max_dev=%.2f rad（按速率逼近）",
                imp_kp_target_[0], imp_kp_target_[1], imp_kp_target_[2], imp_kp_target_[3],
                imp_kp_target_[4], imp_kp_target_[5], imp_kd_target_[0], imp_kd_target_[1],
                imp_kd_target_[2], imp_kd_target_[3], imp_kd_target_[4], imp_kd_target_[5],
                imp_max_dev_);
  }

  const ModeReq m = pending_mode_;
  pending_mode_ = ModeReq::None;
  lk.unlock();
  if (m == ModeReq::None) return;

  // 保持点 / 位置命令对齐到当前位形：进入阻抗不弹、退出到位置控制不弹
  for (size_t j = 0; j < ARM_DOF; ++j) {
    pos_commands_[j] = pos_states_[j];
    vel_commands_[j] = 0.0;
  }
  fault_latched_ = false;   // 人工显式操作 = 确认已排除故障
  zero_gravity_srv_mode_ = (m == ModeReq::ZeroGravity);
  impedance_srv_mode_ = (m == ModeReq::Impedance);
  if (m != ModeReq::Position) soft_gains_imp_ = (m == ModeReq::Impedance);
  ramp_t0_ = steady_now();
  const char* name = m == ModeReq::Impedance     ? "关节阻抗"
                     : m == ModeReq::ZeroGravity ? "零重力"
                                                 : "位置控制";
  RCLCPP_WARN(logger(), "★ 切换到 %s（kp 过渡 %.1f s，保持点 = 当前位形）", name,
              gravity_ramp_time_);
}

// ─────────────────────────────────────────────────────── 回零（带插值）
void HwArmHW::return_to_zero() {
  RCLCPP_INFO(logger(), "回零中…");
  openarm_->refresh_all();
  openarm_->recv_all();

  const auto& motors = openarm_->get_arm().get_motors();
  std::vector<double> start(active_idx_.size(), 0.0);
  for (size_t k = 0; k < active_idx_.size() && k < motors.size(); ++k) {
    start[k] = motors[k].get_position();
  }

  constexpr int kSteps = 100;
  for (int s = 1; s <= kSteps; ++s) {
    const double a = static_cast<double>(s) / kSteps;
    std::vector<openarm::damiao_motor::MITParam> params;
    params.reserve(active_idx_.size());
    for (size_t k = 0; k < active_idx_.size(); ++k) {
      const size_t j = active_idx_[k];
      params.push_back({kp_[j], kd_[j], start[k] * (1.0 - a), 0.0, 0.0});
    }
    openarm_->get_arm().mit_control_all(params);

    // ── 夹爪：独立发一帧 MIT
    //
    // 为什么单独发而不是并进 params：
    //   mit_control_all 只作用于 arm_ 这一个 DMDeviceCollection，
    //   夹爪是另一个 collection，有它自己的 mit_control_all。
    //
    // 软限位：命令先钳到 [gripper_min_, gripper_max_]。
    //   未标定时区间是 ±1e9，等于不钳 —— 所以标定前务必小心，别让它撞到底。
    //   标定后区间是标定得到的真实可用范围，撞不到机械限位。
    if (gripper_enabled_) {
      auto* gm = openarm_->get_gripper().get_motor();
      if (gm != nullptr) {
        // ① 软限位
        const double q_cmd =
            std::clamp(gripper_pos_command_, gripper_min_, gripper_max_);
        // ② 力矩限幅（tau_command 是上层给的额外前馈，夹爪一般不填）
        const double tau_ff =
            std::clamp(gripper_tau_command_, -gripper_tau_limit_, gripper_tau_limit_);
        // ③ 速度守护：超速就把 kp 让给 kd（同 6 轴做法，防止甩飞）
        const double gv = std::abs(gripper_vel_state_);
        double gkp = gripper_kp_;
        double gkd = gripper_kd_;
        if (gripper_speed_limit_ > 0.0 && gv > gripper_speed_limit_) {
          gkp = 0.0;
          // 力矩预算封顶：kd·|v| 不超过 tau_limit 的 80%
          const double kd_cap = 0.8 * gripper_tau_limit_ / std::max(gv, 1e-6);
          gkd = std::min(std::max(gripper_kd_, kd_cap), kKdMax);
        }
        openarm_->get_gripper().mit_control_all(
            {{gkp, gkd,
              gripper_direction_ * q_cmd,
              0.0,
              gripper_direction_ * tau_ff}});
      }
    }
    openarm_->recv_all(5);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  for (size_t i = 0; i < ARM_DOF; ++i) {
    pos_commands_[i] = 0.0;
    vel_commands_[i] = 0.0;
    tau_commands_[i] = 0.0;
  }
}

}  // namespace hw_arm_hardware

PLUGINLIB_EXPORT_CLASS(hw_arm_hardware::HwArmHW, hardware_interface::SystemInterface)
