// Copyright 2026 hw_arm
// Licensed under the Apache License, Version 2.0

// ════════════════════════════════════════════════════════════════════════════
// ✅ ACTIVE —— 本文件属于当前活跃范围，可以改
// ════════════════════════════════════════════════════════════════════════════
//
// 所属模块：① 位置控制规划（基础设施）
// 改动约束：★ LoadOptions::lock_joints 把夹爪关节锁在参考位形，让算法层永远是 6 自由度。改这里前先看 hw_arm_description/test/test_gripper_dof.py 的五条不变量。
//
// 完整范围见 ACTIVE_SCOPE.md。
// ════════════════════════════════════════════════════════════════════════════


#include "hw_arm_algorithms/model.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <vector>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace hw_arm_algorithms {

// ─────────────────────────────────────────────────────────────
// 把 opt.lock_joints 里的关节锁在参考位形，返回缩减后的模型
//
// 夹爪电机接入后 URDF 是 7 自由度，但夹爪不属于机械臂本体：
// 它不参与位姿控制，也不参与动力学。锁住之后 nq/nv 回到 6，
// θ̂（60 个）维度自然对上，FK/雅可比/逆解/碰撞全部照旧。
//
// 注意：锁在 **neutral** 位形。夹爪连杆没有 inertial（质量 0），
//       锁在哪个角度对机械臂的动力学都没有影响。
static pinocchio::Model reduceByLocking(const pinocchio::Model& full,
                                        const std::vector<std::string>& names) {
  std::vector<pinocchio::JointIndex> ids;
  for (const auto& n : names) {
    const auto it = std::find(full.names.begin(), full.names.end(), n);
    if (it != full.names.end()) {
      const auto id = static_cast<pinocchio::JointIndex>(
          std::distance(full.names.begin(), it));
      if (id != 0 && full.joints[id].nq() > 0) ids.push_back(id);
    }
  }
  if (ids.empty()) return full;
  return pinocchio::buildReducedModel(full, ids, pinocchio::neutral(full));
}



// ────────────────────────────────────────────────────────── 加载
bool RobotModel::load(const std::string& urdf_path, const LoadOptions& opt) {
  valid_ = false;
  validation_ = ModelValidation{};
  try {
    pinocchio::Model full;
    pinocchio::urdf::buildModel(urdf_path, full);
    model_ = reduceByLocking(full, opt.lock_joints);
  } catch (const std::exception& e) {
    validation_.addError(std::string("buildModel 失败: ") + e.what());
    return false;
  }
  joint_names_.clear();
  for (int i = 1; i < model_.njoints; ++i) joint_names_.push_back(model_.names[i]);

  validation_ = validate(opt);
  valid_ = validation_.ok || !opt.strict;
  return valid_;
}

bool RobotModel::loadFromXML(const std::string& urdf_xml, const LoadOptions& opt) {
  valid_ = false;
  validation_ = ModelValidation{};
  try {
    pinocchio::Model full;
    pinocchio::urdf::buildModelFromXML(urdf_xml, full);
    model_ = reduceByLocking(full, opt.lock_joints);
  } catch (const std::exception& e) {
    validation_.addError(std::string("buildModelFromXML 失败: ") + e.what());
    return false;
  }
  joint_names_.clear();
  for (int i = 1; i < model_.njoints; ++i) joint_names_.push_back(model_.names[i]);

  validation_ = validate(opt);
  valid_ = validation_.ok || !opt.strict;
  return valid_;
}

// ────────────────────────────────────────────────────────── 校验
ModelValidation RobotModel::validate(const LoadOptions& opt) const {
  ModelValidation v;

  // ① 自由度
  if (opt.expected_dof > 0 && model_.nv != opt.expected_dof) {
    std::ostringstream os;
    os << "自由度不符: nv=" << model_.nv << "，期望 " << opt.expected_dof;
    v.addError(os.str());
  }
  if (model_.nq != model_.nv) {
    std::ostringstream os;
    os << "nq(" << model_.nq << ") != nv(" << model_.nv
       << ")，说明存在非转动关节（浮动基座？四元数？）";
    v.addError(os.str());
  }
  if (model_.njoints != model_.nv + 1) {
    std::ostringstream os;
    os << "njoints(" << model_.njoints << ") != nv+1(" << model_.nv + 1
       << ")，存在除 universe 外的复合关节";
    v.addWarning(os.str());
  }

  // ② 关节名与顺序（顺序错了后面全错，所以用 error）
  if (!opt.expected_joint_names.empty()) {
    if (joint_names_.size() != opt.expected_joint_names.size()) {
      std::ostringstream os;
      os << "关节数不符: 实际 " << joint_names_.size() << "，期望 "
         << opt.expected_joint_names.size();
      v.addError(os.str());
    } else {
      for (size_t i = 0; i < joint_names_.size(); ++i) {
        if (joint_names_[i] != opt.expected_joint_names[i]) {
          std::ostringstream os;
          os << "关节顺序不符: 索引 " << i << " 是 '" << joint_names_[i]
             << "'，期望 '" << opt.expected_joint_names[i] << "'";
          v.addError(os.str());
        }
      }
    }
  }

  // ③ 总质量（防止 URDF 被改坏）
  if (opt.expected_total_mass > 0.0) {
    const double m = totalMass();
    if (std::abs(m - opt.expected_total_mass) > opt.mass_tolerance) {
      std::ostringstream os;
      os << "总质量不符: " << m << " kg，期望 " << opt.expected_total_mass
         << " ± " << opt.mass_tolerance;
      v.addError(os.str());
    }
  }

  // ④ 每个连杆的惯性必须物理合理
  for (int i = 1; i < model_.njoints; ++i) {
    const pinocchio::Inertia iner = model_.inertias[static_cast<size_t>(i)];
    if (iner.mass() <= 0.0) {
      std::ostringstream os;
      os << "连杆 " << model_.names[i] << " 质量非正: " << iner.mass();
      v.addError(os.str());
    }
    // 惯性张量正定（对角线为正）
    const pinocchio::Symmetric3 I = iner.inertia();   // 显式类型，避免重载解析歧义
    for (int k = 0; k < 3; ++k) {
      if (I(k, k) <= 0.0) {
        std::ostringstream os;
        os << "连杆 " << model_.names[i] << " 惯性张量对角元 " << k
           << " 非正: " << I(k, k);
        v.addError(os.str());
      }
    }
  }

  // ⑤ 末端帧
  if (!opt.ee_frame.empty() && !hasFrame(opt.ee_frame)) {
    v.addError("找不到末端帧 '" + opt.ee_frame + "'");
  }

  // ⑥ 重力方向提醒
  if (model_.gravity.linear().isZero(1e-9)) {
    v.addWarning("重力为零向量，g(q) 将恒为 0");
  }

  return v;
}

// ────────────────────────────────────────────────────────── 访问器
double RobotModel::totalMass() const {
  return pinocchio::computeTotalMass(model_);
}

int RobotModel::jointIndex(const std::string& name) const {
  for (int i = 1; i < model_.njoints; ++i) {
    if (model_.names[i] == name) return i;
  }
  return -1;
}

int RobotModel::jointQIndex(int joint_index) const {
  if (joint_index < 0 || joint_index >= model_.njoints) return -1;
  return model_.idx_qs[joint_index];
}

int RobotModel::jointVIndex(int joint_index) const {
  if (joint_index < 0 || joint_index >= model_.njoints) return -1;
  return model_.idx_vs[joint_index];
}

bool RobotModel::hasFrame(const std::string& name) const {
  return model_.existFrame(name);
}

pinocchio::FrameIndex RobotModel::frameId(const std::string& name) const {
  if (!model_.existFrame(name)) return model_.frames.size();
  return model_.getFrameId(name);
}

void RobotModel::jointLimits(int joint_index, double& lower, double& upper) const {
  const int iq = jointQIndex(joint_index);
  if (iq < 0 || iq >= model_.lowerPositionLimit.size()) {
    lower = -1e9;
    upper = 1e9;
    return;
  }
  lower = model_.lowerPositionLimit[iq];
  upper = model_.upperPositionLimit[iq];
}

void RobotModel::setGravity(double gz) {
  model_.gravity.linear() = Eigen::Vector3d(0.0, 0.0, gz);
  model_.gravity.angular() = Eigen::Vector3d::Zero();
}

}  // namespace hw_arm_algorithms
