// Copyright 2026 hw_arm
// Licensed under the Apache License, Version 2.0

// ════════════════════════════════════════════════════════════════════════════
// ✅ ACTIVE —— 本文件属于当前活跃范围，可以改
// ════════════════════════════════════════════════════════════════════════════
//
// 所属模块：① 位置控制规划（基础设施）
// 改动约束：数据加载/保存工具。
//
// 完整范围见 ACTIVE_SCOPE.md。
// ════════════════════════════════════════════════════════════════════════════


#include "hw_arm_algorithms/data.hpp"

namespace hw_arm_algorithms {

RobotWorkspace::RobotWorkspace(const RobotModel& model)
    : data_(model.pin()),
      q_(Eigen::VectorXd::Zero(model.nq())),
      dq_(Eigen::VectorXd::Zero(model.nv())),
      ddq_(Eigen::VectorXd::Zero(model.nv())),
      tau_(Eigen::VectorXd::Zero(model.nv())),
      g_(Eigen::VectorXd::Zero(model.nv())) {}

void RobotWorkspace::clear() {
  q_.setZero();
  dq_.setZero();
  ddq_.setZero();
  tau_.setZero();
  g_.setZero();
}

}  // namespace hw_arm_algorithms
