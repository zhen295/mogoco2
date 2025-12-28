// Copyright 2022 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MJPC_TASKS_SIMPLE_CAR_SIMPLE_CAR_H_
#define MJPC_TASKS_SIMPLE_CAR_SIMPLE_CAR_H_

#include <string>
#include <memory>

#include <mujoco/mujoco.h>
#include "mjpc/task.h"

namespace mjpc {

// 简单车辆控制任务
// 任务目标：控制车辆移动到随机生成的目标位置
// 特点：包含可视化仪表盘，显示车辆速度、燃油消耗等信息
class SimpleCar : public Task {
 public:
  // 获取任务名称
  std::string Name() const override;
  
  // 获取模型文件路径
  std::string XmlPath() const override;

  // 残差函数计算类
  class ResidualFunction : public BaseResidualFn {
   public:
    explicit ResidualFunction(const SimpleCar* task) : BaseResidualFn(task) {}
    
    // 计算任务残差
    // 残差定义：
    //   残差0-1: 车辆当前位置与目标位置的差异 (x, y坐标)
    //   残差2: 前进/后退控制输入（最小化控制能量）
    //   残差3: 转向控制输入（最小化转向动作）
    void Residual(const mjModel* physics_model, const mjData* simulation_data,
                  double* residual_vector) const override;
  };

  // 构造函数：启用任务可视化
  SimpleCar() : residual_function_(this) {
    visualize = 1;  // 启用可视化渲染
  }

  // 状态转移函数
  // 功能：当车辆接近当前目标时，随机生成新的目标位置
  void TransitionLocked(mjModel* physics_model, mjData* simulation_data) override;

  // 场景修改函数
  // 功能：在仿真场景中添加自定义可视化元素（仪表盘、状态信息等）
  void ModifyScene(const mjModel* physics_model, const mjData* simulation_data,
                   mjvScene* render_scene) const override;

 protected:
  // 创建残差函数实例
  std::unique_ptr<mjpc::ResidualFn> ResidualLocked() const override {
    return std::make_unique<ResidualFunction>(this);
  }
  
  // 获取内部残差函数指针
  ResidualFunction* InternalResidual() override { return &residual_function_; }

 private:
  // 残差函数实例
  ResidualFunction residual_function_;
  
  // 仪表盘绘制辅助函数（已移除具体实现，保留接口）
  static void DrawCircularBorder(float border_radius, int segment_count);
  static void DrawScaleTicks(float tick_radius, int tick_quantity);
  static void DrawSpeedPointer(float pointer_angle);
  static void DrawScaleNumber(float number_radius, int numeric_value, float angular_position);
  static void RenderInstrumentPanel(float* panel_position, float speed_percentage);
};

}  // namespace mjpc

#endif  // MJPC_TASKS_SIMPLE_CAR_SIMPLE_CAR_H_
