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

#include "mjpc/tasks/simple_car/simple_car.h"

#include <cmath>
#include <cstdio>
#include <string>

#include <absl/random/random.h>
#include <mujoco/mujoco.h>
#include "mjpc/task.h"
#include "mjpc/utilities.h"

namespace mjpc {

std::string SimpleCar::ModelFilePath() const {
  return GetModelPath("simple_car/task.xml");
}

std::string SimpleCar::TaskName() const { return "SimpleCar"; }

// 车辆状态监控用全局变量（用于仪表盘显示）
float current_vehicle_speed = 0.0f;  

// 计算任务残差：车辆位置与目标位置的偏差，以及控制输入的代价
void SimpleCar::ResidualFunction::ComputeResidual(const mjModel* physics_model, 
                                                 const mjData* simulation_data,
                                                 double* residual_vector) const {
  // ---------- 位置误差 (x, y坐标) ----------
  // 目标位置来自运动捕捉体，计算当前车辆位置与目标的偏差
  residual_vector[0] = simulation_data->qpos[0] - simulation_data->mocap_pos[0];  // x轴方向位置偏差
  residual_vector[1] = simulation_data->qpos[1] - simulation_data->mocap_pos[1];  // y轴方向位置偏差

  // ---------- 控制代价 ----------
  residual_vector[2] = simulation_data->ctrl[0];  // 前进/后退控制输入代价
  residual_vector[3] = simulation_data->ctrl[1];  // 转向控制输入代价
}

// 绘制圆形仪表盘外框
void SimpleCar::RenderCircularBorder(float circle_radius, int segment_count) {
  // 已移除的具体实现，保留函数接口
}

// 绘制仪表盘刻度线
void SimpleCar::RenderScaleTicks(float scale_radius, int tick_quantity) {
  // 已移除的具体实现，保留函数接口
}

// 绘制速度指针
void SimpleCar::RenderSpeedPointer(float needle_angle) {
  // 已移除的具体实现，保留函数接口
}

// 绘制数字刻度
void SimpleCar::RenderScaleNumbers(float number_radius, int numeric_value, float angular_position) {
  // 已移除的具体实现，保留函数接口
}

// 绘制完整的仪表盘界面
void SimpleCar::RenderInstrumentPanel(float* panel_position, float speed_percentage) {
  // 已移除的具体实现，保留函数接口
}

// 状态转移逻辑：当车辆接近目标时，随机重置目标位置
void SimpleCar::TransitionProcedure(mjModel* physics_model, mjData* simulation_data) {
  // 获取车辆当前位置坐标
  double vehicle_position[2] = {simulation_data->qpos[0], simulation_data->qpos[1]};
  
  // 获取目标点位置（来自运动捕捉体）
  double target_position[2] = {simulation_data->mocap_pos[0], simulation_data->mocap_pos[1]};
  
  // 计算车辆到目标点的向量
  double position_difference[2];
  mju_sub(position_difference, target_position, vehicle_position, 2);
  
  // 如果距离小于阈值，将目标点重置到随机位置
  if (mju_norm(position_difference, 2) < 0.2) {
    absl::BitGen random_generator;
    simulation_data->mocap_pos[0] = absl::Uniform<double>(random_generator, -2.0, 2.0);
    simulation_data->mocap_pos[1] = absl::Uniform<double>(random_generator, -2.0, 2.0);
    simulation_data->mocap_pos[2] = 0.01;  // z坐标保持在地面附近
  }
}

// 场景渲染回调：在仿真场景中添加可视化元素
void SimpleCar::ModifyScene(const mjModel* physics_model, 
                           const mjData* simulation_data,
                           mjvScene* render_scene) const {
  // 车辆状态信息采集与显示
  // ==================== 实时状态监控 ====================
  
  // 燃料消耗统计（累计计算）
  static double fuel_tank_capacity = 100.0;      // 油箱最大容量
  static double cumulative_fuel_consumption = 0.0; // 累计燃油消耗量

  // 1. 车辆位置信息提取
  double vehicle_x_position = simulation_data->qpos[0];
  double vehicle_y_position = simulation_data->qpos[1];

  // 2. 车辆速度信息提取
  double vehicle_x_velocity = simulation_data->qvel[0];
  double vehicle_y_velocity = simulation_data->qvel[1];

  // 3. 车辆加速度信息提取
  double vehicle_x_acceleration = simulation_data->qacc[0];
  double vehicle_y_acceleration = simulation_data->qacc[1];

  // 4. 计算车辆合成速度（用于转速显示）
  double* car_velocity_vector = SensorByName(physics_model, simulation_data, "car_velocity");
  double vehicle_speed_magnitude = car_velocity_vector ? mju_norm3(car_velocity_vector) : 0.0;

  // 5. 转速条可视化（使用30个字符模拟转速表）
  const int RPM_BAR_LENGTH = 30;
  const double MAX_REFERENCE_SPEED = 5.0;    // 参考最大速度值
  double rpm_display_ratio = vehicle_speed_magnitude / MAX_REFERENCE_SPEED;
  
  // 限制比例在[0,1]范围内
  if (rpm_display_ratio > 1.0) rpm_display_ratio = 1.0;
  if (rpm_display_ratio < 0.0) rpm_display_ratio = 0.0;

  int filled_segments = static_cast<int>(rpm_display_ratio * RPM_BAR_LENGTH);

  char rpm_visualization_bar[RPM_BAR_LENGTH + 1];
  for (int segment_index = 0; segment_index < RPM_BAR_LENGTH; segment_index++) {
      rpm_visualization_bar[segment_index] = (segment_index < filled_segments) ? '#' : ' ';
  }
  rpm_visualization_bar[RPM_BAR_LENGTH] = '\0';

  // 6. 燃油消耗计算
  double simulation_time_step = physics_model->opt.timestep;
  double throttle_input = simulation_data->ctrl[0];  // 油门控制输入
  const double FUEL_CONSUMPTION_COEFFICIENT = 0.2;  // 燃油消耗系数

  // 根据油门输入累计燃油消耗
  cumulative_fuel_consumption += FUEL_CONSUMPTION_COEFFICIENT * 
                                 std::abs(throttle_input) * simulation_time_step;

  // 确保燃油消耗不超过油箱容量
  if (cumulative_fuel_consumption > fuel_tank_capacity) {
      cumulative_fuel_consumption = fuel_tank_capacity;
  }
  
  double remaining_fuel = fuel_tank_capacity - cumulative_fuel_consumption;
  double fuel_percentage = (remaining_fuel / fuel_tank_capacity) * 100.0;

  // 确保百分比在有效范围内
  if (fuel_percentage < 0.0) fuel_percentage = 0.0;
  if (fuel_percentage > 100.0) fuel_percentage = 100.0;

  // 7. 控制台状态信息输出
  printf(
          "\r车辆位置(%.2f, %.2f) | "
          "车辆速度(%.2f, %.2f) | "
          "车辆加速度(%.2f, %.2f) | "
          "剩余燃油 %3.0f%% | "
          "发动机转速 [%s]",
          vehicle_x_position, vehicle_y_position,
          vehicle_x_velocity, vehicle_y_velocity,
          vehicle_x_acceleration, vehicle_y_acceleration,
          fuel_percentage,
          rpm_visualization_bar
  );

  fflush(stdout);  // 强制刷新输出缓冲区

  // 仪表盘可视化
  // ==================== 车辆仪表盘渲染 ====================
  
  // 查找汽车车身标识符
  int car_body_identifier = mj_name2id(physics_model, mjOBJ_BODY, "car");
  if (car_body_identifier < 0) return;  // 未找到汽车车身，直接返回
  
  // 从传感器获取车辆速度向量
  double* vehicle_velocity_vector = SensorByName(physics_model, simulation_data, "car_velocity");
  if (!vehicle_velocity_vector) return;  // 未找到速度传感器，直接返回
  
  // 计算速度大小并进行单位转换
  double speed_meters_per_second = mju_norm3(vehicle_velocity_vector);
  double speed_kilometers_per_hour = speed_meters_per_second * 3.6;  // m/s转换为km/h
  
  // 获取汽车中心位置
  double* vehicle_center_position = simulation_data->xpos + 3 * car_body_identifier;
  
  // 设置仪表盘显示位置（位于汽车前方稍高处）
  float instrument_panel_position[3] = {
    static_cast<float>(vehicle_center_position[0]),
    static_cast<float>(vehicle_center_position[1]),
    static_cast<float>(vehicle_center_position[2] + 0.3f)   // 地面以上0.3米
  };
  
  // 仪表盘参数定义
  const float MAX_SPEED_DISPLAY = 10.0f;  // 仪表盘最大显示速度（km/h）
  
  // 计算速度显示比例
  float speed_display_ratio = static_cast<float>(speed_kilometers_per_hour) / MAX_SPEED_DISPLAY;
  if (speed_display_ratio > 1.0f) speed_display_ratio = 1.0f;
  
  // 创建仪表盘旋转矩阵（使仪表盘面向观察者）
  // 首先绕X轴旋转90度（使平面立起），然后绕Z轴旋转-90度（调整方向）
  double x_rotation_angle = 90.0 * 3.14159 / 180.0;
  double cos_x = cos(x_rotation_angle);
  double sin_x = sin(x_rotation_angle);
  double x_rotation_matrix[9] = {
    1, 0,      0,
    0, cos_x, -sin_x,
    0, sin_x,  cos_x
  };
  
  double z_rotation_angle = -90.0 * 3.14159 / 180.0;
  double cos_z = cos(z_rotation_angle);
  double sin_z = sin(z_rotation_angle);
  double z_rotation_matrix[9] = {
    cos_z, -sin_z, 0,
    sin_z,  cos_z, 0,
    0,      0,     1
  };
  
  // 组合旋转矩阵：先绕X轴旋转，再绕Z轴旋转
  double panel_rotation_matrix[9];
  for (int row = 0; row < 3; row++) {
    for (int col = 0; col < 3; col++) {
      panel_rotation_matrix[row*3 + col] = 0;
      for (int k = 0; k < 3; k++) {
        panel_rotation_matrix[row*3 + col] += z_rotation_matrix[row*3 + k] * 
                                               x_rotation_matrix[k*3 + col];
      }
    }
  }
  
  // 1. 渲染仪表盘外边框（透明环形）
  if (render_scene->ngeom < render_scene->maxgeom) {
    mjvGeom* geometry_element = render_scene->geoms + render_scene->ngeom;
    
    geometry_element->type = mjGEOM_CYLINDER;
    geometry_element->size[0] = geometry_element->size[1] = 0.15f;  // 外圆半径
    geometry_element->size[2] = 0.002f;                            // 薄边厚度
    
    geometry_element->pos[0] = instrument_panel_position[0];
    geometry_element->pos[1] = instrument_panel_position[1];
    geometry_element->pos[2] = instrument_panel_position[2];
    
    // 应用仪表盘旋转矩阵
    for (int matrix_index = 0; matrix_index < 9; matrix_index++) {
      geometry_element->mat[matrix_index] = static_cast<float>(panel_rotation_matrix[matrix_index]);
    }
    
    // 设置边框颜色（浅灰色，半透明）
    geometry_element->rgba[0] = 0.7f;
    geometry_element->rgba[1] = 0.7f;
    geometry_element->rgba[2] = 0.7f;
    geometry_element->rgba[3] = 0.8f;
    render_scene->ngeom++;
  }
  
  // 2. 添加刻度线（0, 2, 4, 6, 8, 10共6个主刻度）
  int scale_mark_values[6] = {0, 2, 4, 6, 8, 10};
  
  // 刻度角度定义（考虑仪表盘已旋转）
  float scale_mark_angles[6] = {
    180.0f,   // 0刻度位置（左侧）
    120.0f,   // 2刻度位置（左上方）
    60.0f,    // 4刻度位置（右上方）
    0.0f,     // 6刻度位置（正右方）
    -60.0f,   // 8刻度位置（右下方）
    -120.0f   // 10刻度位置（左下方）
  };
  
  for (int scale_index = 0; scale_index < 6; scale_index++) {
    if (render_scene->ngeom >= render_scene->maxgeom) break;
    
    float mark_angle_radians = scale_mark_angles[scale_index] * 3.14159f / 180.0f;
    
    // 刻度线长度：主刻度稍长，次刻度稍短
    float tick_length = (scale_mark_values[scale_index] == 0 || 
                         scale_mark_values[scale_index] == 6 || 
                         scale_mark_values[scale_index] == 10) ? 0.02f : 0.015f;
    float tick_radius = 0.135f;  // 刻度线起始半径
    
    mjvGeom* geometry_element = render_scene->geoms + render_scene->ngeom;
    geometry_element->type = mjGEOM_BOX;
    geometry_element->size[0] = 0.003f;       // 刻度线宽度
    geometry_element->size[1] = tick_length;  // 刻度线长度
    geometry_element->size[2] = 0.003f;       // 刻度线厚度
    
    // 计算刻度线位置
    float tick_y_position = instrument_panel_position[1] - tick_radius * cos(mark_angle_radians);
    float tick_z_position = instrument_panel_position[2] + tick_radius * sin(mark_angle_radians);
    
    geometry_element->pos[0] = instrument_panel_position[0];
    geometry_element->pos[1] = tick_y_position;
    geometry_element->pos[2] = tick_z_position;
    
    // 应用仪表盘旋转矩阵
    for (int matrix_index = 0; matrix_index < 9; matrix_index++) {
      geometry_element->mat[matrix_index] = static_cast<float>(panel_rotation_matrix[matrix_index]);
    }
    
    // 设置刻度线颜色
    geometry_element->rgba[0] = 0.8f;
    geometry_element->rgba[1] = 0.8f;
    geometry_element->rgba[2] = 0.8f;
    geometry_element->rgba[3] = 1.0f;
    render_scene->ngeom++;
    
    // 添加刻度数字标签
    if (render_scene->ngeom < render_scene->maxgeom) {
      mjvGeom* label_geometry = render_scene->geoms + render_scene->ngeom;
      label_geometry->type = mjGEOM_LABEL;
      label_geometry->size[0] = label_geometry->size[1] = label_geometry->size[2] = 0.05f;
      
      // 标签位置（刻度线外侧）
      float label_radius = 0.18f;
      float label_y_position = instrument_panel_position[1] - label_radius * cos(mark_angle_radians);
      float label_z_position = instrument_panel_position[2] + label_radius * sin(mark_angle_radians);
      
      label_geometry->pos[0] = instrument_panel_position[0];
      label_geometry->pos[1] = label_y_position;
      label_geometry->pos[2] = label_z_position;
      
      // 设置标签颜色
      label_geometry->rgba[0] = 0.8f;
      label_geometry->rgba[1] = 0.8f;
      label_geometry->rgba[2] = 0.8f;
      label_geometry->rgba[3] = 1.0f;
      
      // 创建刻度标签文本
      char scale_label[10];
      std::snprintf(scale_label, sizeof(scale_label), "%d", scale_mark_values[scale_index]);
      std::strncpy(label_geometry->label, scale_label, sizeof(label_geometry->label) - 1);
      label_geometry->label[sizeof(label_geometry->label) - 1] = '\0';
      render_scene->ngeom++;
    }
  }
  
  // 3. 渲染速度指针（红色）
  if (render_scene->ngeom < render_scene->maxgeom) {
    mjvGeom* geometry_element = render_scene->geoms + render_scene->ngeom;
    geometry_element->type = mjGEOM_BOX;
    geometry_element->size[0] = 0.004f;  // 指针宽度
    geometry_element->size[1] = 0.11f;   // 指针长度
    geometry_element->size[2] = 0.003f;  // 指针厚度
    
    // 计算指针角度：0-10km/h对应180度到0度
    float needle_angle = 180.0f - 180.0f * speed_display_ratio;
    float needle_angle_radians = needle_angle * 3.14159f / 180.0f;
    
    // 指针位置（从圆心向外延伸）
    float needle_y_position = instrument_panel_position[1] - 0.055f * cos(needle_angle_radians);
    float needle_z_position = instrument_panel_position[2] + 0.055f * sin(needle_angle_radians);
    
    geometry_element->pos[0] = instrument_panel_position[0];
    geometry_element->pos[1] = needle_y_position;
    geometry_element->pos[2] = needle_z_position;
    
    // 计算指针自身的旋转矩阵
    double pointer_adjustment_angle = needle_angle - 90.0;  // 方向校正
    double pointer_angle_radians = pointer_adjustment_angle * 3.14159 / 180.0;
    double cos_pointer = cos(pointer_angle_radians);
    double sin_pointer = sin(pointer_angle_radians);
    double pointer_rotation_matrix[9] = {
      cos_pointer, -sin_pointer, 0,
      sin_pointer,  cos_pointer, 0,
      0,            0,            1
    };
    
    // 组合旋转：指针自身旋转 + 仪表盘整体旋转
    double combined_rotation_matrix[9];
    for (int row = 0; row < 3; row++) {
      for (int col = 0; col < 3; col++) {
        combined_rotation_matrix[row*3 + col] = 0;
        for (int k = 0; k < 3; k++) {
          combined_rotation_matrix[row*3 + col] += panel_rotation_matrix[row*3 + k] * 
                                                    pointer_rotation_matrix[k*3 + col];
        }
      }
    }
    
    for (int matrix_index = 0; matrix_index < 9; matrix_index++) {
      geometry_element->mat[matrix_index] = static_cast<float>(combined_rotation_matrix[matrix_index]);
    }
    
    // 设置指针颜色为红色
    geometry_element->rgba[0] = 1.0f;  // 红色
    geometry_element->rgba[1] = 0.0f;
    geometry_element->rgba[2] = 0.0f;
    geometry_element->rgba[3] = 1.0f;
    render_scene->ngeom++;
  }
  
  // 4. 添加仪表盘中心固定点（小圆球）
  if (render_scene->ngeom < render_scene->maxgeom) {
    mjvGeom* geometry_element = render_scene->geoms + render_scene->ngeom;
    geometry_element->type = mjGEOM_SPHERE;
    geometry_element->size[0] = geometry_element->size[1] = geometry_element->size[2] = 0.006f;
    geometry_element->pos[0] = instrument_panel_position[0];
    geometry_element->pos[1] = instrument_panel_position[1];
    geometry_element->pos[2] = instrument_panel_position[2];
    
    // 应用仪表盘旋转矩阵
    for (int matrix_index = 0; matrix_index < 9; matrix_index++) {
      geometry_element->mat[matrix_index] = static_cast<float>(panel_rotation_matrix[matrix_index]);
    }
    
    geometry_element->rgba[0] = 0.8f;  // 浅灰色中心点
    geometry_element->rgba[1] = 0.8f;
    geometry_element->rgba[2] = 0.8f;
    geometry_element->rgba[3] = 1.0f;
    render_scene->ngeom++;
  }
  
  // 5. 数字速度显示（仪表盘中央偏上位置）
  if (render_scene->ngeom < render_scene->maxgeom) {
    mjvGeom* geometry_element = render_scene->geoms + render_scene->ngeom;
    geometry_element->type = mjGEOM_LABEL;
    geometry_element->size[0] = geometry_element->size[1] = geometry_element->size[2] = 0.08f;
    geometry_element->pos[0] = instrument_panel_position[0];
    geometry_element->pos[1] = instrument_panel_position[1];
    geometry_element->pos[2] = instrument_panel_position[2] + 0.02f;  // 中央偏上
    
    geometry_element->rgba[0] = 0.9f;  // 浅灰色数字
    geometry_element->rgba[1] = 0.9f;
    geometry_element->rgba[2] = 0.9f;
    geometry_element->rgba[3] = 1.0f;
    
    // 创建速度显示文本
    char speed_display_text[50];
    std::snprintf(speed_display_text, sizeof(speed_display_text), "%.1f", speed_kilometers_per_hour);
    std::strncpy(geometry_element->label, speed_display_text, sizeof(geometry_element->label) - 1);
    geometry_element->label[sizeof(geometry_element->label) - 1] = '\0';
    render_scene->ngeom++;
  }
  
  // 6. 添加单位标签"km/h"（数字速度下方）
  if (render_scene->ngeom < render_scene->maxgeom) {
    mjvGeom* geometry_element = render_scene->geoms + render_scene->ngeom;
    geometry_element->type = mjGEOM_LABEL;
    geometry_element->size[0] = geometry_element->size[1] = geometry_element->size[2] = 0.05f;
    geometry_element->pos[0] = instrument_panel_position[0];
    geometry_element->pos[1] = instrument_panel_position[1];
    geometry_element->pos[2] = instrument_panel_position[2] - 0.06f;  // 数字下方
    
    geometry_element->rgba[0] = 0.8f;  // 浅灰色单位标签
    geometry_element->rgba[1] = 0.8f;
    geometry_element->rgba[2] = 0.8f;
    geometry_element->rgba[3] = 1.0f;
    
    std::strncpy(geometry_element->label, "km/h", sizeof(geometry_element->label) - 1);
    geometry_element->label[sizeof(geometry_element->label) - 1] = '\0';
    render_scene->ngeom++;
  }
}

}  // namespace mjpc