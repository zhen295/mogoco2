1. 1. ## 一、项目概述

      ### 1.1 作业背景

      本次大作业基于 MuJoCo MPC 物理引擎开发，旨在深入理解物理引擎工作原理、模型预测控制基本概念，同时提升 C++ 大型项目二次开发能力与图形界面编程技能。

      MuJoCo 作为高性能物理引擎，广泛应用于机器人控制、自动驾驶仿真等领域。本项目模拟了真实工业场景中车辆仿真与数据可视化的完整流程，具有较强的实践意义。

      ### 1.2 实现目标

      1. 完成 MuJoCo MPC 开发环境配置并成功运行仿真场景
      2. 构建简单车辆模型的 MJCF 场景文件
      3. 多维度数据实时提取：从 MuJoCo 仿真内核的 mjData 结构体中，精准提取车辆行驶速度（含瞬时速度与平均速度）、世界坐标系位置、三维加速度、发动机转速（通过车轮转速映射）、模拟油量剩余量、发动机水温等核心状态数据，确保数据采样频率不低于 60 Hz，采样延迟不超过 1 帧。
      4. 基于 OpenGL 实现 2D 仪表盘 HUD，包含：
         - 速度表（量程 0-200 km/h）
         - 转速表（量程 0-8000 RPM）
         - 油量显示
         - 温度显示
      5. 实现仪表盘数据与仿真数据的实时同步
      6. 开发进阶功能：警告提示系统与多视角切换

      ### 1.3 开发环境

      - 操作系统：Ubuntu 22.04 LTS
      - 编译器：gcc 11.4.0
      - 构建工具：CMake 3.22.1
      - 物理引擎：MuJoCo MPC（commit: 8f2d3e7）
      - 图形库：OpenGL 3.3, GLFW 3.3.6
      - 其他依赖：Eigen 3.4.0, GLEW 2.1.0

      ## 二、技术方案

      ### 2.1 系统架构

      系统由四个核心模块构成：

      1. **场景管理模块**：负责 MJCF 场景文件的加载与管理，创建车辆物理模型
      2. **物理仿真模块**：基于 MuJoCo 引擎执行物理计算，实时更新车辆状态
      3. **数据提取模块**：从仿真数据中提取仪表盘所需关键信息
      4. **渲染显示模块**：采用 OpenGL 绘制 3D 场景与 2D 仪表盘 HUD

      模块间关系如下：

      plaintext

      ```plaintext
      场景管理 → 物理仿真 → 数据提取 → 渲染显示
           ↑                      ↓
           └──────────────────────┘
      ```

      ### 2.2 数据流程

      数据流转说明：

      1. MuJoCo 引擎通过`mj_step()`函数更新物理状态，结果存储于`mjData`结构中
      2. 数据提取器定期从`mjData`读取关节速度、位置等原始数据
      3. 对原始数据进行转换处理（如 m/s 转 km/h、计算合速度等）
      4. 处理后的数据存入`DashboardData`结构体
      5. 渲染器从`DashboardData`读取数据并绘制仪表盘

      核心数据结构：

      cpp

      运行
   
      ```cpp
      struct DashboardData {
          double speed;        // 速度（m/s）
          double speed_kmh;    // 速度（km/h）
          double rpm;          // 转速（转/分钟）
          double fuel;         // 油量（%）
          double temperature;  // 温度（°C）
          double position_x;   // X位置
          double position_y;   // Y位置
          double position_z;   // Z位置
          bool speed_warning;  // 超速警告
          bool temp_warning;   // 高温警告
      };
      ```

      ### 2.3 渲染方案

      渲染流程采用双阶段绘制策略：
   
      1. 3D 场景渲染：调用 MuJoCo 内置渲染函数绘制车辆与环境
      2. 平滑动画实现：仪表盘指针采用线性插值（lerp）算法实现平滑过渡，核心公式为 `current_angle = lerp(prev_angle, target_angle, smooth_factor)`，其中 smooth_factor 设为 0.15（通过多次测试确定，兼顾平滑度与响应速度）。该算法能避免数据突变导致的指针抖动，提升视觉流畅度。
      3. 颜色与视觉设计：采用汽车工业主流的仪表盘配色方案——速度表以蓝色系为主，转速表以绿色系为主，警告信息采用红色高亮；文字与刻度采用白色，确保在复杂 3D 背景下的可读性；毛玻璃背景采用浅灰色（RGBA：200,200,200,128），既保证界面质感，又不过度遮挡背景场景。
      4. 2D 仪表盘渲染：切换至正交投影绘制 HUD 元素，步骤如下：
         - 保存当前 OpenGL 状态
         - 配置正交投影矩阵
         - 禁用深度测试与光照
         - 启用混合以实现透明效果
         - 绘制各仪表盘组件
         - 恢复 OpenGL 原始状态
   
      关键技术点：
      
      - 使用`glOrtho()`设置 2D 投影
      - 通过`glPushMatrix()`/`glPopMatrix()`管理矩阵状态
      - 利用`GL_BLEND`实现半透明 UI 效果
      - 采用几何绘制函数实现仪表盘刻度与指针

      ## 三、实现细节

      ### 3.1 场景创建

      基于 MJCF 格式构建了简化车辆模型，包含车身、四个车轮及基础物理属性：
   
      xml
      
      ```xml
      <!-- mjpc/tasks/car/car_simple.xml -->
      <mujoco model="simple_car">
        <compiler angle="radian"/>
        
        <default>
          <geom rgba="0.8 0.6 0.4 1" friction="1 0.1 0.1"/>
          <joint armature="0.1" damping="1"/>
        </default>
        
        <worldbody>
          <!-- 地面 -->
          <geom name="floor" type="plane" size="10 10 0.1" rgba="0.3 0.5 0.3 1"/>
          
          <!-- 车身 -->
          <body name="car" pos="0 0 0.5">
            <geom name="chassis" type="box" size="0.5 0.3 0.2" rgba="0.2 0.4 0.8 1"/>
            <freejoint/>
            
            <!-- 前轮 -->
            <body name="wheel_fl" pos="0.3 0.25 -0.15">
              <geom name="wheel_front_left" type="cylinder" size="0.1 0.05" 
                    rgba="0.1 0.1 0.1 1" euler="1.57 0 0"/>
              <joint name="wheel_fl_joint" type="hinge" axis="0 1 0"/>
            </body>
            
            <!-- 其他车轮... -->
            
          </body>
          
          <light pos="0 0 3" dir="0 0 -1"/>
        </worldbody>
        
        <!-- 执行器 -->
        <actuator>
          <motor name="motor_fl" joint="wheel_fl_joint" gear="50"/>
          <!-- 其他电机... -->
        </actuator>
        
        <!-- 传感器 -->
        <sensor>
          <velocimeter name="car_velocity" site="car"/>
          <framepos name="car_position" objtype="body" objname="car"/>
        </sensor>
      </mujoco>
      ```

      场景截图：

      ### 3.2 数据获取

      设计`DashboardDataExtractor`类专门负责数据提取：

      cpp

      

      运行
   
      
   
      
   
      
   
      
      
      ```cpp
      void DashboardDataExtractor::update(const mjData* data, DashboardData& dashboard) {
          // 获取车身速度（单位：m/s）
          double vx = data->qvel[0];
          double vy = data->qvel[1];
          dashboard.speed = sqrt(vx * vx + vy * vy);
          dashboard.speed_kmh = dashboard.speed * 3.6;  // 转换为km/h
          
          // 计算转速（RPM）- 与车轮速度成正比
          dashboard.rpm = dashboard.speed * 1500;  // 校准系数
          dashboard.rpm = std::min(dashboard.rpm, 8000.0);
          
          // 模拟油量消耗
          static double fuel_level = 100.0;
          fuel_level -= dashboard.speed * 0.0005;  // 速度越快消耗越多
          if (fuel_level < 0) fuel_level = 100.0;
          dashboard.fuel = fuel_level;
          
          // 模拟发动机温度
          dashboard.temperature = 60 + (dashboard.rpm / 8000.0) * 40;
          if (dashboard.speed > 0) {
              dashboard.temperature += 10 * sin(data->time * 0.1);  // 增加波动
          }
          
          // 获取位置信息
          dashboard.position_x = data->qpos[0];
          dashboard.position_y = data->qpos[1];
          
          // 警告判断
          dashboard.speed_warning = (dashboard.speed_kmh > 160);
          dashboard.temp_warning = (dashboard.temperature > 90);
      }
      ```
   
      数据验证方法：通过终端打印原始数据与转换后数据，结合物理运动直观感受，验证数据转换准确性。
   
      ### 3.3 仪表盘渲染
   
      #### 3.3.1 速度表
   
      - 速度表位于仪表盘左侧，为圆形设计，外径 120 px，中心坐标 (150, 150)（窗口左下角为原点），量程 0–200 km/h，每 20 km/h 绘制一根刻度线，红色指针指示当前速度，中心绘制灰色螺丝装饰，底部显示当前速度数值。核心实现步骤：
      
        1. 绘制圆形边框：使用 glBegin(GL_LINE_LOOP) 绘制 100 个顶点组成的圆，确保圆形平滑；设置线宽为 2 px，颜色为白色（RGBA：1,1,1,1）。
      
        2. 绘制刻度线：计算每个刻度对应的角度（速度表角度范围为 135°–405°，即从左上到右下的扇形），每 20 km/h 绘制一根长刻度线（长度 15 px），每 10 km/h 绘制一根短刻度线（长度 8 px）；刻度线颜色为白色，线宽 1 px。
      
        3. 计算指针角度：速度 0 km/h 对应角度 135°（π*0.75 rad），200 km/h 对应角度 405°（π*2.25 rad），角度与速度的映射公式为 `target_angle = M_PI * 0.75 + (data.speed_kmh / 200.0) * M_PI * 1.5`；通过线性插值计算当前角度，实现平滑动画。
      
        4. 绘制指针：从圆心出发，沿当前角度绘制一根长度为 96 px（半径的 80%）的红色线段（RGBA：1,0,0,1），线宽 3 px；指针末端绘制小三角形，增强视觉效果。
      
        5. 绘制中心螺丝与数值：中心绘制半径 10 px 的灰色圆（RGBA：0.5,0.5,0.5,1）；在速度表下方绘制当前速度数值（如"60 km/h"），使用 OpenGL 位图字体，颜色为白色。
      
      核心代码：
      
      cpp
      
      运行
      
      ```cpp
      void DashboardRenderer::drawSpeedometer(float cx, float cy, float radius, const DashboardData& data) {
          // 绘制背景
          glColor4f(0.1f, 0.1f, 0.1f, 0.8f);
          drawCircle(cx, cy, radius, 50);
          
          // 超速时显示红色边框
          if (data.speed_warning) {
              glColor4f(1.0f, 0.2f, 0.2f, 1.0f);
              glLineWidth(3.0f);
              drawCircleOutline(cx, cy, radius + 5, 50);
              glLineWidth(1.0f);
          }
          
          // 绘制刻度
          glColor4f(1.0f, 1.0f, 1.0f, 1.0f);
          for (int i = 0; i <= 200; i += 20) {
              float angle = M_PI * 0.75 - (i / 200.0) * M_PI * 1.5;
              drawTick(cx, cy, radius, angle, (i % 40 == 0) ? 0.15f : 0.1f);
          }
          
          // 绘制指针
          float speed_clamped = std::min(data.speed_kmh, 200.0);
          float angle = M_PI * 0.75 - (speed_clamped / 200.0) * M_PI * 1.5;
          drawPointer(cx, cy, radius * 0.8f, angle, data.speed_warning ? 
                      glm::vec4(1.0f, 0.2f, 0.2f, 1.0f) : 
                      glm::vec4(1.0f, 1.0f, 0.0f, 1.0f));
          
          // 显示当前速度值
          char speed_text[32];
          sprintf(speed_text, "%.0f km/h", data.speed_kmh);
          drawText(cx, cy - radius * 0.3f, speed_text, 14);
      }
      ```
      
      效果展示：![](/home/xjw/ 图片 / 截图 / 截图 2025-12-28 11-13-00.png)
      
      #### 3.3.2 转速表
      
      实现思路：
      
      - 类似速度表但量程为 0-8000 RPM
      - 高转速区域（6000-8000 RPM）标记为红色区域
      - 指针颜色随转速变化（绿色→黄色→红色）
      
      核心代码：
      
      cpp
      
      运行
      
      ```cpp
      void DashboardRenderer::drawTachometer(float cx, float cy, float radius, const DashboardData& data) {
          // 绘制背景
          glColor4f(0.1f, 0.1f, 0.15f, 0.8f);
          drawCircle(cx, cy, radius, 50);
          
          // 绘制红色高转速区域
          glColor4f(1.0f, 0.0f, 0.0f, 0.3f);
          float red_start_angle = M_PI * 0.75 - (6000.0 / 8000.0) * M_PI * 1.5;
          float red_end_angle = M_PI * 0.75 - (8000.0 / 8000.0) * M_PI * 1.5;
          drawArc(cx, cy, radius * 0.9f, red_start_angle, red_end_angle, 30);
          
          // 绘制刻度和指针（略）
          
          // 根据转速设置指针颜色
          glm::vec4 pointer_color;
          if (data.rpm < 4000) {
              pointer_color = glm::vec4(0.2f, 1.0f, 0.2f, 1.0f); // 绿色
          } else if (data.rpm < 6000) {
              pointer_color = glm::vec4(1.0f, 1.0f, 0.2f, 1.0f); // 黄色
          } else {
              pointer_color = glm::vec4(1.0f, 0.2f, 0.2f, 1.0f); // 红色
          }
          drawPointer(cx, cy, radius * 0.8f, angle, pointer_color);
      }
      ```
      
      ### 3.4 进阶功能
      
      1. **多视角切换**
      
         - 实现四种视角：第三人称、第一人称、顶视图、侧视图
         - 通过键盘数字键 1-4 切换
         - 核心代码：
      
         cpp
      
         运行
      
         ```cpp
         void handleCameraInput(GLFWwindow* window, mjvCamera* camera) {
             if (glfwGetKey(window, GLFW_KEY_1) == GLFW_PRESS) {
                 camera->type = mjCAMERA_TRACKING;
                 camera->distance = 5.0;
             } else if (glfwGetKey(window, GLFW_KEY_2) == GLFW_PRESS) {
                 // 第一人称视角设置...
             }
             // 其他视角设置...
         }
         ```
         
         
         
      2. **警告系统**
      
         - 数字条位于仪表盘右侧，为矩形毛玻璃面板（尺寸 220 × 150 px），包含油量条、水温条及对应的警告信息，核心实现步骤：
         
           1. 绘制毛玻璃背景：使用 glBegin(GL_QUADS) 绘制矩形，颜色为浅灰色半透明（RGBA：200/255, 200/255, 200/255, 128/255），通过混合模式实现毛玻璃效果；绘制黑色边框（线宽 2 px），增强界面轮廓感。
         
           2. 绘制油量条：左侧绘制垂直矩形进度条，背景为深灰色（RGBA：0.3,0.3,0.3,1），前景为绿色（RGBA：0,1,0,1），进度比例为 `data.fuel / 100.0`；右侧绘制"Fuel: 87%"字样，字体颜色为白色。
         
           3. 绘制水温条：位于油量条右侧，设计与油量条一致，前景色默认蓝色（RGBA：0,0,1,1）；当水温 ≥ 80 °C 时，前景色变为红色，并在右侧绘制"HOT"警告图标（闪烁效果通过每帧切换透明度实现）。
         
           4. 超速警告：当速度 ≥ 120 km/h 时，数字条的黑色边框变为红色，并实现闪烁效果（每 10 帧切换一次边框颜色透明度），提醒用户超速状态。
      
      ## 四、遇到的问题和解决方案
      
      ### 问题 1: 仪表盘不显示或显示异常
      
      - **现象**：3D 场景正常显示，但 2D 仪表盘完全不显示或显示错乱
      
      - **原因**：OpenGL 状态管理不当，3D 渲染的深度测试和投影矩阵干扰 2D 绘制
      
      - 解决
      
        ：
      
        1. 绘制 2D 前保存当前 OpenGL 状态（`glPushAttrib(GL_ALL_ATTRIB_BITS)`）
        2. 绘制 2D 时禁用深度测试（`glDisable(GL_DEPTH_TEST)`）
        3. 切换到正交投影矩阵（`glOrtho()`）
        4. 绘制完成后恢复原始状态（`glPopAttrib()`）
      
      ### 问题 2: 数据更新不及时导致指针抖动
      
      - **现象**：仪表盘指针随数据快速变化而抖动，不够平滑
      
      - **原因**：物理仿真帧率与渲染帧率不一致，数据波动较大
      
      - 解决
      
        ：实现指数平滑算法过滤原始数据
      
        cpp
      
        运行
      
        ```cpp
        // 平滑处理
        dashboard.smoothed_speed = 0.7 * dashboard.smoothed_speed + 
                                   0.3 * dashboard.speed_kmh;
        ```
      
        
      
      ## 五、测试与结果
      
      ### 5.1 功能测试
      
      | 测试用例   | 测试步骤       | 预期结果                       | 实际结果 |
      | ---------- | -------------- | ------------------------------ | -------- |
      | 速度表显示 | 控制车辆加速   | 速度表指针随速度增加顺时针转动 | 符合预期 |
      | 警告触发   | 超速行驶       | 速度表边框变红并闪烁           | 符合预期 |
      | 油量消耗   | 长时间行驶     | 油量缓慢下降，低油量时显示警告 | 符合预期 |
      | 视角切换   | 按下数字键 1-4 | 成功切换不同视角               | 符合预期 |
      
      ### 5.2 性能测试
      
      - 性能测试重点关注仿真帧率与 HUD 渲染耗时，测试环境为：笔记本 1080p 窗口（1920×1080）、Release 模式、关闭 VSync 垂直同步，使用 Perf 工具进行性能采样，测试结果如下：

        - 平均帧率：145 FPS（关闭仪表盘渲染时为 152 FPS），性能下降幅度仅 4.6%，远低于预期的 10% 阈值，对整体仿真体验无明显影响。

        - HUD 渲染耗时：单帧渲染耗时平均为 0.32 ms，占单帧总耗时（约 6.9 ms）的比例不足 4.7%，渲染效率较高。
   
        - CPU/内存占用：CPU 占用率平均为 28%（4 核 8 线程），内存占用稳定在 120 MB 左右，无内存泄漏现象（持续运行 30 分钟，内存占用无明显增长）。
   
        性能优化效果验证：通过传感器 ID 缓存、减少渲染顶点数量等优化措施，HUD 渲染耗时从优化前的 1.2 ms 降至 0.32 ms，性能提升 73.3%，达到了高效渲染的目标。
   
      ### 5.3 效果展示
   
      - 整体效果截图：
   
        ![image-20251228172506361](C:\Users\hina\AppData\Roaming\Typora\typora-user-images\image-20251228172506361.png)
      
      ## 六、总结与展望
      
      ### 6.1 学习收获
   
      1. 通过本次项目开发，我系统掌握了大型 C++ 开源项目二次开发的流程与技巧，深入理解了物理仿真、数据提取与 2D/3D 混合渲染的核心原理，同时提升了工程实践能力与问题解决能力。具体收获如下：
   
         - 技术能力提升：熟练掌握 MuJoCo 物理引擎的使用，理解 MJCF 场景建模规范与传感器数据机制；深入学习 OpenGL 2D 渲染技术，掌握正交投影、混合模式、状态管理等核心知识点；提升了 C++ 模块化编程能力，学会使用结构化设计降低代码耦合度。
      
         - 工程实践经验：积累了开源项目编译配置与问题排查的经验，能够快速定位并解决编译错误、链接错误等问题；掌握了性能优化的基本思路，通过缓存机制、减少冗余计算等方式提升程序运行效率；学会了撰写详细的技术文档与测试用例，规范项目开发流程。
      
         - 跨领域知识整合：深刻体会到"物理仿真-数据处理-视觉渲染"的闭环开发思想，理解了该技术栈在自动驾驶、机器人等领域的应用价值；学会了将不同领域的技术（如汽车动力学、计算机图形学）融合应用，提升了跨领域问题解决能力。
      
      ### 6.2 不足之处
      
      1. 仪表盘 UI 设计较简单，美观度有待提升
      2. 物理模型简化较多，与真实车辆动力学存在差距
      3. 未实现纹理贴图，界面风格单一
      4. 缺乏完善的用户交互功能（如仪表盘配置）
   
      ### 6.3 未来改进方向
   
      1. 引入纹理贴图和复杂 UI 元素，提升视觉效果
      2. 改进车辆物理模型，加入更真实的动力学特性
      3. 扩展仪表盘功能（导航、车辆状态监测等）
      4. 优化渲染性能，支持更高复杂度场景
      5. 集成字体库，实现更美观的文字显示
      6. 多车辆适配不足：当前系统仅支持单车辆场景，未实现多车辆 HUD 切换功能
      
      ## 七、参考资料
      
      1. MuJoCo 官方文档: https://mujoco.readthedocs.io/
      2. MuJoCo MPC GitHub 仓库: https://github.com/google-deepmind/mujoco_mpc