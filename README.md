# ATOM 旧版归档 · 2026-12-21 · 仅供历史查阅

> **请勿在此分支继续开发或整体合并到主线。** 后续研发请查看 [整合分支](https://github.com/wyf9613/ATOM/tree/integrate/mobile-base-gripper-jazzy)，本地主目录为 `研究生/capstone/ATOM`。

归档来自原 `研究生/ATOM` 的 `end-effector-test` 工作区，基于 `3467fa6`，包含当时未提交的按压机构设计、试管取放仿真、视觉复观和交接文件。日期为归档日。下文及各文档中的项目进度仅代表历史记录。Git 忽略的 `tmp/` 和缓存未纳入，部分报告中的本地链接可能失效。

---

# Project ATOM

**ATOM — Autonomous Transport & Object Manipulation for the Autonomous Chemical Laboratory** 是墨尔本大学 2026 S2--2027 S1 的机电一体化 Capstone 项目，目标是逐步构建一个用于自主化学实验室样品运输与物体操作的移动操作平台。

当前处于 **Phase 0：接手、盘点与技术路线确认**。现有成果是上一组的夹爪原型、Fusion 360 装配文件和固定工位实验报告；完整自主实验室系统尚未实现。

## 当前事实

- 上一组使用 UR3e 和人工设定路点，在两个模拟比色皿托盘间完成了 49/50 次完整循环。
- 49/50 的结果不代表真实 Opentrons Flex 到 DynaPro NanoStar 工作流已经验证。
- 继承夹爪为 STS3215 驱动的双指平行夹爪，使用 STM32 Nucleo、硅胶接触垫和磁传感反馈。
- 报告中的夹爪外形约为 225 x 105 x 131 mm，总质量约 580 g。
- 商用机械臂型号、ROS 2 发行版、移动底盘接口、真实仪器访问条件仍待确认。

## 先读这些

1. [项目背景与长期方案](ATOM_Project_Context.md)
2. [当前状态](docs/PROJECT_STATUS.md)
3. [已知问题](docs/KNOWN_ISSUES.md)
4. [系统架构](docs/SYSTEM_ARCHITECTURE.md)
5. [夹爪设计摘要](docs/GRIPPER_DESIGN.md)
6. [CAD 清单](docs/CAD_INVENTORY.md)
7. [技术路线、文献综述与实施计划（LaTeX 源码）](docs/technical_roadmap/main.tex)
8. [第一阶段最小技术栈与学习路线](docs/PHASE1_MINIMUM_LEARNING_ROADMAP.md)

已编译版本见 `output/pdf/ATOM_Technical_Roadmap.pdf`。

## 目录

```text
.
|-- ATOM_Project_Context.md        # 项目总体背景与路线
|-- docs/                          # 架构、决策、问题和实验记录
|-- hardware/                      # 当前收到的硬件资料
|-- previous report/               # 上一组原始报告
|-- reference/                     # 外部参考资料索引
|-- source_cad/                    # CAD 来源与导出约定
`-- ros2_ws/                       # ROS 2 工作区（暂未选择发行版）
```

原始 PDF 和 F3Z 保留在接手时的位置，不在初始化过程中改名或改写。

## 获取仓库后

```bash
git lfs install
git lfs pull
```

ROS 2 环境暂不提供安装命令。先确认目标 Ubuntu/ROS 2 版本和已采购机械臂，再锁定依赖与创建平台相关包。

## 近期里程碑

1. 收齐并校验上一组固件、ROS 代码、接线图和物理夹爪。
2. 确认机械臂型号、交付时间、相机/力传感器和真实仪器访问条件。
3. 完成夹爪运动、传感、标定、TCP 与安装接口的实测。
4. 建立模块化夹爪 URDF/Xacro，再集成厂商官方机械臂描述。
5. 先完成确定性的 MoveIt 2 仿真基线，再引入感知和闭环修正。
