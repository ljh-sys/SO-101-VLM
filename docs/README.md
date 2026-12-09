# SO-101-VLM 文档中心

本目录统一收纳项目的多语言介绍、系统架构与接口规范、标定板打印文件以及演示媒体资源。

## 目录结构

```text
docs/
├── i18n/                           # 多语言 / 特殊版本 README
│   └── README.zh-CN.md             # 简体中文版项目说明
├── specs/                          # 系统架构、产品设计与接口规范文档
│   ├── 系统架构与核心技术文档.md
│   └── 产品设计与接口文档.md
├── calibration/                    # 标定附件
│   └── so101_calibration_mat_A4.pdf
└── media/                          # README 与文档引用的截图、Logo 与实机演示视频
```

## 快速导航

- **项目说明**：[English README](../README.md) · [简体中文 README](./i18n/README.zh-CN.md)
- **架构与核心技术**：[系统架构与核心技术文档](./specs/系统架构与核心技术文档.md)（运动学、三维球形可达包络、轨迹控制、VLM 工具闭环、RGB-D 感知与 LeRobot/ACT）
- **产品与 API 参考**：[产品设计与接口文档](./specs/产品设计与接口文档.md)（页面交互、PostgreSQL 16 数据模型、REST/WebSocket 接口与 ADR）
- **手眼标定板打印件**：[so101_calibration_mat_A4.pdf](./calibration/so101_calibration_mat_A4.pdf)（按 100% 原始比例 A4 打印后用于手眼 5 点标定）
