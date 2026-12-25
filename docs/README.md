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
│   ├── so101_charuco_A4.pdf         # 自动手眼标定
│   └── so101_calibration_mat_A4.pdf  # 旧版五点标定
└── media/                          # README 与文档引用的截图、Logo 与实机演示视频
```

## 快速导航

- [English README](../README.md) · [简体中文 README](./i18n/README.zh-CN.md)
- [公开数据集与作业实拍](http://82.156.246.216:8010/) · [积木堆叠双轨回放](./i18n/README.zh-CN.md#block-stacking) · [ACT 真机抓球](./i18n/README.zh-CN.md#act-tennis-pick)
- [系统架构与核心技术](./specs/系统架构与核心技术文档.md)介绍运动学、工作空间、轨迹控制、VLM 工具调用、RGB-D 感知与 LeRobot/ACT。
- [产品设计与接口文档](./specs/产品设计与接口文档.md)涵盖页面交互、PostgreSQL 16 数据模型、REST/WebSocket 接口与架构决策记录。
- 自动手眼标定使用 [ChArUco 标定板](./calibration/so101_charuco_A4.pdf)，按 A4 横向、100% 原尺寸打印。旧版流程使用 [A4 五点标定纸](./calibration/so101_calibration_mat_A4.pdf)。
