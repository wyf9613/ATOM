# XIAO ESP32-S3 转接托架 v1

2026-10-23：普通版、排针长针朝 PCB 背面；用户确认沿用原安装位置和孔位。此版为 PETG 试配件，未实物验收。

保留原夹持底座及 8 mm 隔离柱，利用原板的 46.5 × 23.5 mm 四孔装上新托架。XIAO 板背中间受支撑，四个板端卡扣防脱；两侧通槽避让排针与插线，USB 端开放。外接 USB 线在托架开槽处做应力释放，不由 PCB 接口承担线束拉力。

- `xiao_esp32s3_carrier_v1.step`：独立托架，毫米单位。
- `xiao_esp32s3_fit_coupon_v1.step`：相同承托/卡扣/排针通槽的小样。
- `xiao_carrier_board_review.step`：包含官方板卡参考和排针占位的装配审阅文件，不用于整件打印。
- `carrier_preview.png`、`board_installed_preview.png`、`existing_bracket_installation.png`：零件及安装预览。
- `parameters_and_checks.json`：尺寸输入、资料哈希、STEP/STL 与干涉检查的数字结果。
- [STL 和打印装配说明](../../print_pack/2026-10-23_xiao/README.md)。

原夹持底座为 [`esp32_bracket/v1`](../../esp32_bracket/v1/README.md)，不改写旧 CAD 或夹爪原始装配。没有更新 ROS 碰撞描述或声称新板已完成机器人集成。

重建依赖与已有 CAD 工具一致：CadQuery、trimesh、VTK。先下载 [Seeed 官方 STEP 压缩包](https://files.seeedstudio.com/wiki/SeeedStudio-XIAO-ESP32S3/res/seeed-studio-xiao-esp32s3-3d_model.zip) 到 `tmp/` 并解压，然后执行：

```sh
tmp/gripper_model_env/bin/python source_cad/xiao_esp32s3_bracket/v1/build_bracket.py \
  --board-step 'tmp/xiao_esp32s3_20261023/vendor_model/XIAO-ESP32S3 v2.step'
```

板卡原始文件保留在临时资料目录；生成记录保存其 SHA-256 和官方 URL。新 STEP/STL 由仓库现有 Git LFS 规则管理。
