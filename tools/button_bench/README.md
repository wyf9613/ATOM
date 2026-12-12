# 按压笔独立台架

[V2 双钢球机构](../../source_cad/button_tool/v2/README.md) 使用 D2F-01F 柱塞开关，V1 使用 D2F-01FL 杠杆开关。两版均按实际 COM、NC、NO 功能接线，复用以下采集固件和主机程序。

2026-12-12。使用一块独立的普通 XIAO ESP32-S3，USB-C 供电及采集。手动压 [V1 工具](../../source_cad/button_tool/v1/README.md)，用独立干接点按键模拟面板，另用拨动开关模拟 READY / RUN。这样能单独注入误碰、延迟启动、无启动和断线。台架只读输入并显示运行灯，无机械臂、夹爪和真实仪器控制输出。

## 接线与物料

使用短线和同一块板的 GND。工具开关 COM 接 GND。NC 和 NO 各复制下面一套电路，电阻选 1%。VUSB 来自这块台架板的 USB。先断开 GPIO 量分压点，再接板。5 V 只接电阻上端。

```text
 VUSB ── 3.3 kΩ ──●── 10 kΩ ──●── D3 (NC) 或 D4 (NO)
                   │            │
                 NC 或 NO      18 kΩ
                   │            │
                  COM          GND
                   │
                  GND
```

开关资料给出微小负载参考 5 V、1 mA。名义 5 V 下闭合支路电流约 1.52 mA，闭合输入约 0 V，断开输入约 2.88 V。断开时触点两端约 4.47 V，仍需验证低电压接触可靠性、输入高低电平裕量和线缆噪声。各阻值用两只。开关触点按实物标记和通断表识别。[Omron D2F 资料](https://omronfs.omron.com/en_US/ecb/products/pdf/en-d2f.pdf) · [Seeed 普通版引脚表](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/)

| XIAO | GPIO | 连接 |
| --- | --- | --- |
| D3、D4 | 4、5 | 分别接 NC、NO 分压点。开关释放为低、高，按压为高、低。 |
| D5 | 6 | 1 只模拟面板瞬时常开按键接至 GND，内部上拉。 |
| D8、D9 | 7、8 | 1 只 SPDT 两位拨动开关，两端分别为 READY、RUN，公共端 GND，内部上拉。 |
| D10 | 9 | 经 1 kΩ 接 1 只低电流红色 LED 阳极，阴极接 GND，显示拨动开关的 RUN 状态。 |

这些引脚属于独立台架板。夹爪板 D4、D5 已有其他用途。D5 和 D8/D9 仅接受无源触点。LED 用于显示台架输入，真实仪器仍需独立状态观测。

## 运行

[台架固件](../../firmware/atom_button_bench/atom_button_bench.ino) 使用 Arduino ESP32 3.3.1，普通 XIAO ESP32-S3，Hardware CDC and JTAG、USB CDC On Boot 开启、OPI PSRAM。只将固件上传到独立台架板。根目录编译与运行示例中，串口地址须换成台架板实际端口，日志路径每次用新文件。

```sh
arduino-cli compile --fqbn 'esp32:esp32:XIAO_ESP32S3:USBMode=hwcdc,CDCOnBoot=default,PSRAM=opi' firmware/atom_button_bench
tmp/gripper_model_env/bin/python tools/button_bench/monitor.py /dev/cu.usbmodemEXAMPLE tmp/press_001.csv
```

1. 释放按压笔和面板按钮，将拨动开关置 READY。启动采集程序，看到 Ready 后进行一次手动试验。
2. 让压头推动面板按键，观察工具和按钮的触发顺序。松开并退回。在触发期间或稍后将模拟状态切到 RUN。采集器要求工具和按钮至少有一帧同时触发，二者均已释放且 RUN 稳定才报告 BENCH_OK。
3. 用平板挡住压头产生 CLICK_ONLY。按到面板但保持 READY 得到 NO_RUN。模拟运行反馈丢失、未复位、重启或断联时检查相应异常。一次回合结束后手动复位，再启动新日志。程序无重按命令。

BP1 每行依次为协议、启动标识、序号、板端毫秒、工具、面板、运行状态。后三列以 0 表示释放或就绪，1 表示触发或运行。工具与状态两对互补触点出现持续相同电平时值为 2。面板单触点开路与未按下无法单独区分。CSV 含主机相对毫秒、原始行和结论。主机接收时间包含 USB 和调度延迟，力和位移需外部仪表同步测量。

固件消抖 5 ms，变化即上报并每 100 ms 心跳。主机在 350 ms 无新帧时报异常，要求 RUN 稳定 300 ms，从首次接触观察 4 s。以上均为模拟台架试验设定。真实设备时序、开关转换间隔与运动停止距离尚未标定。

## 软件验证

```sh
tmp/gripper_model_env/bin/python -m unittest discover -s tools/button_bench -v
```

三个测试组覆盖正常和延迟启动、触点异常、设备重启、丢序及超时等情况。另用本机伪终端发送分段 BP1 帧，分别验证 BENCH_OK、STALE、NO_RUN 以及 CSV 结论。固件已通过编译。台架板烧录、电路电压和实际接触时序待实测。
