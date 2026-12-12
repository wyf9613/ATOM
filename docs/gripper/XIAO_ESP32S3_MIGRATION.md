# 夹爪更换 XIAO ESP32-S3

日期：2026-10-23。用户报告原 ESP32 板损坏，确认新板为**普通 XIAO ESP32-S3、已焊排针、长针朝背面**，沿用原安装位置与孔位。损坏原因未测定。结论是**接口与源码可以适配**；新板尚未烧录或进行电气、传感器、舵机及夹爪实物验收。

## 接线

当前需要一组 I2C、一组舵机 UART、主机 USB；普通 XIAO 的资源足够。[Seeed 官方引脚表](https://wiki.seeedstudio.com/xiao_esp32s3_pin_multiplexing/) 与本机 Arduino ESP32 3.3.1 的 `XIAO_ESP32S3/pins_arduino.h` 一致。

| 线端 / 用途 | 旧 DEVKIT V1 | 新 XIAO 板上标记 | 芯片 GPIO / 说明 |
| --- | --- | --- | --- |
| 传感器 SDA | GPIO21 | D4 | GPIO5 |
| 传感器 CLK / SCL | GPIO22 | D5 | GPIO6 |
| 传感器 V | 3V3 | 3V3 | 3.3 V 供电 |
| 传感器 G | GND | GND | 共地 |
| 接口板 TX → MCU RX | GPIO16 / RX2 | D0 | GPIO1，自定义 UART2 RX |
| MCU TX → 接口板 RX | GPIO17 / TX2 | D1 | GPIO2，自定义 UART2 TX |
| 舵机接口板 GND | GND | GND | 与逻辑及舵机电源共地 |
| 接口板逻辑 5 V | 原 VIN 线 | **VUSB（按用户实板标记）** | 沿用 USB 给开发板供电、开发板向接口板供逻辑电源的方向；实际电压/电流待核对 |

数字 **D4 不等于 GPIO4**，D6 不等于 GPIO6。不要按旧板的左右位置或 GPIO 数字平移接线。GPIO21 在这块板上用于 USER_LED，不再用作传感器 SDA。

虽然官方图把 D6/D7 标为 TX/RX，本次不把它们接舵机。GPIO43/44 是 S3 默认 UART0；[Espressif 硬件设计指南](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32s3/schematic-checklist.html) 给出这一映射，[S3 数据手册](https://www.espressif.com/sites/default/files/documentation/esp32-s3_datasheet_en.pdf) 说明默认 ROM 启动信息经 UART0 输出。因此本配置把 UART2 显式路由到非启动绑定位 GPIO1/2，避免默认启动日志进入接口板。D0/D1 在这里用作数字 UART，不用其 ADC 功能。

主机用 USB-C 给 XIAO 供电和通信；传感器继续由 3V3 供电。舵机功率电源仍单独供给。URT-1 逻辑供电 5 V 与其 UART 逻辑电平是两件事：UART 选择/转换为 **3.3 V** 后接 XIAO。旧板损坏不能证明是哪一路故障；通电前实测电源极性与电压、接口板 TX 电平，并检查焊桥。

用户补充实板标记为 **VUSB**，没有单独标“5V”的引脚；官方图把对应 USB 电源脚写为 **VBUS/5V**。[Seeed 说明](https://wiki.seeedstudio.com/xiao_esp32s3_pin_multiplexing/) 确认 USB 供电时该脚提供 USB 的名义 5 V。因此沿用原来 USB 给开发板供电、VIN 向接口板供逻辑电源的方式时，**原 VIN 那根线对应迁移到 VUSB**；不要求为了换板额外新增一路 5 V 电源。此前“首次必须改接外部稳压 5 V”的建议已纠正。

VUSB 与旧板经二极管后的 VIN 电压路径不同，实际输出电压和 USB/接口板逻辑电流预算尚未测量；不将它当作大电流稳压输出。不通过 VUSB 给舵机供功率。若接口板另有独立 5 V/USB 电源，不把两路 5 V 直接并联；从外部反向向 VUSB 供电还需按官方说明处理隔离。URT-1 供电依据见 [电机调试记录](GRIPPER_MOTOR_COMMISSIONING.md)。

## 固件与主机

现有 sketch 路径仍为 [`firmware/atom_gripper_esp32`](../../firmware/atom_gripper_esp32/atom_gripper_esp32.ino)。选择 `XIAO_ESP32S3` 时自动使用上述 GPIO；保留经典 ESP32 的已用引脚配置。误选其他 S3 或关闭 USB CDC 会触发编译错误。

Arduino IDE 的已编译设置：

- 板型：Espressif `XIAO_ESP32S3`；平台版本 **3.3.1**。
- USB Mode：**Hardware CDC and JTAG**；USB CDC On Boot：**Enabled**。
- PSRAM：**OPI PSRAM**（当前控制功能未依赖 PSRAM）。
- Adafruit MLX90393 **2.0.5**、BusIO **1.17.4**、Unified Sensor **1.1.15**；FTServo **2.0.0**，提交 `64922cda46e56b21b8c1d9e830d936a1941645ae`。

USB 通过原生 CDC 承载现有 `Serial` 文本协议，舵机仍使用独立 `HardwareSerial(2)`，显式路由至 GPIO1/2，波特率仍为旧舵机已查询的 **1,000,000 bit/s**。沿用串口桥和 UI，不新增 ROS 节点。主机只需重新选择实际 USB 串口，不能继续假定原 CP2102 的 COM4；原生 CDC 的说明见 [Espressif 文档](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/usb_cdc.html)。

XIAO 配置的 `ATOM_MOTOR_HARDWARE_CONFIRMED` 默认 **0**。传感器采样、STATUS 和用户发起的 PING 可用于迁移检查，ARM/运动因未确认配置而拒绝。旧传感器地址 **0x14** 及旧舵机 ID **1** 保留作预期值，均需重新查询；不自动扫描/驱动舵机。首次默认无开机舵机报文，不等待 USB 主机才运行采样。

仅在接线、电平、独立供电、有效采样和舵机反馈重新核对后，才在 `motor_config.h` 的 XIAO 分支明确将确认值改为 1 并重编译；旧板的行程/速度/负载参数不能代替新接线验收。原有 STOP、心跳、传感器时效、反馈与故障锁定逻辑保留，软件 STOP 不等同硬件急停。

建议先仅连接 USB 与传感器，查看 `sensor_ready`、扫描 ACK 和 `STREAM ON` 的有效样本；再接已核对的接口板做 STATUS/PING。最后才安排操作员明确发起的空载运动。此处是验证步骤，尚未执行。

CLI 编译等价设置（路径可按本地安装调整）：

```sh
arduino-cli compile \
  --fqbn 'esp32:esp32:XIAO_ESP32S3:USBMode=hwcdc,CDCOnBoot=default,PSRAM=opi' \
  --build-path /tmp/atom_xiao_build firmware/atom_gripper_esp32
```

## 支架与已完成检查

新件使用原 ESP32 支架上 **46.5 × 23.5 mm** 的四孔，保留其夹爪侧 **15 mm** 两孔夹持接口及现有底座。XIAO 无需打孔。具体 STL、试配小样和装配方法见 [打印说明](../../source_cad/print_pack/2026-10-23_xiao/README.md)。

板卡尺寸来源为 [Seeed 官方机械资料](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/)，名义 **21 × 17.8 mm**；下载的 STEP 中 PCB 为约 **20.955 × 17.780 × 1.250 mm**。板版次、焊锡和杜邦插头为实物适配的不确定输入；这些不是用卡尺得到的实测尺寸。

本次验证仅覆盖编译、数字几何和主机侧 mock 回归；未连接串口、上传固件或发送真实舵机命令。具体编译结果见 [验证记录](GRIPPER_VALIDATION_LOG.md) 与 [机器可读结果](../data/gripper/xiao_esp32s3_20261023/validation.json)，CAD 结果见生成的 `parameters_and_checks.json`。打印尺寸、卡扣保持力及实际线束净空需试配。
