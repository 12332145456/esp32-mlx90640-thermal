# ESP32 + MLX90640 热成像串口桥接

ESP32 通过 I²C 读取 MLX90640 的 32×24 温度阵列，再通过 USB 串口发送；Python 上位机解析帧并可在浏览器显示热图。代码从 AIC 项目的热成像模块独立整理。

## 硬件连接

以经典 ESP32 开发板为例：MLX90640 VDD 接 3.3V、GND 接 GND、SDA 接 GPIO21、SCL 接 GPIO22。确认模块是否自带 I²C 上拉电阻，裸传感器需要合适的上拉；供电和信号不要接 5V。ESP32-S3/C3 或其他板卡请查阅引脚定义，在 `mlx90640_bridge/mlx90640_bridge.ino` 修改 SDA/SCL，并将 `USE_CUSTOM_I2C_PINS` 设为 1。

## 安装并烧录固件

1. 安装 [Arduino IDE 2](https://www.arduino.cc/en/software/)，在开发板管理器安装 Espressif ESP32 开发板支持包，选择与开发板相符的型号和串口。
2. 在库管理器安装 Adafruit MLX90640（原项目使用 1.1.2）及其依赖 Adafruit BusIO 和 Adafruit Unified Sensor。
3. 执行 `git clone https://github.com/12332145456/esp32-mlx90640-thermal.git`，或通过 GitHub 下载 ZIP 解压。
4. 用 Arduino IDE 打开 `mlx90640_bridge/mlx90640_bridge.ino`，确认 I²C 引脚；默认 I²C 为 100 kHz、传感器刷新率 1 Hz、串口 460800。点击验证，成功后连接 ESP32 并上传。
5. `ASCII_DEBUG` 默认为 0（输出二进制帧）；需要用串口监视器观察文字时可设为 1，测试后改回 0 并重新上传。固件启动和故障信息会混在串口流中，上位机会按帧头和 CRC 寻帧。

## 电脑端安装与使用

安装 Python 3，在仓库目录创建独立虚拟环境并安装依赖：

```bash
python -m venv .venv
# Windows PowerShell: .\.venv\Scripts\Activate.ps1
# Linux/macOS: source .venv/bin/activate
python -m pip install -r requirements.txt
python host/test_thermal.py
```

没有硬件时先运行 `python host/thermal_view.py --sim --no-cam`，打开 http://127.0.0.1:8091 。接入硬件后关闭串口监视器，Windows 例如运行 `python host/thermal_view.py --mlx COM6 --no-cam`；Linux 例如运行 `python host/thermal_view.py --mlx /dev/ttyUSB0 --no-cam`。将串口名替换为实际端口；`--port` 是网页端口，`--mlx` 是串口。程序默认监听所有网络接口，请在可信网络中使用。

Linux 串口权限不足时，检查设备权限及当前用户的串口用户组；串口不出现时检查 USB 线和 USB 转串口驱动。若一直无有效帧，检查 3.3V、共地、SDA/SCL 和上拉，再检查波特率 460800 与串口占用。`--sim` 可分开验证网页显示。传感器帧量化为 0.5 °C 步进；楼层区域和阈值是原项目示例，实际使用需自行标定，不能作为安全报警设备。

## 数据协议

每帧 782 字节，小端：帧头 `5A A5`、版本、有效标志、序号、环境温度、最高温度、热点行列、768 字节像素及 CRC16-CCITT。像素温度为 `q * 0.5 - 20` °C；上位机实现见 `host/thermal.py`。

## 授权

本项目原创代码按 MIT 许可证提供。Adafruit 等外部依赖需单独安装，适用各自的许可证。
