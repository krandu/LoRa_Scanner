# LoRa & Spectrum Analyzer — Heltec WiFi LoRa 32 V2 / V3.2

在 Heltec WiFi LoRa 32 的板载 OLED 上查看 **RSSI 频谱和瀑布图**，或在指定频点**接收 LoRa 数据包**。默认扫描范围和接收预设适用于 433 MHz 硬件版本。

## 在线烧录

1. 用 USB 数据线连接开发板，在桌面版 Chrome 或 Edge 打开 [GitHub Pages 在线烧录页](https://krandu.github.io/LoRa_Scanner/)。
2. 按开发板丝印选择 **V2（ESP32）** 或 **V3.2（ESP32-S3）**，选择串口并安装。两种板使用不同的固件和引导程序地址。
3. 如果串口连接失败，按住板上的 PRG 键，按一下 RST，再松开 PRG 并重试。

网页按分区写入，避开保存电池校准和预设频率的 NVS 区域。Actions 也提供从地址 `0x0` 写入的合并镜像 `merged-firmware.bin`，用该镜像整段烧录会覆盖 NVS。

## 频谱扫描

首次启动以 435 MHz 为中心、10 MHz 为跨度，扫描 430–440 MHz。之后上电会恢复上次保存的模式和参数。每帧扫描 40 个通道，在各通道中心调谐并等待接收稳定后读取 RSSI。

| 扫描跨度 | 通道步进 | 接收带宽 | 每通道等待 |
|---|---|---|---|
| 10 MHz | 250 kHz | 250 kHz | 2.5 ms |
| 5 MHz | 125 kHz | 125 kHz | 2.5 ms |
| 2 MHz | 50 kHz | 62.5 kHz | 5 ms |

OLED 显示 RSSI 柱状图、电量、中心频率、跨度和步进。固件以各通道 RSSI 的中位数估计底噪并平滑更新。10 MHz 档的峰值门槛为高出平滑底噪 8 dB。5 MHz 和 2 MHz 档的柱状图以瀑布图基线为准，最小显示范围分别为 8 dB 和 12 dB。2 MHz 档的有效峰值门槛为高出基线 6 dB。5 MHz 档的峰值优先按连续两帧中较弱的一帧排序。频谱上方的三角标记指向对应通道。没有有效峰值时，顶栏显示底噪。瀑布图下沿的刻度标出扫描中心。底栏的中心频率靠左、跨度居中、步进靠右。瀑布图保留 28 行。通常以平滑底噪为基线。当超过半数通道比平滑底噪高出 6 dB 以上时，该行临时改用当帧平滑 RSSI 的中位数为基线。

| 扫频跨度 | 点阵门槛 | 实心门槛 |
|---|---|---|
| 10 MHz | 高出基线 6 dB 以上 | 高出基线 15 dB 以上 |
| 5 MHz | 高出基线 3 dB 以上 | 同一通道连续两帧高出各自基线 3 dB 以上，或单帧高出至少 10 dB |
| 2 MHz | 高出基线 3 dB 以上 | 高出基线至少 6 dB |

### 采集瀑布图串口日志

刷入带有 `v4-wf-5m` 标识的固件，在 **Spectrum Scan** 界面打开开发板串口监视器，波特率设为 **115200**。每约 0.5 秒输出一组 `[WF]` 日志，包含扫频范围、底噪、峰值、40 个通道的原始与平滑 RSSI，以及最新一行瀑布图的等级（0 为留黑、1 为点阵、2 为实心）。各通道从低频到高频排列。`rx_bw_khz` 和 `settle_us` 是当前档位的带宽配置与等待时间。`wf_floor_dbm` 是当行使用的基线，`wf_median=1` 表示使用当帧中位数。`shown_peak_mhz` 是屏幕当前显示的峰值频率，0 表示未显示峰值。

尽量保持同一中心频率和跨度，分别记录约 10 秒的安静、弱信号和雪花明显时的日志。复制完整的 `[WF]` 行，并注明板型和每段对应的现象。

## LoRa 接收

接收带宽固定为 125 kHz，可循环选择 SF7–SF12 的组合，编码率为 4/5 或 4/8，后者提供 SF7 和 SF12 两档。默认预设为 438.150、438.125、438.000 和 438.500 MHz。

平时屏幕显示实时 RSSI 和滚动历史。收到数据包后切换到载荷视图，显示包 RSSI 和 SNR；后续收到的包仍可更新该视图。载荷按字符显示，遇到 `::` 时仅显示其后的部分，长内容会截断。此视图没有完整的 APRS 或 Meshtastic 协议解析，也没有十六进制显示。

## PRG 按键和菜单

双击窗口为 400 ms。长按至少 1.2 秒后松开。

| 界面 | 单击 | 双击 | 长按 |
|---|---|---|---|
| 频谱扫描 | 按当前跨度移动中心频率，在 431–439 MHz 循环 | 打开主菜单 | 循环切换跨度，保留中心频率 |
| LoRa 接收（RSSI 历史） | 切换 SF/CR 组合 | 打开主菜单 | 切换到下一个预设 |
| LoRa 接收（载荷视图） | 返回 RSSI 历史 | 打开主菜单 | 返回 RSSI 历史 |
| 主菜单 | 移动选项 | 关闭菜单 | 确认 |

在 10、5、2 MHz 跨度下，单击分别将观察窗口向高频移动 1 MHz、500 kHz、250 kHz。中心频率或跨度改变时，瀑布历史和峰值保持会重新开始。

主菜单包含 `Spectrum Scan`、`LoRa Receiver`、`Freq Presets`、`Calib Battery` 和 `Power Off`。

- **频率预设**支持使用、编辑和删除，至少保留 1 项，最多 8 项。`Manual freq` 可直接设置接收频率。编辑时单击数字加 1，双击减 1，长按移到下一位；在保存位置单击确认、双击取消。固件将输入限制在 410–525 MHz，实际可用频率取决于硬件。
- **电池校准**使用万用表实测电压。单击以 0.05 V 步进调整目标值，长按保存校准系数，双击返回菜单。
- **休眠**可从菜单手动进入，也会在 10 分钟没有按键操作后触发。进入深度休眠后，短按 PRG 并松开即可唤醒，设备会重新启动并恢复已保存的设置。模式、扫描参数、接收设置、预设和电池校准保存在 NVS 中。

## 硬件与引脚映射

| 组件 | V2 | V3.2 |
|---|---|---|
| 主控 / LoRa | ESP32 + SX1278 / SX1276 | ESP32-S3 + SX1262 |
| SSD1306 OLED（128 × 64） | SDA 4、SCL 15、RST 16、VEXT 21 | SDA 17、SCL 18、RST 21、VEXT 36 |
| LoRa SPI | SCK 5、MISO 19、MOSI 27、NSS 18 | SCK 9、MISO 11、MOSI 10、NSS 8 |
| LoRa 控制 | RST 14、DIO0 26 | RST 12、BUSY 13、DIO1 14 |
| 电池采样 | GPIO37，默认换算倍率 4.90 | GPIO1，默认换算倍率 4.90，GPIO37 控制分压 |
| PRG 按键 | GPIO 0 | GPIO 0 |

V3 系列电池采样兼容两种分压控制电路。早期 V3 的 GPIO37 低电平启用，V3.2 高电平启用。固件分别采样两种状态，采用分压启用时的较高读数。旧版 V3 系列固件保存的电池校准系数基于旧采样设置，升级后会从默认倍率重新开始。需要微调时，可在 `Calib Battery` 中用万用表校准。

## 构建与发布

[GitHub Actions](https://github.com/krandu/LoRa_Scanner/actions/workflows/arduino-build.yml) 使用 Arduino CLI 和 [Espressif ESP32 Core](https://espressif.github.io/arduino-esp32/package_esp32_index.json) 2.0.17 编译 [LoRa_Scanner.ino](LoRa_Scanner/LoRa_Scanner.ino)。

| 固件 | Arduino 板型（FQBN） | 射频库 | Actions 工件 |
|---|---|---|---|
| V2 | `esp32:esp32:heltec_wifi_lora_32_V2` | Sandeep Mistry 的 `LoRa` | `LoRa_Scanner-firmware` |
| V3.2 | `esp32:esp32:heltec_wifi_lora_32_V3` | `RadioLib` 7.2.1 | `LoRa_Scanner-firmware-v3.2` |

两版共用 `Adafruit GFX Library` 和 `Adafruit SSD1306`。发布工作流验证两种芯片的镜像、写入地址和 NVS 边界，再把烧录页、清单及四段固件部署到 GitHub Pages。
