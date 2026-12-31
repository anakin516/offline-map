# Offline Map V0.8.0

面向 ESP32-S3 N16R8 的离线栅格地图浏览器。工程包含中文触控界面、XYZ PNG 瓦片读取、PSRAM 瓦片缓存、GPS/NMEA 定位输入、GPX 轨迹记录、航点与直线导航，以及 V0.8.0 的 Course Up / North Up 地图方向切换。

本仓库是 V0.8.0 的公开清理版，只包含源码、辅助工具、文档和重新编译的 app 固件，不包含旧版本快照、构建/串口日志、构建缓存或任何地图瓦片数据。

## 公开版说明

与私人版相比，内部标识已统一改为中性名称，并且不再兼容旧数据：

- NVS namespace 改为 `offline_map`；启动后不会读取旧 namespace 中的设置。
- 地图包格式串改为 `offline-xyz-png-v1`；旧格式的 `map.json` 会被固件拒绝加载。
- 板端 BLE 广播名改为 `OfflineMap`；手机网页工具会按该名称前缀过滤设备。
- GPX creator 改为 `Offline Map`，扩展命名空间改为 `xmlns:om="http://offline-map.local/gpx/1"`；旧版自定义 GPX 扩展不再被解析。

界面文案、源码注释、工具脚本、打包脚本和固件二进制均已同步清理，不包含呼号、个人 Wi-Fi、内网地址、本机路径或账号凭据。

## 硬件与引脚

- 主控：ESP32-S3 N16R8（16 MB Flash，8 MB OPI PSRAM）
- 屏幕：LCDWIKI ES3C40P 4.0 英寸，ST7796S，480×320 横屏，SPI2 80 MHz
- 触摸：FT6336U，I2C 地址 `0x38`
- TF 卡：SDMMC 4-bit，挂载点 `/sdcard`
- GPS UART：默认 RX GPIO21，3.3 V TTL，默认波特率 9600
- GPS PPS：GPIO14，上升沿中断
- 电池检测：GPIO9 ADC（分压比 2.0），可选 GPIO2 充电状态输入

详细引脚见 `include/board_pins.h`，板级显示配置见 `src/board_lgfx.hpp`。

## 主要功能

- 离线地图：标准 XYZ 256×256 PNG 瓦片、Web Mercator、TF 卡目录扫描、18 槽 PSRAM LRU 缓存、缺片/坏图占位。
- 触控浏览：拖动、缩放、复位、中心与缩放持久化，6 个底部标签页（地图 / 图层 / 轨迹 / 航点 / 收藏 / 设置）。
- GPS 输入：UART NMEA 0183 GGA/RMC、BLE GATT notify / Nordic UART Service、明确标注的 SIM 台架模式；支持 PHONE / GNSS / AUTO 定位源策略。
- GPS 仪表与 PPS：定位质量、来源、速度、航向、海拔、卫星数、HDOP、UTC 时间、PPS 锁定时钟统计。
- 轨迹：流式写入 GPX 1.1，分段、采样、跳点抑制、历史轨迹读取与统计。
- 航点：地图长按保存、分类、备注、列表管理、`/sdcard/waypoints/waypoints.json` 持久化与损坏文件保护。
- 直线导航：Haversine 距离、初始方位、GPS 航向、到达半径、到达判定与目标恢复；地图上绘制当前位置到目标的参考虚线。
- 地图方向：V0.8.0 支持 North Up / Course Up，含航向平滑、低速防抖、失锁回北与旋转瓦片合成。
- 电量与蓝牙：顶栏电量状态、NVS 保存的电池模式与 BLE 设备地址、开机自动重连。

版本变更摘要见 `VERSION.txt`。

## 目录结构

```text
offline-map/
├─ firmware/
│  └─ Offline_Map_V0.8.0_app0.bin   # 脱敏源码重编的 app 固件
├─ include/
│  ├─ board_pins.h
│  └─ map_config.h
├─ src/
│  ├─ fonts/                        # 由 tools/gen_font.py 生成的点阵子集
│  └─ *.cpp / *.h / *.hpp
├─ tools/                           # 字库、地图包、校验、网页与主机测试工具
├─ web/                             # 手机 GPS → BLE NMEA 网页工具
├─ packaging/                       # TF 卡部署说明模板
├─ map.json.example                 # 地图包配置示例
├─ platformio.ini
├─ THIRD_PARTY_NOTICES.md
├─ VERSION.txt
└─ README.md
```

## 固件

- 文件：`firmware/Offline_Map_V0.8.0_app0.bin`
- 目标：ESP32-S3 N16R8，app-only 镜像
- 写入偏移：`0x10000`（仅 app0）
- 不要执行整片擦除，不要覆盖 bootloader、分区表、NVS 或其他 app 槽
- 本仓库只提供 app 固件；刷写工具和参数请按自身板卡与现有分区布局确认

## 构建

环境要求：

- PlatformIO Core（首次构建会按 `platformio.ini` 下载 Espressif 32 平台与库依赖）
- Python 3（仅在地图工具、字库生成或测试脚本中使用）
- Pillow（仅重新生成字库时需要）

在工程根目录执行：

```bash
# 仅在修改了界面中文/全角字符或字库缺失时执行
python tools/gen_font.py

# 编译固件
pio run -e esp32-s3
```

字库生成脚本默认使用 Windows 系统字体 `msyhbd.ttc`，并扫描 `src/` 与 `include/` 中出现的非 ASCII 字符。若在其他系统构建或要更换为可再分发的字体，请修改 `tools/gen_font.py` 中的字体路径后重新生成。

编译产物位于 `.pio/build/esp32-s3/firmware.bin`。发布时应复制为 `firmware/Offline_Map_V0.8.0_app0.bin`，并记录大小与 SHA-256。

`platformio.ini` 通过 `tools/pio_prefix_map.py` 自动将 PlatformIO 核心目录映射为 `platformio` 前缀，避免把本机用户目录写入固件中的断言路径。

## 离线地图包

本仓库**不包含地图瓦片**。固件固定读取：

```text
<TF 卡>/maps/shijiazhuang/map.json
<TF 卡>/maps/shijiazhuang/osm/{z}/{x}/{y}.png
```

地图包必须满足：

- `map.json` 的 `format` 为 `offline-xyz-png-v1`
- 标准 XYZ 目录结构，Web Mercator（EPSG:3857）
- PNG 瓦片，尺寸 256×256，单张不超过 512 KB
- `layers` 至少包含一个活动图层，路径为相对包目录的 `osm`
- `attribution`、`license` 与数据实际来源一致；正式 OSM 数据必须保留 `© OpenStreetMap contributors` 与 ODbL 1.0 说明

最小配置示例见 `map.json.example`。

### 生成与校验

从离线 XYZ PNG 目录生成：

```powershell
python tools/build_offline_pack.py `
  --source-xyz .\tiles_xyz `
  --output .\map_pack_out `
  --data-kind osm_offline_render `
  --name "My Offline Map" `
  --name-short "My Map" `
  --provider "<离线数据/渲染器来源>" `
  --attribution "© OpenStreetMap contributors (ODbL 1.0)" `
  --attribution-short "© OpenStreetMap contributors" `
  --license "<数据与样式许可>"

python tools/validate_pack.py --pack-root .\map_pack_out
```

从离线 PNG MBTiles 生成：

```powershell
python tools/build_offline_pack.py `
  --mbtiles .\tiles.mbtiles `
  --output .\map_pack_out `
  --data-kind licensed_raster `
  --name "My Licensed Offline Map" `
  --name-short "My Map" `
  --provider "<授权方>" `
  --attribution "<署名要求>" `
  --attribution-short "<短署名>" `
  --license "<许可与限制>"

python tools/validate_pack.py --pack-root .\map_pack_out
```

生成合成 DEMO 测试包（仅用于界面与缓存测试，不是 OSM 数据）：

```powershell
python tools/build_demo_pack.py --output .\map_pack
python tools/validate_pack.py --pack-root .\map_pack
```

请勿批量抓取 OpenStreetMap 公共瓦片服务器。若使用 OSM 数据或自行离线渲染，请遵守 ODbL 1.0、署名与样式许可要求。

## 手机 GPS → BLE NMEA

1. 在固件中进入 GPS 配置页，选择蓝牙输入源或扫描 BLE NMEA 桥。
2. 用安卓 Chrome 打开 `web/index.html`（同目录的 `web/phone_gps_ble.html` 为备用副本）。
3. 点击连接 `OfflineMap`，授权蓝牙与定位权限后开始发送。

Web Bluetooth 需要安全上下文；直接离线打开本地文件时，如浏览器限制蓝牙 API，请通过 `localhost` 或 HTTPS 静态服务托管该页面。板端 GATT 服务使用 Nordic UART Service UUID：

- Service：`6e400001-b5a3-f393-e0a9-e50e24dcca9e`
- RX：`6e400002-b5a3-f393-e0a9-e50e24dcca9e`
- TX：`6e400003-b5a3-f393-e0a9-e50e24dcca9e`

网页每秒将手机定位封装为标准 NMEA 0183 GGA/RMC 文本写入 RX 特征值。

## 运行数据与持久化

TF 卡：

- 地图包：`/sdcard/maps/shijiazhuang/`
- 轨迹：`/sdcard/tracks/YYYYMMDD_NNN.gpx`（写入中为 `.gpx.part`）
- 航点：`/sdcard/waypoints/waypoints.json`

NVS：

- 地图视图、定位模式、电池模式、GPS 源、蓝牙设备地址、导航目标、到达半径与地图方向等均保存在 `offline_map` namespace。

## 辅助工具

- `tools/gen_font.py`：扫描源码并按 14/18/24 px 生成中文字库子集
- `tools/build_offline_pack.py`：从 XYZ 目录或 PNG MBTiles 生成 `offline-xyz-png-v1` 地图包
- `tools/build_demo_pack.py`：生成合成 DEMO 包
- `tools/validate_pack.py`：校验格式、区域、署名、PNG 尺寸与覆盖
- `tools/finalize_formal_pack.py`、`tools/render_osm_pack.py`、`tools/extract_osm_features.py`：OSM 离线渲染/整理流程示例
- `tools/simulate_cache.py`：瓦片缓存预算模拟
- `tools/test_map_math.py`：地图数学参考测试
- `tools/host_test_*.cpp`：地图变换、轨迹、航点/导航与定位管理器主机测试

## 已知限制

- 当前只绘制 `layers` 中第一个活动图层，不支持多图层混合、矢量瓦片或 MBTiles 直读。
- 瓦片读取、PNG 解码和旋转合成主要在 UI 主循环中同步执行；极慢存储或超复杂 PNG 可能导致拖动掉帧。
- Course Up 模式需要分配额外的 PSRAM 旋转图层；分配失败时会自动回退 North Up。
- GPS 输入依赖标准 NMEA 0183；不解析私有电台协议，也不实现配对码/加密绑定。
- 旧私人版的地图包、NVS 设置及自定义 GPX 扩展与本公开版不兼容，请按新标识重新生成。

## 许可与第三方组件

第三方组件与数据许可说明见 `THIRD_PARTY_NOTICES.md`。分发固件或地图包时，请同时保留相关署名与许可文本。
