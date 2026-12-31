#pragma once

#include <stddef.h>
#include <stdint.h>

/*
 * 电池电量检测（LCDWIKI ES3C40P，与终端工程同一硬件基线）
 * ------------------------------------------------------------------
 *  BAT+ -- R14 200K --+-- R15 200K -- GND，中点 BAT_ADC -> GPIO9，分压 x2.0。
 *  可选：TP4054 CHRG 飞线 -> GPIO2（低电平=正在充电；INPUT_PULLUP 未接线读高）。
 *  USB 主机连接通过 Serial.isPlugged() 判断（接电脑/充电宝数据口时外接电源在位）。
 *
 *  简化自终端工程 battery.cpp：
 *   - 1s 采样周期，每次 16 次去极值平均（analogReadMilliVolts）；
 *   - 开机预热 3 次采样（约 3s）后才给出电量；
 *   - 峰值保持 + 缓慢回落，抑制负载瞬态跌落；
 *   - 锂电池静置电压曲线：4.18V=100%，3.30V=0%；
 *   - 简化负载压降补偿：外接电源时记录锚点，拔出后估计压降并冻结；
 *   - 数据不可信（无电池/纯 USB 供电读数恒满且未见过 CHRG）→ 显示“外接电源”，
 *     不编造百分比。
 */
enum class BatState : uint8_t {
  INIT = 0,        // 预热中
  DISCHARGING,     // 电池供电
  CHARGING,        // 检测到 CHRG 低（或外接电源 + 有效电池且未满）
  FULL,            // 充电充满
  EXT_POWER,       // 外接电源，无可信电量（不显示百分比）
  EXT_BATTERY,     // 外接电源，电池读数可信
  NO_BATTERY,      // 无电池且无外接电源
};

namespace battery {

// V0.6: battery presence mode (persisted in NVS offline_map/bat_mode)
//   AUTO       normal detection (hysteresis + 3 s confirmation around the
//              "stuck near full" band: >= 4.10 V latches EXT_POWER, < 4.05 V
//              for 3 s releases it)
//   NO_BATTERY pure USB-C / charger supply without a battery: force
//              EXT_POWER (top bar "外接电源"), never show a percentage even if
//              the USB port is not enumerated as a host and CHRG is unwired.
enum class Mode : uint8_t {
  AUTO = 0,
  NO_BATTERY = 1,
};

void begin();
void loop(uint32_t now);  // 在 UI 主循环中每轮调用，内部 1s 节流

void setMode(Mode m);   // persists to NVS and applies immediately
Mode mode();
const char* modeName(); // "auto" / "nobat"

bool valid();
int percent();          // 0..100，不可信返回 -1
float voltage();        // 有效端电压 V（压降补偿后），无效返回 0
float rawVoltage();     // 原始端电压 V
BatState state();
const char* stateTag(); // 日志用 ASCII 标记：init/dis/chg/full/ext/extbat/none
bool charging();
bool full();
bool external();

// 顶栏中文标签（如 "85%" / "外接85%" / "充电中" / "已充满" / "外接电源" / "无电池" / "--"）
void topLabel(char* out, size_t n);
// 设置页调试用标签（含电压）
void detailLabel(char* out, size_t n);
// 心跳日志用一行摘要（如 "3.98V/85%/dis"）
void logLine(char* out, size_t n);

}  // namespace battery
