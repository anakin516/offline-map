#include "battery.h"

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "board_pins.h"
#include "map_config.h"

namespace {

// ----- 参数（简化自终端工程 battery.cpp，按本板实测曲线） -----
constexpr uint32_t kSampleMs = 1000;
constexpr int kWarmupSamples = 3;            // 开机 3 次采样预热
constexpr float kPeakDecayMvPerS = 0.02f;    // 峰值缓慢回落
constexpr float kDroopDefaultMv = 200.0f;    // 无历史数据时的负载压降估计
constexpr float kDroopMinMv = 30.0f;
constexpr float kDroopMaxMv = 600.0f;
constexpr uint32_t kDroopSettleMs = 90000;   // 拔掉外部电源后 90s 冻结压降估计
constexpr float kFullMv = 4180.0f;           // 恒压充满判定
constexpr float kFullExitMv = 4100.0f;
constexpr int kFullHoldS = 30;
// V0.6 无电池/纯 USB 供电判定（滞回 + 连续确认，替代原 4.16 V 单阈值抖动）：
//   外接电源、从未见过 CHRG 低（无飞线/无电池）时：
//   端电压 >= kUnbatEnterMv 连续 kUnbatConfirmS 次 -> 锁定“读数不可信”(EXT_POWER，不显示百分比)
//   锁定后必须端电压 < kUnbatExitMv 连续 kUnbatConfirmS 次才解除（回到 EXT_BATTERY）
//   4.05..4.10 V 滞回带内保持原判定，不来回切。
constexpr float kUnbatEnterMv = 4100.0f;
constexpr float kUnbatExitMv = 4050.0f;
constexpr int kUnbatConfirmS = 3;

struct VpPoint {
  int mv;
  int pct;
};
// 锂电池静置电压曲线（4.18V=100%，3.30V=0%）
const VpPoint kCurve[] = {
    {4180, 100}, {4120, 96}, {4060, 90}, {4000, 82}, {3950, 75}, {3900, 67},
    {3850, 59},  {3800, 51}, {3750, 43}, {3700, 34}, {3650, 25}, {3600, 16},
    {3550, 10},  {3500, 6},  {3450, 3},  {3400, 1},  {3300, 0},
};

int mvToPct(int mv) {
  const int n = static_cast<int>(sizeof(kCurve) / sizeof(kCurve[0]));
  if (mv >= kCurve[0].mv) return 100;
  if (mv <= kCurve[n - 1].mv) return 0;
  for (int i = 0; i + 1 < n; ++i) {
    const int hiMv = kCurve[i].mv, hiPct = kCurve[i].pct;
    const int loMv = kCurve[i + 1].mv, loPct = kCurve[i + 1].pct;
    if (mv <= hiMv && mv >= loMv) {
      return loPct + (mv - loMv) * (hiPct - loPct) / (hiMv - loMv);
    }
  }
  return 0;
}

uint32_t g_lastSampleMs = 0;
bool g_ready = false;
int g_validCnt = 0;
float g_vFast = 0.0f;      // 平滑端电压 (mV)
float g_vPeak = 0.0f;      // 峰值保持后的端电压 (mV)
float g_effSlow = 0.0f;    // 有效电压慢速 EMA (mV)
float g_vAnchor = 0.0f;    // 外接电源时的锚点
float g_droopMv = kDroopDefaultMv;
bool g_hadExt = false;
bool g_extLost = false;
bool g_droopFrozen = false;
uint32_t g_extLostMs = 0;
int g_pct = -1;

bool g_hwLow = false;       // CHRG 飞线为低（正在充电）
bool g_usbHost = false;     // USB 主机枚举（接电脑/数据口）
bool g_extPower = false;    // 外接电源（CHRG 低或 USB 主机）
bool g_everCharged = false; // 本次外接阶段见过 CHRG 低
bool g_full = false;
int g_fullCnt = 0;
battery::Mode g_mode = battery::Mode::AUTO;  // 用户设置：自动 / 无电池(纯USB)
bool g_untrusted = false;   // 已锁定“读数不可信（无电池/纯USB 拉高读数）”-> EXT_POWER
int g_untrustedOnCnt = 0;   // 连续满足进入条件的采样次数
int g_untrustedOffCnt = 0;  // 连续满足退出条件的采样次数
BatState g_state = BatState::INIT;
bool g_haveLoggedState = false;
BatState g_loggedState = BatState::INIT;
bool g_loggedRawInvalid = false;
float g_lastPinMv = 0.0f;
float g_lastBatMv = 0.0f;

bool usbHostPlugged() {
#if defined(ARDUINO_USB_CDC_ON_BOOT) && defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 1)
  return Serial.isPlugged();
#else
  return false;
#endif
}

const char* tagOf(BatState s) {
  switch (s) {
    case BatState::INIT: return "init";
    case BatState::DISCHARGING: return "dis";
    case BatState::CHARGING: return "chg";
    case BatState::FULL: return "full";
    case BatState::EXT_POWER: return "ext";
    case BatState::EXT_BATTERY: return "extbat";
    case BatState::NO_BATTERY: return "none";
    default: return "?";
  }
}

void logStateIfChanged(uint32_t now) {
  if (g_haveLoggedState && g_state == g_loggedState) return;
  APPLOG("[BAT] 状态 %s -> %s (端电压 %.2fV 有效 %.2fV 电量 %d%% 外接=%d CHRG=%d)\n",
         tagOf(g_loggedState), tagOf(g_state), static_cast<double>(g_vFast / 1000.0f),
         static_cast<double>((g_effSlow > 0 ? g_effSlow : g_vPeak) / 1000.0f), g_pct,
         g_extPower ? 1 : 0, g_hwLow ? 1 : 0);
  g_haveLoggedState = true;
  g_loggedState = g_state;
  (void)now;
}

void resetFilters() {
  g_ready = false;
  g_validCnt = 0;
  g_vFast = 0.0f;
  g_vPeak = 0.0f;
  g_effSlow = 0.0f;
  g_vAnchor = 0.0f;
  g_droopMv = kDroopDefaultMv;
  g_hadExt = false;
  g_extLost = false;
  g_droopFrozen = false;
  g_extLostMs = 0;
  g_pct = -1;
  g_full = false;
  g_fullCnt = 0;
}

void sample(uint32_t now) {
  // 16 次采样去极值平均（抑制 ADC 尖峰；耗时约 1ms，不阻塞 UI）
  int sum = 0;
  int n = 0;
  int vmin = 1000000;
  int vmax = -1;
  for (int i = 0; i < 16; ++i) {
    const int v = static_cast<int>(analogReadMilliVolts(PIN_BAT_ADC));
    if (v < vmin) vmin = v;
    if (v > vmax) vmax = v;
    sum += v;
    n++;
  }
  const float pinMv = static_cast<float>(sum - vmin - vmax) / static_cast<float>(n - 2);
  const float batMv = pinMv * BAT_ADC_DIVIDER;
  g_lastPinMv = pinMv;
  g_lastBatMv = batMv;

  g_hwLow = (digitalRead(PIN_CHG_DETECT) == LOW);
  g_usbHost = usbHostPlugged();
  g_extPower = g_hwLow || g_usbHost;

  const bool rawOk = (pinMv > 200.0f && batMv >= 2500.0f && batMv <= 5000.0f);
  if (!rawOk) {
    if (!g_loggedRawInvalid) {
      g_loggedRawInvalid = true;
      APPLOG("[BAT] 无效读数/无电池: 引脚 %.0fmV 折算 %.0fmV (外接=%d CHRG=%d)\n",
             static_cast<double>(pinMv), static_cast<double>(batMv), g_extPower ? 1 : 0,
             g_hwLow ? 1 : 0);
    }
    resetFilters();
    g_everCharged = false;
    g_state = (g_mode == battery::Mode::NO_BATTERY || g_extPower) ? BatState::EXT_POWER : BatState::NO_BATTERY;
    logStateIfChanged(now);
    return;
  }
  g_loggedRawInvalid = false;

  // 平滑 + 峰值保持（缓慢回落，跟随放电）
  if (g_vFast <= 0.0f) {
    g_vFast = batMv;
    g_vPeak = batMv;
  } else {
    g_vFast += (batMv - g_vFast) * 0.35f;
  }
  if (g_vFast > g_vPeak) {
    g_vPeak = g_vFast;
  } else {
    const float gap = g_vPeak - g_vFast;
    float decay = kPeakDecayMvPerS;
    if (gap > 80.0f) decay = 0.25f;
    else if (gap > 30.0f) decay = 0.08f;
    g_vPeak -= decay;
    if (g_vPeak < g_vFast) g_vPeak = g_vFast;
  }

  // 简化负载压降补偿：外接电源时记录真实静置电压锚点；拔出后 90s 内估计并冻结
  if (g_extPower) {
    if (g_vAnchor <= 0.0f) g_vAnchor = g_vPeak;
    else if (g_vPeak > g_vAnchor) g_vAnchor += (g_vPeak - g_vAnchor) * 0.05f;
    g_hadExt = true;
    g_extLost = false;
    g_droopFrozen = false;
  } else {
    if (g_hadExt && !g_extLost) {
      g_extLost = true;
      g_extLostMs = now;
    }
    if (g_hadExt && g_extLost && !g_droopFrozen) {
      float target = g_vAnchor - g_vPeak;
      if (target < kDroopMinMv) target = kDroopMinMv;
      if (target > kDroopMaxMv) target = kDroopMaxMv;
      const float alpha = ((now - g_extLostMs) < 60000UL) ? 0.05f : 0.02f;
      g_droopMv += (target - g_droopMv) * alpha;
      if ((now - g_extLostMs) > kDroopSettleMs) g_droopFrozen = true;
    }
  }

  const float eff = g_extPower ? g_vPeak : (g_vPeak + g_droopMv);
  if (g_effSlow <= 0.0f) g_effSlow = eff;
  else g_effSlow += (eff - g_effSlow) * 0.02f;

  // ---- V0.6: battery presence / reading-trust decision (hysteresis + 3 s confirm) ----
  if (g_hwLow) g_everCharged = true;

  if (g_mode == battery::Mode::NO_BATTERY) {
    // 无电池（纯 USB/充电器）：强制外接电源，不编造百分比
    g_untrusted = true;
  } else if (!g_extPower || g_hwLow || g_everCharged) {
    // 有真实外接事件（USB 主机枚举 / CHRG 低 / 曾充电）或已无外接：不处于“读数不可信”
    if (g_untrusted) {
      APPLOG("[BAT] 读数不可信判定解除（外接=%d CHRG=%d 曾充电=%d）\n", g_extPower ? 1 : 0, g_hwLow ? 1 : 0,
             g_everCharged ? 1 : 0);
    }
    g_untrusted = false;
    g_untrustedOnCnt = 0;
    g_untrustedOffCnt = 0;
  } else {
    // 外接电源但从未见 CHRG 低：>=4.10V 连续 3 s 进入；<4.05V 连续 3 s 才退出
    if (g_vFast >= kUnbatEnterMv) {
      g_untrustedOffCnt = 0;
      if (g_untrustedOnCnt < 1000) g_untrustedOnCnt++;
      if (!g_untrusted && g_untrustedOnCnt >= kUnbatConfirmS) {
        g_untrusted = true;
        APPLOG("[BAT] 判定读数不可信（无电池/纯USB供电）: 端电压 %.2fV >= %.2fV 连续 %d s -> EXT_POWER，不显示百分比\n",
               static_cast<double>(g_vFast / 1000.0f), static_cast<double>(kUnbatEnterMv / 1000.0f),
               kUnbatConfirmS);
      }
    } else if (g_vFast < kUnbatExitMv) {
      g_untrustedOnCnt = 0;
      if (g_untrustedOffCnt < 1000) g_untrustedOffCnt++;
      if (g_untrusted && g_untrustedOffCnt >= kUnbatConfirmS) {
        g_untrusted = false;
        APPLOG("[BAT] 端电压 %.2fV < %.2fV 连续 %d s -> 解除不可信判定（恢复电量显示）\n",
               static_cast<double>(g_vFast / 1000.0f), static_cast<double>(kUnbatExitMv / 1000.0f),
               kUnbatConfirmS);
      }
    } else {
      // 4.05..4.10 V 滞回带：保持当前判定，不来回切
      g_untrustedOnCnt = 0;
      g_untrustedOffCnt = 0;
    }
  }

  // ---- battery percentage (not computed / not shown in NO_BATTERY mode) ----
  if (g_mode != battery::Mode::NO_BATTERY) {
    // 预热 3 次后给出初始电量
    if (!g_ready) {
      g_validCnt++;
      if (g_validCnt >= kWarmupSamples) {
        g_ready = true;
        g_pct = mvToPct(static_cast<int>(g_effSlow + 0.5f));
        APPLOG("[BAT] 检测到电池: 端电压 %.2fV, 有效 %.2fV (压降补偿 %.0fmV), 初始约 %d%% (外接=%d 充电=%d)\n",
               static_cast<double>(batMv / 1000.0f), static_cast<double>(g_effSlow / 1000.0f),
               static_cast<double>(g_droopMv), g_pct, g_extPower ? 1 : 0, g_hwLow ? 1 : 0);
      }
    } else {
      const int target = mvToPct(static_cast<int>(g_effSlow + 0.5f));
      if (target != g_pct) {
        // 仅放电时只降不升（抑制噪声）；外接电源/充电时允许上升
        const bool allow = (target < g_pct) || g_extPower || g_hwLow;
        if (allow) {
          const int old = g_pct;
          g_pct = target;
          APPLOG("[BAT] 电量 %d%% -> %d%% (端电压 %.2fV 有效 %.2fV 压降 %.0fmV 外接=%d 充电=%d)\n", old, g_pct,
                 static_cast<double>(g_vFast / 1000.0f), static_cast<double>(g_effSlow / 1000.0f),
                 static_cast<double>(g_droopMv), g_extPower ? 1 : 0, g_hwLow ? 1 : 0);
        }
      }
    }

    // 充电/满电判定（仅在真实 CHRG 飞线存在时提前确认过充电）
    if (!g_extPower) {
      g_everCharged = false;
      g_full = false;
      g_fullCnt = 0;
    } else {
      if (!g_full) {
        if (g_everCharged && g_pct >= 100 && g_vFast >= kFullMv) {
          g_fullCnt++;
          if (g_fullCnt >= kFullHoldS) {
            g_full = true;
            APPLOG("[BAT] 判定已充满: 电量 100%%, 端电压 %.2fV 持续 >= %.2fV %ds\n",
                   static_cast<double>(g_vFast / 1000.0f), static_cast<double>(kFullMv / 1000.0f),
                   kFullHoldS);
          }
        } else {
          g_fullCnt = 0;
        }
      } else if (g_pct < 100 || g_vFast < kFullExitMv) {
        g_full = false;
        g_fullCnt = 0;
        APPLOG("[BAT] 满电状态取消 (电量 %d%%, 端电压 %.2fV)\n", g_pct,
               static_cast<double>(g_vFast / 1000.0f));
      }
    }
  } else {
    g_ready = false;
    g_validCnt = 0;
    g_pct = -1;
    g_full = false;
    g_fullCnt = 0;
  }

  BatState next;
  if (g_mode == battery::Mode::NO_BATTERY) {
    next = BatState::EXT_POWER;
  } else if (g_untrusted) {
    next = BatState::EXT_POWER;
  } else if (!g_ready) {
    next = BatState::INIT;
  } else if (g_hwLow) {
    next = BatState::CHARGING;
  } else if (g_extPower && g_everCharged && g_full) {
    next = BatState::FULL;
  } else if (g_extPower) {
    next = BatState::EXT_BATTERY;
  } else {
    next = BatState::DISCHARGING;
  }
  g_state = next;
  logStateIfChanged(now);
}

}  // namespace

namespace battery {

void begin() {
  pinMode(PIN_BAT_ADC, INPUT);
  analogReadResolution(12);
  (void)analogReadMilliVolts(PIN_BAT_ADC);  // 预热一次
  pinMode(PIN_CHG_DETECT, INPUT_PULLUP);    // 未接飞线时上拉为高
  // V0.6: load persisted battery mode (offline_map/bat_mode: 0=auto 1=no battery)
  {
    Preferences prefs;
    if (prefs.begin(mapcfg::kNvsNamespace, true)) {
      g_mode = (prefs.getUChar("bat_mode", 0) == 1) ? battery::Mode::NO_BATTERY : battery::Mode::AUTO;
      prefs.end();
    }
  }
  g_untrusted = (g_mode == battery::Mode::NO_BATTERY);
  g_untrustedOnCnt = 0;
  g_untrustedOffCnt = 0;
  g_lastSampleMs = 0;
  g_haveLoggedState = false;
  g_loggedRawInvalid = false;
  g_everCharged = false;
  g_full = false;
  g_fullCnt = 0;
  g_state = BatState::INIT;
  resetFilters();
  APPLOG("[BAT] 电池模式=%s (%s)\n", modeName(),
         g_mode == battery::Mode::NO_BATTERY ? "强制外接电源，不显示百分比" : "自动检测（滞回 4.10/4.05V + 连续 3s）");
  APPLOG("[BAT] 采样 GPIO%d 分压 x%.2f 曲线 4.18V=100%% / 3.30V=0%%；CHRG 检测 GPIO%d（可选飞线，低=充电）\n",
         PIN_BAT_ADC, static_cast<double>(BAT_ADC_DIVIDER), PIN_CHG_DETECT);
}

void loop(uint32_t now) {
  if (g_lastSampleMs != 0 && (now - g_lastSampleMs) < kSampleMs) return;
  g_lastSampleMs = now;
  sample(now);
}

void setMode(Mode m) {
  if (m == g_mode) return;
  g_mode = m;
  Preferences prefs;
  if (prefs.begin(mapcfg::kNvsNamespace, false)) {
    prefs.putUChar("bat_mode", m == Mode::NO_BATTERY ? 1 : 0);
    prefs.end();
  }
  if (m == Mode::NO_BATTERY) {
    g_untrusted = true;
    g_ready = false;
    g_pct = -1;
    g_full = false;
    g_fullCnt = 0;
  } else {
    g_untrusted = false;
    g_untrustedOnCnt = 0;
    g_untrustedOffCnt = 0;
    resetFilters();
  }
  // apply immediately so the UI reflects the change without waiting for the next sample
  if (m == Mode::NO_BATTERY) {
    if (g_state != BatState::EXT_POWER) {
      g_state = BatState::EXT_POWER;
      g_loggedState = BatState::EXT_POWER;
      g_haveLoggedState = true;
    }
  }
  APPLOG("[BAT] 模式=%s (%s)\n", modeName(),
         m == Mode::NO_BATTERY ? "强制外接电源，不显示百分比" : "自动检测（滞回 4.10/4.05V + 连续 3s）");
}

Mode mode() { return g_mode; }
const char* modeName() { return g_mode == Mode::NO_BATTERY ? "nobat" : "auto"; }

bool valid() { return g_ready && g_pct >= 0 && g_state != BatState::EXT_POWER && g_state != BatState::NO_BATTERY; }

int percent() {
  if (!valid()) return -1;
  return g_pct;
}

float voltage() {
  if (g_vPeak <= 0.0f) return 0.0f;
  const float eff = g_extPower ? g_vPeak : (g_vPeak + g_droopMv);
  return eff / 1000.0f;
}

float rawVoltage() { return g_lastBatMv / 1000.0f; }

BatState state() { return g_state; }
const char* stateTag() { return tagOf(g_state); }
bool charging() { return g_state == BatState::CHARGING; }
bool full() { return g_state == BatState::FULL; }
bool external() { return g_state == BatState::EXT_POWER || g_state == BatState::EXT_BATTERY || g_hwLow; }

void topLabel(char* out, size_t n) {
  if (!out || n == 0) return;
  switch (g_state) {
    case BatState::INIT:
      snprintf(out, n, "--");
      break;
    case BatState::DISCHARGING:
      snprintf(out, n, "%d%%", g_pct);
      break;
    case BatState::CHARGING:
      if (g_pct >= 0) snprintf(out, n, "充电%d%%", g_pct);
      else snprintf(out, n, "充电中");
      break;
    case BatState::FULL:
      snprintf(out, n, "已充满");
      break;
    case BatState::EXT_POWER:
      snprintf(out, n, "外接电源");
      break;
    case BatState::EXT_BATTERY:
      snprintf(out, n, "外接%d%%", g_pct);
      break;
    case BatState::NO_BATTERY:
      snprintf(out, n, "无电池");
      break;
    default:
      snprintf(out, n, "--");
      break;
  }
}

void detailLabel(char* out, size_t n) {
  if (!out || n == 0) return;
  const double v = static_cast<double>(voltage());
  switch (g_state) {
    case BatState::INIT:
      snprintf(out, n, "检测中…");
      break;
    case BatState::DISCHARGING:
      snprintf(out, n, "%.2fV %d%%", v, g_pct);
      break;
    case BatState::CHARGING:
      snprintf(out, n, "充电中 %.2fV %d%%", v, g_pct);
      break;
    case BatState::FULL:
      snprintf(out, n, "已充满 %.2fV", v);
      break;
    case BatState::EXT_POWER:
      snprintf(out, n, "外接电源 %.2fV", static_cast<double>(rawVoltage()));
      break;
    case BatState::EXT_BATTERY:
      snprintf(out, n, "外接 %.2fV %d%%", v, g_pct);
      break;
    case BatState::NO_BATTERY:
      snprintf(out, n, "无电池");
      break;
    default:
      snprintf(out, n, "--");
      break;
  }
}

void logLine(char* out, size_t n) {
  if (!out || n == 0) return;
  snprintf(out, n, "%.2fV/%d%%/%s", static_cast<double>(voltage()), percent(), stateTag());
}

}  // namespace battery
