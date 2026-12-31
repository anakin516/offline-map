#pragma once

#include <Arduino.h>

#include <LovyanGFX.hpp>

/*
 * 中文点阵字体渲染 (8bpp 抗锯齿)
 * --------------------------------------------------------------
 * 字库由 tools/gen_font.py 扫描源码中实际用到的字符生成，
 * 8bpp 灰度 (alpha 0..255)，绘制时按 alpha 与背景色混合后写入画布。
 * 字号层级：14 小字 / 18 正文 / 24 标题。
 */
namespace uifont {

constexpr uint8_t SMALL = 14;
constexpr uint8_t BODY = 18;
constexpr uint8_t TITLE = 24;

/* 文本像素宽度 */
int width(const char* utf8, uint8_t size);

/* 标称行高 (与生成字号一致) */
int height(uint8_t size);

/* 在 (x, y) 以左上角为原点绘制一行 UTF-8 文本；bg 为文字区域底色 */
void draw(LGFX_Sprite& gfx, int x, int y, const char* utf8, uint16_t fg, uint16_t bg, uint8_t size);

/* 以 (cx, cy) 为墨迹中心绘制一行文本 */
void drawCenter(LGFX_Sprite& gfx, int cx, int cy, const char* utf8, uint16_t fg, uint16_t bg, uint8_t size);

/* 在 [x, maxW] 内绘制，超宽时按 UTF-8 字符边界截断并追加省略号 */
void drawClipped(LGFX_Sprite& gfx, int x, int y, int maxW, const char* utf8, uint16_t fg, uint16_t bg,
                 uint8_t size);

/* 行内裁剪到 maxW 像素以内（原地修改 buf，保持 UTF-8 完整） */
void clipUtf8(char* buf, size_t bufSize, int maxW, uint8_t size);

}  // namespace uifont
