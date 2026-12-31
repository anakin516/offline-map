#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Offline Map - 中文点阵字库生成器
---------------------------------------------------------------
扫描 src/ 与 include/ 下所有 .cpp/.h/.hpp 中实际用到的非 ASCII 字符，
用 Windows 微软雅黑粗体 (msyhbd.ttc) 渲染为 8bpp 抗锯齿灰度点阵，
输出到 src/fonts/。

- 中文与英文/数字使用同一字体，基线天然一致，无需基线修正。
- 只包含源码中实际用到的字符 + 少量补充标点，不引入整字体文件。
- 表项按码点升序排列，渲染端使用二分查找。

用法:
    python tools/gen_font.py                 # 生成全部字号
    python tools/gen_font.py --sizes 14 18 24

依赖: pillow
"""
import argparse
import os
import sys
from collections import OrderedDict

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    print("[错误] 需要 Pillow: python -m pip install pillow")
    sys.exit(1)

# ---------------------------------------------------------------- 配置
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_DIRS = [os.path.join(ROOT, "src"), os.path.join(ROOT, "include")]
OUT_DIR = os.path.join(ROOT, "src", "fonts")
FONT_PATH = r"C:\Windows\Fonts\msyhbd.ttc"
FONT_FALLBACK = r"C:\Windows\Fonts\msyh.ttc"
FONT_INDEX = 0
ASCII_RANGE = range(0x20, 0x7F)

# 界面常用但源码里可能未出现的补充字符（版权符号、标点、方向符号等）
EXTRA = (
    "©®·—…、。，；：？！“”‘’（）《》【】「」『』"
    "±°%‰→←↑↓√×÷•｜～"
    "零一二三四五六七八九十百千万亿"
)


def collect_chars():
    """扫描源码收集用到的非 ASCII 字符"""
    chars = OrderedDict()
    for d in SRC_DIRS:
        if not os.path.isdir(d):
            continue
        for dirpath, _dirs, files in os.walk(d):
            if os.sep + "fonts" in dirpath:
                continue
            for fn in files:
                if not fn.endswith((".cpp", ".h", ".hpp", ".c")):
                    continue
                path = os.path.join(dirpath, fn)
                try:
                    with open(path, "r", encoding="utf-8") as fp:
                        text = fp.read()
                except UnicodeDecodeError:
                    continue
                for ch in text:
                    if ord(ch) >= 0x80 and ch not in chars:
                        chars[ch] = True
    for ch in EXTRA:
        if ord(ch) >= 0x80 and ch not in chars:
            chars[ch] = True
    out = sorted(chars.keys())
    print("[扫描] 源码中使用到的汉字/全角符号: %d 个" % len(out))
    return out


def render_glyph(font, ch):
    """返回 (bitmap_bytes, w, h, xoff, yoff, adv)，8bpp 灰度 alpha。"""
    try:
        bbox = font.getbbox(ch)
        adv = int(round(font.getlength(ch)))
    except Exception:
        return None
    x0, y0, x1, y1 = bbox
    w = x1 - x0
    h = y1 - y0
    if w <= 0 or h <= 0:
        return (b"", 0, 0, x0, y0, adv)
    img = Image.new("L", (w, h), 0)
    draw = ImageDraw.Draw(img)
    draw.text((-x0, -y0), ch, font=font, fill=255)
    return (img.tobytes(), w, h, x0, y0, adv)


def build(size, chars):
    path = FONT_PATH if os.path.exists(FONT_PATH) else FONT_FALLBACK
    font = ImageFont.truetype(path, size, index=FONT_INDEX)
    glyphs = []
    blob = bytearray()
    seen = set()
    cps = []
    for cp in list(ASCII_RANGE) + [ord(c) for c in chars]:
        if cp not in seen:
            seen.add(cp)
            cps.append(cp)
    cps.sort()
    for cp in cps:
        ch = chr(cp)
        r = render_glyph(font, ch)
        if r is None:
            continue
        bits, w, h, x0, y0, adv = r
        off = len(blob)
        blob += bits
        glyphs.append((cp, off, len(bits), w, h, x0, y0, adv))
    return glyphs, bytes(blob)


def write_font(size, glyphs, blob):
    os.makedirs(OUT_DIR, exist_ok=True)
    hdr = os.path.join(OUT_DIR, "font%d.h" % size)
    src = os.path.join(OUT_DIR, "font%d.c" % size)

    common = os.path.join(OUT_DIR, "ui_glyph.h")
    with open(common, "w", encoding="utf-8") as fp:
        fp.write("/* 自动生成, 请勿手工修改 —— 由 tools/gen_font.py 生成 */\n")
        fp.write("#pragma once\n#include <stdint.h>\n\n")
        fp.write("typedef struct {\n"
                 "    uint16_t cp;      /* Unicode 码点 */\n"
                 "    uint32_t off;     /* 点阵在位图区中的偏移 */\n"
                 "    uint16_t len;     /* 点阵字节长度 */\n"
                 "    uint8_t  w;       /* 点阵宽 */\n"
                 "    uint8_t  h;       /* 点阵高 */\n"
                 "    int8_t   xoff;    /* 相对绘制原点的 X 偏移 */\n"
                 "    int8_t   yoff;    /* 相对行顶的 Y 偏移 */\n"
                 "    uint8_t  adv;     /* 前进宽度 */\n"
                 "} ui_glyph_t;\n")

    with open(hdr, "w", encoding="utf-8") as fp:
        fp.write("/* 自动生成, 请勿手工修改 —— 由 tools/gen_font.py 生成 */\n")
        fp.write("#pragma once\n#include <stdint.h>\n#include \"ui_glyph.h\"\n\n")
        fp.write("#ifdef __cplusplus\nextern \"C\" {\n#endif\n\n")
        fp.write("extern const ui_glyph_t ui_font%d_glyphs[];\n" % size)
        fp.write("extern const uint8_t  ui_font%d_bits[];\n" % size)
        fp.write("extern const uint16_t ui_font%d_glyph_count;\n\n" % size)
        fp.write("#ifdef __cplusplus\n}\n#endif\n")

    with open(src, "w", encoding="utf-8") as fp:
        fp.write("/* 自动生成, 请勿手工修改 —— 由 tools/gen_font.py 生成 */\n")
        fp.write('#include "font%d.h"\n\n' % size)
        fp.write("const uint8_t ui_font%d_bits[] = {\n" % size)
        for i in range(0, len(blob), 16):
            chunk = blob[i:i + 16]
            fp.write("    " + ", ".join("0x%02X" % b for b in chunk) + ",\n")
        if not blob:
            fp.write("    0x00,\n")
        fp.write("};\n\n")
        fp.write("const ui_glyph_t ui_font%d_glyphs[] = {\n" % size)
        for (cp, off, ln, w, h, x0, y0, adv) in glyphs:
            fp.write("    {0x%04X, %d, %d, %d, %d, %d, %d, %d},\n"
                     % (cp, off, ln, w, h, x0, y0, adv))
        fp.write("};\n\n")
        fp.write("const uint16_t ui_font%d_glyph_count = %d;\n" % (size, len(glyphs)))
    total = len(blob) + len(glyphs) * 16
    print("[输出] %s  字形 %d  点阵 %d 字节  合计约 %d 字节"
          % (os.path.basename(src), len(glyphs), len(blob), total))
    return total


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sizes", nargs="*", type=int, default=[14, 18, 24])
    args = ap.parse_args()

    if not os.path.exists(FONT_PATH) and not os.path.exists(FONT_FALLBACK):
        print("[错误] 找不到字体: %s" % FONT_PATH)
        sys.exit(1)

    chars = collect_chars()
    grand = 0
    for size in args.sizes:
        glyphs, blob = build(size, chars)
        grand += write_font(size, glyphs, blob)
    print("[完成] 字库合计约 %d 字节 (%.1f KB)" % (grand, grand / 1024.0))


if __name__ == "__main__":
    main()
