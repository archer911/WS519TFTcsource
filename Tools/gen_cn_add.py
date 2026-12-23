# -*- coding: utf-8 -*-
# 生成 16x16 中文字模 C 条目, 格式与 tft_font_cn.h 一致:
# 每行 2 字节, MSB 在左, bmp[32]
from PIL import Image, ImageFont, ImageDraw

FONT = "C:/Windows/Fonts/simhei.ttf"
CHARS = "蓝牙屏幕地址间隔功能配置分"
SIZE = 16

font = ImageFont.truetype(FONT, SIZE)

for ch in CHARS:
    code = ord(ch)
    img = Image.new("L", (SIZE, SIZE), 0)
    d = ImageDraw.Draw(img)
    bbox = d.textbbox((0, 0), ch, font=font)
    w = bbox[2] - bbox[0]
    h = bbox[3] - bbox[1]
    x = (SIZE - w) // 2 - bbox[0]
    y = (SIZE - h) // 2 - bbox[1]
    d.text((x, y), ch, fill=255, font=font)
    px = img.load()
    bmp = []
    for r in range(SIZE):
        b0 = b1 = 0
        for c in range(8):
            if px[c, r] > 127: b0 |= (0x80 >> c)
        for c in range(8, 16):
            if px[c, r] > 127: b1 |= (0x80 >> (c - 8))
        bmp += [b0, b1]
    hexs = ",".join("0x%02X" % b for b in bmp)
    print('    { 0x%04X, { %s } },  /* %s */' % (code, hexs, ch))
