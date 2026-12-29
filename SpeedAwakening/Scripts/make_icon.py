"""程序绘制应用图标（原创图形，不用任何现成素材）：夜色山城、江面、穿楼的轻轨与霓虹轨迹。
用法：.venv/bin/python Scripts/make_icon.py [输出目录=Build/Mac/Resources]
16 与 32 另有专用构图，64 减少窗格，不是把大图缩小。输出 Assets.xcassets/AppIcon.appiconset、AppIcon.iconset 与 AppIcon.icns。"""
import json, math, os, shutil, subprocess, sys
from PIL import Image, ImageChops, ImageDraw, ImageFilter
SS = 4                                            # 超采样
CY, MG, AM = (60, 226, 255), (255, 62, 150), (255, 190, 70)

def squircle(n, inset, r):                        # macOS 图标的圆角底板
    m = Image.new("L", (n, n)); ImageDraw.Draw(m).rounded_rectangle([inset, inset, n - inset - 1, n - inset - 1], r, fill=255); return m
def grad(n, stops):
    c = Image.new("RGB", (1, n)); p = c.load()
    for y in range(n):
        t = y / (n - 1)
        for (a, ca), (b, cb) in zip(stops, stops[1:]):
            if a <= t <= b: k = (t - a) / (b - a); p[0, y] = tuple(round(u + (v - u) * k) for u, v in zip(ca, cb)); break
    return c.resize((n, n))
def glow(base, layer, r, k=1.0):                  # 霓虹：模糊后滤色叠加
    b = layer.filter(ImageFilter.GaussianBlur(r)); b = b.point(lambda v: min(255, int(v * k))); return ImageChops.screen(ImageChops.screen(base, b), layer)
def curve(p0, p1, p2, p3, n=160):
    return [tuple((1-t)**3*a + 3*(1-t)**2*t*b + 3*(1-t)*t*t*c + t**3*d for a, b, c, d in zip(p0, p1, p2, p3)) for t in (i / n for i in range(n + 1))]
def ribbon(d, pts, w0, w1, col):                  # 近大远小的光带
    L, R = [], []
    for i, (x, y) in enumerate(pts):
        a, b = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]; dx, dy = b[0] - a[0], b[1] - a[1]; l = math.hypot(dx, dy) or 1; w = (w0 + (w1 - w0) * i / (len(pts) - 1)) / 2
        L.append((x - dy / l * w, y + dx / l * w)); R.append((x + dy / l * w, y - dx / l * w))
    d.polygon(L + R[::-1], fill=col)

def draw_tiny(px):                                # 16 与 32：按像素网格对齐，亮霞天、深色楼、白列车、一条青色光带
    n = px * SS; c = n / 16; q = lambda *a: [round(v * c) for v in a]; im = grad(n, [(0, (70, 30, 150)), (.55, (236, 70, 150)), (.72, (255, 160, 96)), (1, (14, 14, 44))]); d = ImageDraw.Draw(im); K = (18, 14, 50)
    d.rectangle(q(4, 2, 9, 16), fill=K); d.rectangle(q(11, 5, 14, 16), fill=K); d.rectangle(q(0, 10, 16, 16), fill=K)
    for x, y in ((5, 3), (7, 3), (5, 5), (7, 5)): d.rectangle([x * c, y * c, (x + 1) * c - 1, (y + 1) * c - 1], fill=AM)
    d.rectangle([12 * c, 6 * c, 13 * c - 1, 7 * c - 1], fill=CY); d.rounded_rectangle([-2 * c, 7 * c, 12 * c - 1, 10 * c - 1], c, fill=(244, 248, 255)); d.rectangle([-c, 8 * c, 10 * c - 1, 9 * c - 1], fill=(32, 60, 130)); d.rectangle([0, 10 * c, n, 10.6 * c], fill=(4, 4, 14))
    lay = Image.new("RGB", (n, n)); ribbon(ImageDraw.Draw(lay), curve((-1 * c, 15.2 * c), (6 * c, 14.6 * c), (10 * c, 13 * c), (17 * c, 10.6 * c)), 2.4 * c, 1.2 * c, CY); im = ImageChops.lighter(im, lay)
    out = Image.new("RGBA", (n, n)); s = int(n - c * .5); art = im.resize((s, s), Image.LANCZOS); o = (n - s) // 2; out.paste(art, (o, o), squircle(s, 0, s * .225)); return out.resize((px, px), Image.LANCZOS)

def draw(px):
    if px <= 32: return draw_tiny(px)
    n = px * SS; small = px <= 64; u = n / 1024; q = lambda *a: [v * u for v in a]
    im = grad(n, [(0, (14, 12, 46)), (.42, (74, 26, 104)), (.62, (214, 62, 122)), (.70, (255, 150, 92)), (1, (10, 14, 34))]); d = ImageDraw.Draw(im)
    # 远山两层
    d.polygon(q(0, 610, 150, 520, 300, 575, 470, 480, 640, 560, 820, 470, 1024, 560, 1024, 760, 0, 760), fill=(96, 34, 104))
    # 山坡：左高右低，楼沿坡而上
    d.polygon(q(0, 470, 130, 500, 300, 600, 470, 680, 640, 720, 1024, 735, 1024, 1024, 0, 1024), fill=(20, 15, 48))
    def tower(x, y, w, h, col, win, cols, rows):
        d.rectangle(q(x, y, x + w, y + h), fill=col)
        if small: cols, rows, win = max(1, cols // 2), max(2, rows // 2), win
        cw, rh = w / (cols * 2 + 1), (h - 24) / (rows * 2)
        for r in range(rows):
            for c in range(cols):
                if (r * 7 + c * 5 + int(x)) % 4: d.rectangle(q(x + cw * (1 + 2 * c), y + 20 + r * 2 * rh, x + cw * (2 + 2 * c), y + 20 + r * 2 * rh + rh), fill=win)
    tower(120, 330, 130, 420, (30, 22, 66), AM, 3, 9); tower(330, 150, 270, 760, (22, 18, 56), AM, 6, 15); tower(655, 300, 130, 560, (32, 25, 74), CY, 3, 11); tower(825, 405, 110, 420, (28, 22, 64), AM, 3, 8)
    # 江面倒影
    y0 = 800; d.rectangle(q(0, y0, 1024, 1024), fill=(12, 16, 40))
    if not small:
        for i in range(9): yy = y0 + 18 + i * 22; k = 1 - i / 10; d.rectangle(q(330 + (i * 37) % 60, yy, 600 - (i * 53) % 70, yy + 6), fill=tuple(int(12 + (c - 12) * k * .55) for c in MG))
    # 轻轨穿楼：楼身开洞，轨道与列车从洞里穿出
    hx, hy, hw, hh = (330, 440, 270, 150); d.rectangle(q(hx, hy, hx + hw, hy + hh), fill=(255, 176, 84))
    ty = hy + hh - 26; d.rectangle(q(0, ty, 1024, ty + 30), fill=(8, 8, 22))
    if not small:
        for x in (60, 230, 690, 880): d.rectangle(q(x, ty, x + 26, 860), fill=(12, 11, 30))
    th = 100; tr = Image.new("RGB", (n, n)); t = ImageDraw.Draw(tr); mask = Image.new("L", (n, n)); mt = ImageDraw.Draw(mask); x0, x1 = (-60, 770)
    box = q(x0, ty - th, x1, ty); mt.rounded_rectangle(box, th * .42 * u, fill=255); t.rounded_rectangle(box, th * .42 * u, fill=(236, 242, 250))
    t.rectangle(q(x0, ty - th * .30, x1, ty - th * .16), fill=MG)
    for x in range(-20, 640, 84): t.rounded_rectangle(q(x, ty - th * .80, x + 62, ty - th * .42), 8 * u, fill=(24, 40, 84))
    t.polygon(q(690, ty - th * .82, 742, ty - th * .78, 762, ty - th * .42, 690, ty - th * .42), fill=(24, 40, 84))
    im.paste(tr, mask=mask)
    # 公路上的车灯轨迹：一条青、一条洋红，从右下角冲向画面深处
    lay = Image.new("RGB", (n, n)); l = ImageDraw.Draw(lay); k = 1 if not small else 1.5
    A = curve(*[tuple(q(*p)) for p in ((-60, 985), (330, 960), (600, 850), (1090, 640))]); ribbon(l, A, 62 * k * u, 9 * k * u, CY)
    B = curve(*[tuple(q(*p)) for p in ((90, 1075), (470, 1010), (720, 890), (1090, 700))]); ribbon(l, B, 50 * k * u, 8 * k * u, MG)
    im = glow(im, lay, (26 if not small else 14) * u, 1.25)
    if not small:                                 # 楼顶霓虹边与列车大灯
        lay = Image.new("RGB", (n, n)); l = ImageDraw.Draw(lay); l.rectangle(q(330, 146, 600, 154), fill=MG); l.rectangle(q(655, 296, 785, 303), fill=CY); l.ellipse(q(744, ty - 40, 768, ty - 18), fill=(255, 240, 200)); im = glow(im, lay, 16 * u, 1.6)
    ins = 100 * u; out = Image.new("RGBA", (n, n)); s = int(n - 2 * ins); art = im.resize((s, s), Image.LANCZOS); mk = squircle(s, 0, s * .225)
    sh = Image.new("L", (n, n)); sh.paste(mk, (int(ins), int(ins + 12 * u))); sh = sh.filter(ImageFilter.GaussianBlur(14 * u)).point(lambda v: int(v * .38)); out.paste((0, 0, 0, 255), mask=sh); out.putalpha(sh)
    top = Image.new("RGBA", (n, n)); top.paste(art, (int(ins), int(ins)), mk); return Image.alpha_composite(out, top).resize((px, px), Image.LANCZOS)

if __name__ == "__main__":
    root = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), "../Build/Mac/Resources"); A = os.path.join(root, "Assets.xcassets/AppIcon.appiconset"); I = os.path.join(root, "AppIcon.iconset"); os.makedirs(A, exist_ok=True); os.makedirs(I, exist_ok=True)
    done, js = {}, []
    for s in (16, 32, 128, 256, 512):
        for k in (1, 2):
            px = s * k; done.setdefault(px, None); done[px] = done[px] or draw(px); f = f"icon_{s}x{s}{'@2x' if k == 2 else ''}.png"
            for D in (A, I): done[px].save(os.path.join(D, f))
            js.append({"filename": f, "idiom": "mac", "scale": f"{k}x", "size": f"{s}x{s}"})
    json.dump({"images": js, "info": {"author": "xcode", "version": 1}}, open(os.path.join(A, "Contents.json"), "w"), indent=2); json.dump({"info": {"author": "xcode", "version": 1}}, open(os.path.join(root, "Assets.xcassets/Contents.json"), "w"), indent=2)
    subprocess.run(["iconutil", "-c", "icns", I, "-o", os.path.join(root, "AppIcon.icns")], check=True); shutil.rmtree(I); print("SA_ICON 完成", root, sorted(done))
