#!/usr/bin/env python3
"""打包核对。三种用法（返回码 0 = 没有问题）：
  check_pack.py --static                  打包前：源码读的数据、Build.cs 清单、SAShell 的核对表、打包配置是否一致；排除项是否真的没人引用
  check_pack.py 速度觉醒.app [--manifest 暂存目录]   打包后：数据齐全且与工程一致、排除项不在包内、名称版本图标、签名、密钥、本机路径与用户名
  check_pack.py --tree 目录                 提交前：扫描整个工程目录里的密钥。只报文件与类别，绝不输出内容；*.env 只看文件名，不打开
"""
import getpass, mmap, os, plistlib, re, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.dirname(HERE); SRC = D + "/Source/SpeedAwakening"; UE = "/Users/Shared/Epic Games/UE_5.9/Engine/Binaries/Mac/UnrealPak"
BAKE = {"city_mesh.bin"}                                 # 只供编辑器烘焙，不进包
DEAD = {"world.bin"}                                     # 只有灰盒 ASAWorldBuilder 读
BAN = ["/Content/Maps/Greybox", "/Content/Greybox/", "/Content/Vehicles/", "/Content/Developers/", "ChaosVehiclesPlugin", "world.bin", "city_mesh.bin", ".env", "image_api"]
bad = 0
def ck(ok, name, more=""):
    global bad; bad += not ok; print(("通过 " if ok else "失败 ") + name + (("：" + more) if more and not ok else "")); return ok
def rd(p):
    with open(p, encoding="utf-8", errors="replace") as f: return f.read()

# ---------------------------------------------------------------- 密钥
KEYS = [("私钥文件头", rb"-----BEGIN (?:[A-Z]+ )?PRIVATE KEY-----"), ("sk- 类接口密钥", rb"sk-(?<=\bsk-)(?:proj-|ant-|live-)?[A-Za-z0-9_-]{24,}"), ("AWS 密钥", rb"AKIA(?<=\bAKIA)[0-9A-Z]{16}\b"), ("GitHub 令牌", rb"gh[pousr]_(?<=\bgh._)[A-Za-z0-9]{30,}"), ("Google 密钥", rb"AIza(?<=\bAIza)[0-9A-Za-z_-]{35}\b"), ("Slack 令牌", rb"xox(?<=\bxox)[abprs]-[0-9A-Za-z-]{20,}"),
        ("引擎 SecurityToken", rb"SecurityToken[ \t]*=[ \t]*[0-9A-Za-z]{8,}"), ("赋值形式的密钥", rb"(?i)(?:API_?KEY|SECRET(?:_?KEY)?|ACCESS_?TOKEN|AUTH_?TOKEN|PASSWORD)[\"']?[ \t]*[:=][ \t]*[\"']?(?=[^\s\"']*[0-9])[A-Za-z0-9_\-/+.]{20,}")]
KEYS = [(n, re.compile(r)) for n, r in KEYS]
SKIP = {".venv", "DerivedDataCache", "Intermediate", "node_modules", ".git"}
def scan_keys(p):
    if os.path.getsize(p) == 0: return []
    with open(p, "rb") as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as m:
        txt = b"\0" not in m[:8192]                      # 赋值形式只查文本文件：不分大小写很慢，二进制里又全是巧合
        return [n for n, r in KEYS if (txt or not n.startswith("赋值")) and r.search(m)]
def walk(root, skip=()):
    for d, ds, fs in os.walk(root):
        ds[:] = [x for x in ds if x not in skip]
        for f in fs:
            p = os.path.join(d, f)
            if not os.path.islink(p): yield p
def tree(root):
    hit = []; n = 0; big = 0
    for p in walk(root, SKIP):
        r = os.path.relpath(p, root); b = os.path.basename(p).lower(); n += 1
        if b.endswith(".env") or b == ".env" or b.endswith((".pem", ".p12", ".key", ".mobileprovision")): hit.append((r, "密钥类文件（按文件名判断，没有打开）")); continue
        try:
            if os.path.getsize(p) > 60e6: big += 1; continue
            for k in scan_keys(p): hit.append((r, k))
        except OSError as e: hit.append((r, "读不了 " + type(e).__name__))
    for r, k in sorted(hit): print(f"  有密钥  {r}  [{k}]")
    ck(not hit, f"目录密钥扫描：{n} 个文件，跳过大于 60 MB 的 {big} 个与 {'、'.join(sorted(SKIP))}", f"{len(hit)} 处，提交前请加入忽略名单或清空")

# ---------------------------------------------------------------- 静态
def sources(): return {f: rd(SRC + "/" + f) for f in sorted(os.listdir(SRC)) if f.endswith((".cpp", ".h", ".inl", ".cs"))}
def reads(S):
    """源码里出现的 Content/Data 文件名；路线号来自磁盘"""
    out = {}
    for f, t in S.items():
        if f.endswith(".cs") or f.startswith("SAShell"): continue
        t = re.sub(r"//[^\n]*|/\*.*?\*/", "", t, flags=re.S)
        for m in re.findall(r'TEXT\("(?:Data/)?([\w%]+\.(?:bin|txt|json|lst))"\)', t):
            for x in (sorted(os.path.basename(p) for p in os.listdir(D + "/Content/Data") if re.fullmatch(r"route\d+\.bin", p)) if m == "route%d.bin" else [m]): out.setdefault(x, set()).add(f)
    for x in ("bake_crc.txt", "garage.txt", "close_tests.txt", "zone_tests.txt", "close_cells.bin", "ghost_%d_%d.bin"): out.pop(x, None)     # 写在存档目录，或只供 -SAZoneTest / -SACloseTest 自查，不是随包数据
    return out
def packed(S):
    t = S["SpeedAwakening.Build.cs"]; have = set(os.listdir(D + "/Content/Data")); o = {x + ".bin" for i, g in enumerate(re.findall(r"foreach \(string F in new\[\] \{([^}]*)\}", t)) for x in re.findall(r'"(\w+)"', g) if i == 0 or x + ".bin" in have} | set(re.findall(r'Content/Data/([\w.]+)"', t)); o = {x for x in o if x not in ("", ".bin")}
    for w in re.findall(r"Content/Data/\*\.(\w+)", t): o |= {x for x in have if x.endswith("." + w)}
    return o
def static():
    S = sources(); R = reads(S); P = packed(S); have = set(os.listdir(D + "/Content/Data")); need = set(re.findall(r'\{ TEXT\("(\w+\.(?:bin|txt|json|lst))"\), TEXT\("', S.get("SAShell.cpp", ""))); want = set(R) - BAKE - DEAD; later = set(re.findall(r'\{ TEXT\("([\w.]+)"\), [^{}]*, true \}', S.get("SAShell.cpp", ""))) - want   # 核对表里标了“以后才有”、源码也还没读的文件
    print("源码读取的数据：" + "、".join(sorted(want)))
    ck(want <= P, "源码读取的数据都在 Build.cs 随包清单里", str(sorted(want - P))); ck(P <= have, "随包清单里的文件都在磁盘上", str(sorted(P - have))); ck(not P - want, "随包清单没有多余文件", str(sorted(P - want)))
    ck(not (P & (DEAD | BAKE)), "灰盒与烘焙专用数据不随包", str(sorted(P & (DEAD | BAKE)))); ck(need - later == want, "SAShell 开局核对表与源码一致", f"缺 {sorted(want - need)} 多 {sorted(need - later - want)}"); print("还没合并进来的数据：" + ("、".join(sorted(later)) or "无"))
    ck({f for x in DEAD for f in R.get(x, ())} <= {"SAWorldBuilder.cpp"}, "world.bin 只有灰盒代码读", str(R.get("world.bin")))
    G = rd(D + "/Config/DefaultGame.ini"); cook = re.findall(r'^\+DirectoriesToAlwaysCook=\(Path="(/Game/[^"]+)"', G, re.M); never = re.findall(r'^\+DirectoriesToNeverCook=\(Path="(/Game/[^"]+)"', G, re.M); maps = re.findall(r'^\+MapsToCook=\(FilePath="([^"]+)"', G, re.M)
    ck(maps == ["/Game/Maps/Lizibei"], "只打包李子坝地图", str(maps)); ck({"/Game/Vehicles", "/Game/Greybox"} <= set(never), "模板车与灰盒在不打包名单")
    used = {m for f, t in S.items() if not f.startswith(("SAWorldBuilder", "SAShell")) for m in re.findall(r'/Game/(\w+)/', t)}; dirs = {c.split("/")[2] for c in cook}
    ck(used <= dirs, "源码按名字加载的资产目录都强制打包", str(sorted(used - dirs))); ck(not used & {n.split("/")[2] for n in never}, "源码没有引用不打包的目录（灰盒代码除外）")
    pat = re.compile("|".join(map(re.escape, never + ["ChaosVehicles"])).encode()); hit = []; n = 0
    for p in walk(D + "/Content"):
        r = "/Game/" + os.path.relpath(p, D + "/Content")
        if not p.endswith((".uasset", ".umap")) or r.startswith("/Game/Maps/Greybox") or any(r.startswith(x + "/") for x in never): continue
        n += 1; b = open(p, "rb").read()
        if pat.search(b): hit.append(r)
    ck(not hit, f"进包的 {n} 个资产都没有引用模板车、灰盒、车辆插件", str(hit[:5])); ck(not re.search(r"ChaosWheeledVehicle|ChaosVehicles", "".join(S.values())), "源码没有用 ChaosVehicles 插件")
    ck(bool(re.search(r'"ChaosVehiclesPlugin","Enabled":true,"TargetAllowList":\["Editor"\]', rd(D + "/SpeedAwakening.uproject").replace(" ", ""))), "ChaosVehicles 插件只在编辑器启用")
    miss = [n for n in ("AppIcon.icns", "Assets.xcassets/AppIcon.appiconset/icon_512x512@2x.png") if not os.path.exists(D + "/Build/Mac/Resources/" + n)]; ck(not miss, "应用图标已生成", str(miss)); ck(bool(re.search(r"^ProjectVersion=\d+\.\d+\.\d+$", G, re.M)), "工程版本号已填")
    ck("sashell::CleanArgs" in S["SpeedAwakening.cpp"] and "UE_BUILD_SHIPPING" in S["SpeedAwakening.cpp"], "Shipping 清除测试参数的入口还在")

# ---------------------------------------------------------------- 成品
def strings_hit(p, pats):
    if os.path.getsize(p) == 0: return []
    with open(p, "rb") as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as m: return [n for n, r in pats if r.search(m)]
def app(A, man):
    A = os.path.abspath(A); K = A + "/Contents"; U = K + "/UE"; DA = U + "/SpeedAwakening/Content/Data"; S = sources(); want = set(reads(S)) - BAKE - DEAD
    if not ck(os.path.isdir(U + "/SpeedAwakening/Content/Paks"), "内容包目录在 Contents/UE 内"): return
    have = set(os.listdir(DA)); ck(want <= have, f"运行期数据 {len(want)} 个齐全", str(sorted(want - have))); ck(not have - want - {"files.lst"}, "没有多余数据", str(sorted(have - want - {"files.lst"})))
    diff = [x for x in sorted(want & have) if open(DA + "/" + x, "rb").read() != open(D + "/Content/Data/" + x, "rb").read()]; ck(not diff, "数据与工程逐字节一致", str(diff))
    if ck("files.lst" in have, "有大小清单 files.lst"): L = dict(x.rsplit(" ", 1) for x in rd(DA + "/files.lst").split("\n") if x); ck(all(L.get(x) == str(os.path.getsize(DA + "/" + x)) for x in want & have), "大小清单与文件相符")
    for x in ("SpeedAwakening-Mac.pak", "SpeedAwakening-Mac.ucas", "SpeedAwakening-Mac.utoc", "global.ucas", "global.utoc"): ck(os.path.exists(U + "/SpeedAwakening/Content/Paks/" + x), "内容包 " + x)
    I = plistlib.load(open(K + "/Info.plist", "rb")); V = re.search(r"^ProjectVersion=(.+)$", rd(D + "/Config/DefaultGame.ini"), re.M).group(1)
    ck(I.get("CFBundleDisplayName") == "速度觉醒" and I.get("CFBundleName") == "速度觉醒", "显示名"); ck(I.get("CFBundleShortVersionString") == V, "版本号 " + V, str(I.get("CFBundleShortVersionString"))); ck(I.get("CFBundleIdentifier") == "com.speedawakening.game", "包名", str(I.get("CFBundleIdentifier")))
    ic = K + "/Resources/AppIcon.icns"; ck(os.path.exists(ic) and open(ic, "rb").read() == open(D + "/Build/Mac/Resources/AppIcon.icns", "rb").read() and not os.path.exists(K + "/Resources/Assets.car"), "图标是本作的"); ck(os.path.exists(K + "/MacOS/" + I["CFBundleExecutable"]), "主程序存在"); ck(len(os.listdir(K + "/Resources/Licenses")) >= 10 if os.path.isdir(K + "/Resources/Licenses") else False, "许可全文随包")
    ck(subprocess.run(["codesign", "--verify", "--deep", A], capture_output=True).returncode == 0, "本地签名有效")
    names = [os.path.relpath(p, A) for p in walk(A)]
    if man:
        for f in ("Manifest_UFSFiles_Mac.txt", "Manifest_NonUFSFiles_Mac.txt"):
            if ck(os.path.exists(man + "/" + f), "清单 " + f): names += [x.split("\t")[0] for x in rd(man + "/" + f).split("\n") if x]
    else: print("没测 资产清单（没有给 --manifest 暂存目录，只查了散文件）")
    up = {x.lower() for x in names}
    if man:
        D0 = rd(D + "/Config/DefaultGame.ini"); lost = []; n = 0                                                     # 强制打包的目录：工程里每个资产都要出现在清单里
        for c in re.findall(r'^\+DirectoriesToAlwaysCook=\(Path="/Game/([^"]+)"', D0, re.M):
            for p in walk(D + "/Content/" + c):
                if p.endswith(".uasset"):
                    n += 1; r = "speedawakening/content/" + os.path.relpath(p, D + "/Content").lower()
                    if r not in up: lost.append(r)
        ck(not lost, f"City、Cars、FX、Audio 等目录的 {n} 个资产都在清单里", f"缺 {len(lost)} 个，如 {lost[:4]}")
    hit = sorted({x for x in names if any(b.lower() in "/" + x.lower() for b in BAN)}); ck(not hit, f"清单 {len(names)} 项里没有灰盒、模板车、车辆插件、烘焙数据、密钥文件", f"{len(hit)} 项，如 {hit[:4]}")
    # 内容扫描：散文件与主程序直接扫；pak 里的配置先解到临时目录再扫，免得压缩后看不见
    user = re.escape(getpass.getuser().encode()); wide = lambda b: rb"\x00".join(re.escape(bytes([c])) for c in b) + rb"\x00"; me = b"/Users/" + getpass.getuser().encode()
    PATH = [("本机路径", re.compile(rb"/Users/" + user + rb"(?![A-Za-z0-9])")), ("本机路径", re.compile(wide(me + b"/"))), ("主机或邮箱式用户名", re.compile(rb"(?<![A-Za-z0-9._-])" + user + rb"@[A-Za-z0-9-]+\.[A-Za-z]"))]
    with tempfile.TemporaryDirectory() as tmp:
        paks = [p for p in walk(U) if p.endswith(".pak")]; ok = all(subprocess.run([UE, p, "-Extract", tmp + "/" + os.path.basename(p)], capture_output=True).returncode == 0 for p in paks) if os.path.exists(UE) else False
        ck(ok, "解开 pak 供扫描"); inner = list(walk(tmp)); sec, loc = [], []
        for p in list(walk(A)) + inner:
            r = os.path.relpath(p, tmp) if p.startswith(tmp) else os.path.relpath(p, A)
            sec += [(r, k) for k in scan_keys(p)]; loc += [(r, k) for k in strings_hit(p, PATH)]
        def stock(r):                                     # 引擎安装包自带、每一行都来自安装目录原文件（打包会重写换行与注释），不是本工程的密钥
            if ".pak/" not in r: return False
            q = r.split(".pak/", 1)[1]; o = os.path.join(UE.split("/Engine/")[0], q)
            if not q.startswith("Engine/") or not os.path.exists(o): return False
            ln = lambda f: {x.strip().lstrip(b"\xef\xbb\xbf") for x in open(f, "rb").read().splitlines()}; return ln(os.path.join(tmp, r)) <= ln(o) | {b""}
        own = [x for x in sec if stock(x[0])]; sec = [x for x in sec if x not in own]
        for r, k in sorted(set(own)): print(f"  引擎自带（与安装目录原文件一致，不计入）  {r}  [{k}]")
        for r, k in sorted(set(sec)): print(f"  有密钥  {r}  [{k}]")
        dev = [x for x in loc if x[0] == "Contents/MacOS/SpeedAwakening" and x[1] == "本机路径"]; loc = [x for x in loc if x not in dev]   # 开发版主程序里的断言带源码路径，编译器写进去的，只供本机调试；正式版主程序另有名字，不放过
        if dev: print("  说明  这是开发版，主程序带本机编译路径，不要外发")
        for r, k in sorted(set(loc)): print(f"  有  {r}  [{k}]")
        ck(not sec, f"密钥扫描 {len(names)} 项与 pak 内 {len(inner)} 个文件", f"{len(set(sec))} 处"); ck(not loc, "没有本机路径与用户名", f"{len(set(loc))} 处")
    print("说明：.ucas 里的资产是压缩的，密钥与路径扫描只能查到未压缩部分；资产来源由 --static 与清单把关。")

if __name__ == "__main__":
    a = sys.argv[1:]
    if not a or a[0] in ("-h", "--help"): print(__doc__); sys.exit(2)
    if a[0] == "--static": static()
    elif a[0] == "--tree": tree(a[1] if len(a) > 1 else os.path.dirname(D))
    else: app(a[0], a[a.index("--manifest") + 1] if "--manifest" in a else None)
    print(f"SA_CHECK 结束 失败 {bad} 项"); sys.exit(1 if bad else 0)
