"""用法: gen_image.py 模型 尺寸 输出.png 提示词文件；密钥只从环境变量 IMAGE_API_KEY 读取。"""
import base64, json, os, sys, time, urllib.request, urllib.error
model, size, out, pf = sys.argv[1:5]
base = os.environ["IMAGE_API_URL"].rstrip("/")
if not base.endswith("/v1"): base += "/v1"
body = json.dumps({"model": model, "prompt": open(pf, encoding="utf-8").read(), "size": size, "n": 1}).encode()
req = urllib.request.Request(base + "/images/generations", body, {
    "Authorization": "Bearer " + os.environ["IMAGE_API_KEY"], "Content-Type": "application/json"})
t = time.time()
try:
    d = json.load(urllib.request.urlopen(req, timeout=280))["data"][0]
except urllib.error.HTTPError as e:
    sys.exit(f"{model}: HTTP {e.code} {e.read()[:500]!r}")
raw = base64.b64decode(d["b64_json"]) if d.get("b64_json") else urllib.request.urlopen(d["url"], timeout=120).read()
open(out, "wb").write(raw)
print(model, out, len(raw), "bytes", round(time.time() - t, 1), "s")
