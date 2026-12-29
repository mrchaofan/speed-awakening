"""用法: edit_image.py 模型 尺寸 输入.png 输出.png 提示词文件；图生图（/v1/images/edits），密钥只从环境变量 IMAGE_API_KEY 读取。"""
import base64, json, os, sys, time, urllib.request, urllib.error
model, size, src, out, pf = sys.argv[1:6]; base = os.environ["IMAGE_API_URL"].rstrip("/"); base += "" if base.endswith("/v1") else "/v1"
B = "----sa7f3b"; body = b""
for k, v in dict(model=model, prompt=open(pf, encoding="utf-8").read(), size=size, n="1").items(): body += f'--{B}\r\nContent-Disposition: form-data; name="{k}"\r\n\r\n{v}\r\n'.encode()
body += f'--{B}\r\nContent-Disposition: form-data; name="image"; filename="in.png"\r\nContent-Type: image/png\r\n\r\n'.encode() + open(src, "rb").read() + f"\r\n--{B}--\r\n".encode()
req = urllib.request.Request(base + "/images/edits", body, {"Authorization": "Bearer " + os.environ["IMAGE_API_KEY"], "Content-Type": "multipart/form-data; boundary=" + B}); t = time.time()
try: d = json.load(urllib.request.urlopen(req, timeout=290))["data"][0]
except urllib.error.HTTPError as e: sys.exit(f"{model}: HTTP {e.code} {e.read()[:400]!r}")
raw = base64.b64decode(d["b64_json"]) if d.get("b64_json") else urllib.request.urlopen(d["url"], timeout=120).read()
open(out, "wb").write(raw); print(out, len(raw), "bytes", round(time.time() - t, 1), "s")
