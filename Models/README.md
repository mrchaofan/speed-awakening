# 车辆资产

先打开 [15 辆车的本地验收页](../stage3/验收/index.html)。默认展示 993，右上角切换车型。拖动分界线对照无贴图灰模和实际材质。每辆车都有参考、分件投影、游戏截图、零件和整车链接。

## 模型文件

| 位置 | 内容和用途 |
|---|---|
| [Cars](Cars) 下每车的 `surface.json` | 可编辑的曲面、分件及附件参数。车身采用米制，`coachwork_mm` 的尺寸用毫米。与 [生成脚本](../stage3/scripts) 共同构成造型源。 |
| 每车的 `car.json` | 记录件名、文件名、父件、安装点、铰链轴、角度和原厂轮组。带下划线的选装件由改装配置选择。 |
| 每车的独立 GLB | 每个可装配总成一个文件。轮组和卡钳按前后轴分别给出，左右在装车时镜像。用 Blender 导入后节点平移已包含本车枢轴。 |
| [Wheels](Wheels) | 13 种通用轮组及前后卡钳。标准半径 0.32 m，宽 0.235 m。 |
| [Assemblies](Assemblies) | 15 车各有三档独立整车 GLB。无后缀为原厂近景，LOD1 用于交换预览。两档均有开合和轮组演示动画。LOD2 为合盖车流，升灯状态另烘焙给引擎。 |

工程车坐标为 X 向前、Y 向左、Z 向上。标准 glTF 对应 X 向左、Y 向上、Z 向前。引擎以两轴中点为原点，厘米制，Y 向右。不要把车身坐标的零件再沿同一枢轴平移一次。

## 复现

从项目根执行。当前环境为项目 `.venv`、Python 3.9、NumPy 2.0.2、SciPy 1.13.1、Shapely 2.0.7、Pillow 11.3、Clang++、Blender 5.2.3 和 UE 5.9。脚本使用现有四视参考和标定，不调用出图服务。Blender 可用环境变量 `BLENDER` 指向可执行文件。Apple 芯片上可设 `SA_METAL=1` 启用 Cycles Metal，默认用 CPU。

编辑生成参数后执行第一条命令会覆盖对应车型的独立模型、清单、三档整车、引擎交换文件和验收图。手工修改的 GLB 应另存，或使用下面的只读装配流程。不要同时重建与渲染同一辆车。

```bash
bash stage3/scripts/all.sh e46gtr p993
NR=1 bash stage3/scripts/all.sh --all
NB=1 V="front fascia fascia_q" bash stage3/scripts/all.sh p993
```

- `--all` 同时重建通用轮组。指定车型只重建对应车。每次先读取本车的 `surface.json`，保留已改过的参数。
- `NR=1` 跳过渲染，`NB=1` 跳过建模及游戏导出。只改一张图可指定 `MODES=gray` 与 `V=fascia_q`。
- 要复核几何，设 `QA=1`。需要 Node.js 的 `gltf-validator@2.0.0-dev.3.10`。可将该包安装在项目外，并将对应的 `node_modules` 加入 `NODE_PATH`。报告检查会对照磁盘上全套资产，旧报告或少件会使严格检查失败。
- 本次图集含驾驶舱、开舱特写等附加视角。全套命令为 `NB=1 MODES=gray,day,zebra,open,night,ex,kit,bay,cabin bash stage3/scripts/all.sh --all`。分件匹配检查重建时从母面缓存取样。
- 手动编辑独立 GLB 后，校对清单、材质槽、单位、父子关系和铰点，再运行 `.venv/bin/python stage3/scripts/assembled_glb.py p993` 和 `.venv/bin/python stage3/scripts/export_cars.py p993`。只读装配不会把手工改动反向拟合到参数曲面。

## UE 集成与验收

运行时加载 `Content/Data/cars.json` 指定的烘焙网格。原厂和选装件都从独立 GLB 转换。透明与不透明材质按件分别写出，近景使用 Nanite 或普通透明网格。游戏未使用独立的 LOD1 切换。城市远景读简化合并车。不要覆盖其他系统共用的城市缓存。

在 UE 编辑器未占用项目时，可对全部车型重新导入和读回。仅在材质母版已有且无需改变时使用 `-ReMatOff`。

```bash
bash SpeedAwakening/Scripts/ue.sh cars -ReMatOff -SAValidateCars -nosound > /tmp/sa-cars.log 2>&1
.venv/bin/python stage3/scripts/engine_check.py --log /tmp/sa-cars.log
```

用 [ue_review.py](../stage3/scripts/ue_review.py) 在李子坝车库抓帧。此次全车视角为白天 `nose,fq,rq`、夜晚 `fq,rq`。另对 e46gtr、f40、v60、p993、r35、p406 记录白天 `open,bay,ex,kit`。启用 `--no-traffic` 避免经过的车辆遮挡。原始 PNG 在 `Saved/Shots`，验收目录保存 JPEG 和每张图的参数、哈希及采样帧间隔。

已有修前存档时，用 `.venv/bin/python stage3/scripts/front_review.py` 生成同尺度对照和灰模总图。最后运行 `.venv/bin/python stage3/scripts/gallery.py`，由本轮最终报告和图像生成验收页。更详细的范围与局限见 [制作记录](../开发留档/11_灰模分件与车辆装配.md)。
