#!/bin/bash
# 用法: ue.sh level | sim 圈数 配速 输出.csv [附加参数] | shots
E="/Users/Shared/Epic Games/UE_5.9/Engine/Binaries/Mac/UnrealEditor-Cmd"; D="$(cd "$(dirname "$0")/.." && pwd)"; P="$D/SpeedAwakening.uproject"; m=$1; shift
case $m in
level) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_level.py" -unattended -nosplash -AllowCommandletRendering -stdout && [ -f "$D/Content/Maps/Greybox.umap" ] || { echo "SA_LEVEL 失败"; exit 1; } ;;
sim) L=$1; S=$2; O=$3; shift 3; "$E" "$P" ${MAP:-/Game/Maps/Lizibei} -game -nullrhi -nosound -unattended -nosplash -stdout -benchmark -fps=60 -SAAuto=$L -SAPace=$S -SAOut="$O" "$@" ;;
city) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_city.py" -unattended -nosplash -AllowCommandletRendering -stdout ;;
fx) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_fx.py" -unattended -nosplash -AllowCommandletRendering -stdout ;;   # 胎烟胎印资产
race) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_race.py" -unattended -nosplash -AllowCommandletRendering -stdout ;;   # 光门与幽灵车材质
audio) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_audio.py" -unattended -nosplash -nullrhi -stdout ;;   # 片头配乐资产
musictest) "$E" "$P" ${MAP:-/Game/Maps/Lizibei} -game -nullrhi -DeterministicAudio -UseFixedTimeStep -fps=30 -unattended -nosplash -stdout -SAMusicTest -SANoTraffic -SALimit=170 "$@" ;;   # 片头配乐走查（离线渲染器每帧固定出 1/30 s 音频，帧率必须是 30），录音在 Saved/BouncedWavFiles，再用 check_audio.py 分析
bus) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_bus.py" -unattended -nosplash -AllowCommandletRendering -stdout ;;   # 被撞时用的公交车
mat) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_mat.py" -unattended -nosplash -AllowCommandletRendering -stdout ;;   # 只重建城市材质，不动网格和关卡
ghost) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_ghost_asset.py" -unattended -nosplash -AllowCommandletRendering -stdout ;;   # 夜里的女鬼
cars) "$E" "$P" "$@" -run=pythonscript -script="$D/Scripts/make_cars.py" -unattended -nosplash -AllowCommandletRendering -stdout ;;
play) open -n -a "/Users/Shared/Epic Games/UE_5.9/Engine/Binaries/Mac/UnrealEditor.app" --args "$P" ${MAP:-/Game/Maps/Lizibei} -game -windowed -ResX=1600 -ResY=900 -nosplash "$@" ;;   # 必须用 .app 启动，-Cmd 版窗口拿不到键盘焦点
fps) S=${1:-1.0}; [ $# -gt 0 ] && shift; "$E" "$P" ${MAP:-/Game/Maps/Lizibei} -game -RenderOffscreen -nosound -unattended -nosplash -stdout -ResX=1600 -ResY=900 -ForceRes -SAAuto=1 -SAPace=$S -SAOut=/tmp/fps.csv "$@" ;;
shots) S=${1:-1.0}; [ $# -gt 0 ] && shift; "$E" "$P" ${MAP:-/Game/Maps/Lizibei} -game -RenderOffscreen -nosound -unattended -nosplash -stdout -benchmark -fps=30 -ResX=1600 -ResY=900 -ForceRes -SAAuto=1 -SAPace=$S -SAShots -SAOut=/tmp/shots.csv "$@" ;;
esac
[ "$m" = build ] && "/Users/Shared/Epic Games/UE_5.9/Engine/Build/BatchFiles/Mac/Build.sh" SpeedAwakeningEditor Mac Development -Project="$P" -WaitMutex
true
