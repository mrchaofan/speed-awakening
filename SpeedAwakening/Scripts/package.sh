#!/bin/bash
# 打独立包。用法：package.sh [shipping|dev] [输出目录] [-fix] [-replace] [-full]
#   默认 shipping，输出 <工程>/../打包/<Shipping|Development>_<版本>/速度觉醒.app。目标已存在就停下，不覆盖；确实要换掉再加 -replace（旧包改名保留）。
#   名字以“旧版_”开头的目录是存档，任何情况下都不往里写。打完用 walk_pack.sh 走查。
#   -full 烘焙从头来过（正式版第一次打、或改过不打包名单后用），不加则只烘焙改动过的。
#   -fix 不重新编译和烘焙，只用上次的暂存目录重新组装。暂存目录可用环境变量 STAGE 指定。
# 引擎 5.9 + Xcode 27 打出的 .app 漏掉 Contents/UE（内容包与依赖库），启动即退出，所以这里自己从暂存目录组装。
set -u; D="$(cd "$(dirname "$0")/.." && pwd)"; E="/Users/Shared/Epic Games/UE_5.9/Engine"; C=Shipping; FIX=; REP=; OUT=; IT=-iterate
for a in "$@"; do case "$a" in shipping) C=Shipping ;; dev|development) C=Development ;; -fix) FIX=1 ;; -replace) REP=1 ;; -full) IT= ;; -*) echo "SA_PKG 不认识的参数 $a"; exit 2 ;; *) OUT="$a" ;; esac; done
V=$(sed -n 's/^ProjectVersion=//p' "$D/Config/DefaultGame.ini" | head -1); OUT="${OUT:-$D/../打包/${C}_${V}}"; APP="$OUT/速度觉醒.app"; ST="${STAGE:-$D/Saved/StagedBuilds_$C}"; X=SpeedAwakening; [ $C = Shipping ] && X=SpeedAwakening-Mac-Shipping
case "$OUT/" in /*) ;; *) OUT="$PWD/$OUT"; APP="$OUT/速度觉醒.app" ;; esac
OUTR=$(python3 -I -c 'import os,sys;print(os.path.realpath(sys.argv[1]))' "$OUT"); case "$OUTR/" in */旧版_*/*) echo "SA_PKG $OUTR 是旧版存档目录，不写入"; exit 1 ;; esac
if [ -e "$APP" ] && [ -z "$REP" ]; then echo "SA_PKG 已有 $APP，换一个输出目录，或加 -replace"; exit 1; fi
python3 -I "$D/Scripts/check_pack.py" --static || { echo "SA_PKG 打包前核对没过"; exit 1; }
if [ -z "$FIX" ]; then
	while pgrep -f "UnrealBuildTool.dll" >/dev/null; do sleep 2; done   # 别的工程正在编译时，UBT 互斥会让打包误报 Error_SDKNotFound
	NODBG=; [ $C = Shipping ] && NODBG=-nodebuginfo
	"$E/Build/BatchFiles/RunUAT.sh" BuildCookRun -project="$D/SpeedAwakening.uproject" -noP4 -platform=Mac -clientconfig=$C -build -cook $IT -stage -pak -stagingdirectory="$ST" $NODBG -unattended -utf8output || { echo "SA_PKG 编译或烘焙失败"; exit 1; }
fi
S="$ST/Mac"; [ -d "$S" ] || { echo "SA_PKG 没有暂存目录 $S"; exit 1; }
SRC=$(ls -d "$S"/*.app 2>/dev/null | head -1); [ -n "$SRC" ] || { echo "SA_PKG 暂存目录里没有 .app"; exit 1; }
if [ -e "$APP" ]; then mv "$APP" "$OUT/速度觉醒_旧_$(date +%m%d_%H%M%S).app"; fi
mkdir -p "$OUT"; cp -Rc "$SRC" "$APP" || cp -R "$SRC" "$APP"; K="$APP/Contents"; U="$K/UE"; P="$K/Info.plist"
[ -n "$FIX" ] || cp -c "$D/Binaries/Mac/$X" "$K/MacOS/$X"
X=$(/usr/libexec/PlistBuddy -c "Print CFBundleExecutable" "$P"); [ -x "$K/MacOS/$X" ] || { echo "SA_PKG 缺主程序 $X"; exit 1; }
[ $C = Shipping ] && { strip -S "$K/MacOS/$X" 2>/dev/null || { echo "SA_PKG 去调试符号失败"; exit 1; }; }   # 调试符号里有本机路径与用户名；带符号的原件留在 Binaries/Mac
rm -rf "$U" "$K"/MacOS/*.dylib; mkdir -p "$U"
for x in "$S"/*; do case "$x" in *.app|*/Manifest_*.txt) ;; *) cp -Rc "$x" "$U/" || cp -R "$x" "$U/" ;; esac; done
rm -rf "$U/SpeedAwakening/Binaries/Mac/"*.app "$U/SpeedAwakening/Binaries/Mac/$X" "$U/Engine/Extras/GPUDumpViewer"   # 主程序在 Contents/MacOS，这里是重复的一份
( cd "$U/SpeedAwakening/Content/Data" && rm -f files.lst && stat -f '%N %z' * > /tmp/sa_files_$$ && mv /tmp/sa_files_$$ files.lst )   # 游戏启动时按它核对大小，能认出拷贝一半的文件
# 名称、版本、图标
pl() { /usr/libexec/PlistBuddy -c "Set :$1 $2" "$P" 2>/dev/null || /usr/libexec/PlistBuddy -c "Add :$1 string $2" "$P"; }
pl CFBundleName 速度觉醒; pl CFBundleDisplayName 速度觉醒; pl CFBundleIdentifier com.speedawakening.game; pl CFBundleShortVersionString "$V"; pl CFBundleVersion "$V"; pl CFBundleDevelopmentRegion zh_CN; pl CFBundleIconFile AppIcon
/usr/libexec/PlistBuddy -c "Delete :CFBundleIconName" "$P" 2>/dev/null; cp "$D/Build/Mac/Resources/AppIcon.icns" "$K/Resources/AppIcon.icns"; rm -f "$K/Resources/Assets.car"   # 图标统一用 icns，免得 Assets.car 里的旧图标优先
# 随包组件的许可全文
L="$K/Resources/Licenses"; T="$E/Source/ThirdParty/Licenses"; mkdir -p "$L"
while IFS='|' read -r n f; do [ -f "$T/$f" ] && cp "$T/$f" "$L/$n.txt" || { echo "SA_PKG 缺许可文件 $f"; exit 1; }; done <<'N' || exit 1
FreeType|Freetype2.14.1_License.TXT
Roboto|ROBOTO_License.txt
Droid Sans Fallback|AndroidOpenSourceProject_License.txt
Noto|Noto_License.txt
Ogg|libOgg_v1.3.5.LICENSE.txt
Vorbis|libvorbis_v1.3.7.LICENSE.txt
ICU|ICU_v78.1.license
oneTBB|oneTBB_LICENSE.txt
Vulkan SDK 与 MoltenVK|Vulkan_SDK_Mac.license
ONNX Runtime|Onnxruntime_v1.24.1.license
N
chmod -R u+w "$L"
# 去掉沙盒限制（本机自用），本地签名
find "$U" -name "*.dylib" -exec codesign --force --sign - {} + 2>/dev/null
codesign --force --sign - "$APP" && codesign --verify "$APP" || { echo "SA_PKG 签名失败"; exit 1; }
python3 -I "$D/Scripts/check_pack.py" "$APP" --manifest "$S" && echo "SA_PKG 完成 $APP"
