#!/bin/bash
# 固定机位截图：cams.sh day|dusk|night ... ；输出 Saved/Shots/cam_*.png 并拼总览 /tmp/cam_*.jpg
cd "$(dirname "$0")/../.."
for t in "$@"; do f=; [ $t = night ] && f=-SANight; [ $t = dusk ] && f=-SADusk
"/Users/Shared/Epic Games/UE_5.9/Engine/Binaries/Mac/UnrealEditor-Cmd" "$PWD/SpeedAwakening/SpeedAwakening.uproject" ${MAP:-/Game/Maps/Lizibei} -game -RenderOffscreen -nosound -unattended -nosplash -stdout -ResX=1600 -ResY=900 -ForceRes -SACams="$PWD/${CAMS:-stage2/cams.txt}" $f > /tmp/cam_$t.log 2>&1
grep -E "SA_C|Fatal|Ensure" /tmp/cam_$t.log | sed 's/.*Display: //' | cut -c1-200
.venv/bin/python - $t <<'P'
import sys,glob; from PIL import Image
t=sys.argv[1]; n=[l.split()[0] for l in open(__import__('os').environ.get('CAMS','stage2/cams.txt')) if l.strip()]; W=Image.new('RGB',(1920,540*((len(n)+1)//2)))
for i,k in enumerate(n):
    try: W.paste(Image.open(f'SpeedAwakening/Saved/Shots/cam_{t}_{k}.png').convert('RGB').resize((960,540)),(i%2*960,i//2*540))
    except Exception as e: print(k,e)
W.save(f'/tmp/cam_{t}.jpg',quality=88)
P
done
