"""把一组截图缩成总览图：sheet.py day|night 输出.jpg"""
import sys,glob; from PIL import Image
f=sorted(glob.glob(f'SpeedAwakening/Saved/Shots/{sys.argv[1]}_*.png')); W=Image.new('RGB',(1920,360*((len(f)+2)//3)))
for i,p in enumerate(f): W.paste(Image.open(p).convert('RGB').resize((640,360)),(i%3*640,i//3*360))
W.save(sys.argv[2],quality=88); print(len(f))
