"""按真车尺寸画四视图底板（外框、地面线、轮子圆）→ stage3/ref/tpl_*.png 与提示词，供图生图填车"""
import sys; sys.path.insert(0,"stage3/scripts"); from car_defs import *; from PIL import Image,ImageDraw
for k,c in C.items():
    m=Image.new("RGB",(VW,VH),(214,214,214)); d=ImageDraw.Draw(m); Y=layout(c); S=SC; box=(168,172,178); w=c["W"]*S; g=c["GC"]*S
    x,y=Y["side"]; d.rectangle((x,y-c["H"]*S,x+c["L"]*S,y-g),fill=box)
    for dx,r in((c["L"]-c["FO"],c["RF"]),(c["L"]-c["FO"]-c["WB"],c["RR"])): cx=x+dx*S; d.ellipse((cx-r*S,y-2*r*S,cx+r*S,y),fill=(40,40,42)); d.ellipse((cx-r*S*.66,y-r*S*1.66,cx+r*S*.66,y-r*S*.34),fill=(150,150,155))
    x,y=Y["top"]; d.rectangle((x,y-w/2,x+c["L"]*S,y+w/2),fill=box)
    for n in("front","rear"): x,y=Y[n]; d.rectangle((x-w/2,y-c["H"]*S,x+w/2,y-g),fill=box); [d.rectangle((x+s*(w/2-.12*S)-.11*S,y-.3*S,x+s*(w/2-.12*S)+.11*S,y),fill=(40,40,42)) for s in(-1,1)]
    m.save(f"stage3/ref/tpl_{k}.png")
    open(f"stage3/ref/{k}.txt","w").write(f"Car blueprint reference sheet. The input shows four grey boxes with exact real dimensions at one common scale. Replace every box with a photorealistic orthographic (no perspective, telephoto, no lens distortion) view of the same car, {c['d']}. Top left box: exact side view, car nose pointing RIGHT, wheels exactly on the two dark circles. Bottom left box: exact top view from above, nose pointing RIGHT. Top right box: exact front view. Bottom right box: exact rear view. Each view must exactly fill its box in width and height (the car touches all four box edges; door mirrors may stick out). Accurate real proportions and real details of this model: panel gaps, lamps, grille, door handles, glass, trims. Perfectly even soft diffuse studio lighting, matte clean paint WITHOUT reflections or highlights, dark tinted glass, no shadows, plain uniform light grey background. No text, no logos, no badges, no stickers, blank dark number plate, no dimension lines, no people.")
