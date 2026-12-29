"""零件分割图提示词 → stage3/ref/{id}_seg.txt；色表 PAL 供建模脚本读标签"""
import sys; sys.path.insert(0,"stage3/scripts"); from car_defs import *
PAL=dict(hood=("pure red",(255,0,0)),door=("pure green",(0,255,0)),fender=("pure blue",(0,0,255)),quarter=("yellow",(255,255,0)),
 bumper=("magenta",(255,0,255)),roof=("orange",(255,128,0)),trunk=("purple",(128,0,255)),glass=("cyan",(0,255,255)),
 headlight=("white",(255,255,255)),taillight=("dark red",(128,0,0)),grille=("black",(0,0,0)),wheel=("dark grey",(80,80,80)),
 skirt=("dark green",(0,110,0)),mirror=("pink",(255,150,200)),wing=("brown",(130,80,30)))
if __name__=="__main__":
    n=lambda k:PAL[k][0]
    for k in C:
        open(f"stage3/ref/{k}_seg.txt","w").write(f"Convert this four-view car sheet into a flat part segmentation map, pixel aligned with the input: every outline, panel gap and lamp edge must stay at exactly the same position and size. Fill every part with ONE uniform flat colour, no shading, no gradients, no texture, no outlines, no text. Colours: front hood / bonnet panel = {n('hood')}; every side door metal panel = {n('door')}; front fenders (between front bumper and front door, around front wheel) and A-pillar base = {n('fender')}; rear quarter panels (behind the last door, around rear wheel) including C-pillars and window frames = {n('quarter')}; front bumper and rear bumper including splitter and diffuser = {n('bumper')}; roof = {n('roof')}; trunk lid / tailgate / engine cover metal panel = {n('trunk')}; all windows and windscreens = {n('glass')}; headlights and front indicators = {n('headlight')}; tail lights = {n('taillight')}; grilles, air intakes, vents, exhaust tips and number plates = {n('grille')}; wheels and tyres = {n('wheel')}; side skirts / sills below the doors = {n('skirt')}; door mirrors = {n('mirror')}; rear wing / spoiler with its supports = {n('wing')}; background everywhere = light grey (214,214,214).")
