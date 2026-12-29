"""从独立模型读回并渲染验收图，batch 每个状态用独立的 Blender 会话，避免沿用材质。
python stage3/scripts/review.py [车型...] --modes gray,day --workers 2
"""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import subprocess,os,sys,shutil,argparse,tempfile
from PIL import Image
import assemble,export_cars

STATES={
    'gray':({'CLAY':'4'},'fq rq side front rear top bonnet haunch fascia fascia_q'),
    'day':({},'fq rq front bonnet haunch fascia fascia_q'),
    'zebra':({'CLAY':'3'},'fq rq'),
    'open':({'OPEN':'1','POPA':'1'},'op opr'),
    'night':({'POPA':'1'},'night fq rq'),
    'ex':({'EXPLODE':'1'},'ex'),
    'kit':({'KIT':'1'},'fq rq'),
    'shell':({'CLAY':'1'},'fq rq'),
    'cabin':({},'driver'),
    'bay':({'OPEN':'1','POPA':'1'},'bay boot'),
    'turn':({'STEER':'32','SPIN':'52','SUSP':'.030'},'fq')}
DEFAULT='gray,day,zebra,open,night,ex,kit'
def renderer():
    mac='/Applications/Blender.app/Contents/MacOS/Blender'
    return os.environ.get('BLENDER') or shutil.which('blender') or mac

def run(k,state,out,views=None,width=1536,samples=16,threads=5,color='auto',legacy=False):
    flags,backup=STATES[state]
    views=views or backup.split()
    if k=='e46gtr' and views==backup.split():
        if state in ('gray','day'):views+=['grille_low','grille','grille_front']
        if state=='open':views+=['grille_open']
    if state=='night' and 'night' not in views:views=['night']+list(views)
    folder=Path(out) if legacy else Path(out)/k
    folder.mkdir(parents=True,exist_ok=True)
    prefix=folder/('r_'+k if legacy else state)
    env=os.environ.copy()
    if not legacy:
        for v in ('OPEN','POPA','SPIN','STEER','SUSP','EXPLODE','KIT','CLAY'):env.pop(v,None)
    env.update(flags)
    env.update(WIDTH=str(width),SAMPLES=str(samples),SA_RENDERER=env.get('SA_RENDERER','cycles'))
    if color=='auto':color=','.join(map(str,export_cars.CLR[k]))
    with tempfile.TemporaryDirectory(prefix='sa_view_') as tmp:
        env['ASM_FILE']=str(Path(tmp)/'scene.npz')
        subprocess.run([sys.executable,'stage3/scripts/assemble.py',k],env=env,check=True,stdout=subprocess.DEVNULL)
        opts=[renderer(),'-b','--factory-startup','-t',str(threads),'--python-exit-code','1','-P','stage3/scripts/bl_car.py',
              '--',k,str(prefix),color,*views]
        log=subprocess.run(opts,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        if log.returncode:raise RuntimeError((k,state,log.stdout[-1800:]))
    files=[Path(str(prefix)+'_'+v+'.png') for v in views if v!='night']
    for p in files:
        with Image.open(p) as im:
            if im.size!=(width,round(width*9/16)):raise ValueError('尺寸不对 '+str(p))
            im.verify()
    if legacy:
        stack=Image.new('RGB',(width,len(files)*round(width*9/16)))
        for i,p in enumerate(files):
            with Image.open(p) as img:stack.paste(img,(0,i*img.height))
        stack.save(str(prefix)+'.png')
    print(k,state,len(files),'张',flush=True)

if __name__=='__main__':
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('ids',nargs='*',default=list(export_cars.CLR))
    a.add_argument('--modes',default=DEFAULT)
    a.add_argument('--views',nargs='+')
    a.add_argument('--out',default='stage3/shots')
    a.add_argument('--width',type=int,default=int(os.getenv('WIDTH',1536)))
    a.add_argument('--samples',type=int,default=int(os.getenv('SAMPLES',16)))
    a.add_argument('--threads',type=int,default=5)
    a.add_argument('--workers',type=int,default=2)
    a.add_argument('--legacy',action='store_true')
    a.add_argument('--color',default='auto')
    args=a.parse_args()
    jobs=[(k,state) for state in args.modes.split(',') for k in args.ids]
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        tasks=[pool.submit(run,k,m,args.out,args.views,args.width,args.samples,args.threads,args.color,args.legacy) for k,m in jobs]
        for f in tasks:f.result()
