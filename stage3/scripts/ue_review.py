"""使用本机 UE 5.9 的未打包游戏，在李子坝赛道车库模式抓帧并记录帧间隔。
每个批次使用唯一名称。截图只在 UE 自动退出后转存，现有玩家存档不修改。
"""
import argparse,json,os,re,subprocess,tempfile,time
from pathlib import Path
from PIL import Image, ImageStat
from hashlib import sha256

PROJECT=Path('SpeedAwakening').resolve()
MOVES={'fq':(36,-10,676,0),'rq':(141,-11,657,0),'open':(48,-17,849,2),
       'bay':(149,-17,864,2),'kit':(140,-12,675,0),'ex':(49,-20,1120,1),
       'side':(90,-4,631,0),'face':(14,-9,660,0),'nose':(5,-4,547,0),'rear':(166,-9,649,0)}
def fingerprint(path):
    return sha256(path.read_bytes()).hexdigest() if path.exists() else None

def main(args):
    spec={x['id']:x for x in json.loads((PROJECT/'Content/Data/cars.json').read_text())}
    saved=PROJECT/'Saved'
    garage=saved/'garage.txt'
    before=fingerprint(garage)
    prefix='panels_'+time.strftime('%y%m%d%H%M%S')+'_'+str(os.getpid())
    dest=args.dest
    dest.mkdir(exist_ok=True,parents=True)
    mode=args.mode
    entries={}
    for index,k in enumerate(args.ids or list(spec)):
        c=spec[k]
        for v in args.views.split(','):
            yaw,pitch,dist,state=MOVES[v]
            d=round(dist*(.47+.53*c['L']/4.45))
            name=prefix+'_'+k+'_'+v
            line=f'{name} {k} {yaw} {pitch} {d} 55 {state} 0'
            if v=='kit':
                wing=sum(1 for x in c['parts'] if x.startswith('Spoiler'))
                line+=f' {7+index%4},{1+index%13},{wing},1,1,1,1,1'
            entries[name]=(k,v,line)
    engine=args.engine
    cfg='Lizibei'
    work=Path(args.work)
    work.mkdir(exist_ok=True,parents=True)
    script=(work/(prefix+'.txt')).resolve()
    script.write_text(''.join(x[2]+'\n' for x in entries.values()))
    log=script.with_suffix('.log')
    cmd=[engine,str(PROJECT/'SpeedAwakening.uproject'),'/Game/Maps/'+cfg,'-game','-RenderOffscreen','-nosound',
         '-unattended','-nosplash','-stdout','-ResX=1600','-ResY=900','-ForceRes','-SACarShots='+str(script)]
    if args.no_traffic:cmd.append('-SANoTraffic')
    if args.cores:cmd.append(f'-CoreLimit={args.cores}')
    if mode!='day':cmd.append('-SA'+mode.capitalize())
    print('UE 真实场景',mode,len(entries),'张',log,flush=True)
    with log.open('w') as dst:result=subprocess.run(cmd,stdout=dst,stderr=subprocess.STDOUT)
    if fingerprint(garage)!=before:raise RuntimeError('车库存档已变化，需检查')
    result.check_returncode()
    lines=log.read_text(errors='replace')
    errors=[line[:240] for line in lines.splitlines() if re.search('SA_CAR 缺|SA_CAR 循环|Fatal error|: Error:|Assertion failed',line)]
    if errors:raise RuntimeError(errors[:8])
    metrics=re.findall(r'SA_CAR_REVIEW (\S+) (\S+) (\d+) frames=(\d+) mean_ms=([0-9.]+)',lines)
    means={name:(k,int(mode_id),int(f),float(t)) for name,k,mode_id,f,t in metrics}
    if set(means)!=set(entries):raise ValueError(('抓帧数量不对',set(entries)^set(means)))
    for name,(k,v,line) in entries.items():
        model,mode_id,frames,ms=means[name]
        if k!=model or mode!=['day','dusk','night'][mode_id]:raise ValueError((k,mode,name,means[name]))
        src=saved/'Shots'/f'car_{mode}_{name}.png'
        loc=dest/k
        loc.mkdir(exist_ok=True,parents=True)
        with Image.open(src) as pic:
            if pic.size!=(1600,900) or ImageStat.Stat(pic.convert('L')).stddev[0]<4.:
                raise ValueError('截图尺寸或内容异常 '+str(src))
            pic.convert('RGB').save(loc/f'{mode}_{v}.jpg',quality=96,subsampling=0)
        report=dict(id=k,mode=mode,view=v,args=line.split()[2:],map=cfg,resolution=[1600,900],
                    frames=frames,mean_ms=ms,session=prefix,capture='UnrealEditor-Cmd -game -RenderOffscreen',
                    load_note=args.note,traffic=not args.no_traffic,garage_unchanged=True,png_hash=fingerprint(src))
        (loc/f'{mode}_{v}.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(k,mode,v,ms,'ms')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('ids',nargs='*')
    p.add_argument('--views',default='fq,rq')
    p.add_argument('--mode',choices=('day','night','dusk'),default='day')
    p.add_argument('--no-traffic',action='store_true',help='关闭动态车流以免遮挡车库机位')
    p.add_argument('--cores',type=int,default=0)
    p.add_argument('--note',default='共享本机环境，包含场景和车流')
    p.add_argument('--dest',type=Path,default=Path('stage3/验收/UE'))
    p.add_argument('--work',default=Path(tempfile.gettempdir())/'sa_ue_review')
    p.add_argument('--engine',default=os.getenv('UE_CMD','/Users/Shared/Epic Games/UE_5.9/Engine/Binaries/Mac/UnrealEditor-Cmd'))
    main(p.parse_args())
