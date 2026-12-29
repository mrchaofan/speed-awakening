"""从本地 GLB 校验报告、实渲图和 UE 截图生成可离线打开的中文验收页。"""
from pathlib import Path
import argparse,json,statistics
from PIL import Image,ImageStat
from front_review import QA,SHOTS,ROOT,NAMES,read
UE=QA/'UE'
def write(dst,data):
    dst.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def require(test,description):
    if not test:raise ValueError(description)
PAIR={'fascia_q':'前灯与杠缝','fascia':'正面近景','front':'正视','fq':'前侧','rq':'后侧','bonnet':'前盖','haunch':'后翼子板'}
VIEWS={'gray_side':'侧视','gray_rear':'后视','gray_top':'俯视','open_op':'前舱与车门','open_opr':'后舱与车门','bay_bay':'前舱近景','bay_boot':'后舱近景','ex_ex':'分解','kit_fq':'改装前侧','kit_rq':'改装后侧','night_fq':'前灯','night_rq':'尾灯','zebra_fq':'前部斑马纹','zebra_rq':'后部斑马纹','cabin_driver':'座舱'}
UE_VIEWS={'day_nose':'车头','day_fq':'前侧','day_rq':'后侧','night_fq':'前灯','night_rq':'尾灯','day_open':'开盖','day_bay':'后舱','day_ex':'分解','day_kit':'改装'}
def main(preview=False):
    q=read(QA/'总览.json')
    registry=read(ROOT/'车型档案.json')
    engine=read(QA/'引擎读回.json')
    if not preview:
        require(not any(q['issues'].values()) and not engine['geometry_issues'],'存在未完成的专项检查')
        ue=engine['UE']
        require(ue and not ue['invalid'] and not ue['mismatches'] and ue['verified_crc']==ue['buffers'],'未验证当前 UE 内容')
    data={}
    geometry={}
    metrics={}
    inventory={}
    frames=0
    for k,title in NAMES.items():
        folder=Path('Models/Cars')/k
        C=read(folder/'car.json')
        s=C['info']
        r=q['cars'][k]
        specs=registry[k]
        a=[round(1000*s[w]) for w in 'LWH']+[round(1000*(s['wx'][1]-s['wx'][0]))]
        b=[specs[w+'_mm'] for w in ['length','width','height','wheelbase']]
        lamp=read(QA/'灯座'/(k+'.json'))
        n=sum(len(h['lenses']) for h in lamp['assemblies'].values())
        port=read(QA/'前围'/(k+'.json'))
        case=list(lamp['case_contacts'])
        if not preview:
            require(not (lamp['optical_intersections'] or case or lamp['warnings'] or port['foreign'] or r['blocked']),k+' 灯座或前围')
            require(not r['plates'] or port['plate']['ratio']>=1.35,k+' 前牌照')
        with open(QA/'曲面'/(k+'.json')) as f:geo=json.load(f)
        geometry[k]={'网格':dict(外壳三角面=geo['topology']['triangles'],源采样面数=geo['source_tris'],
                最终外板匹配面积百分比=geo['glb_skin']['area_pct'],已匹配外板弦高毫米=geo['glb_error']['dense_distance_mm'],
                法线偏差度=geo['glb_error']['shading_angle_deg']),'源曲面':geo['source'],'最终离散面连续性':geo['continuity_glb']}
        metrics[k]={}
        for key in UE_VIEWS:
            path=UE/k/(key+'.jpg')
            expected=key in list(UE_VIEWS)[:5] or k in ('e46gtr','f40','v60','p993','r35','p406')
            if not expected:continue
            if preview and not path.exists():continue
            stat=read(path.with_suffix('.json'))
            if not preview:
                require(stat['id']==k and stat['garage_unchanged'] and stat['resolution']==[1600,900],str(path))
                require(path.stat().st_mtime>(ROOT/'export'/(k+'.bin')).stat().st_mtime,'旧游戏截图 '+str(path))
            metrics[k][key]=stat['mean_ms']
        singles=dict(VIEWS)
        pairs=dict(PAIR)
        if k=='e46gtr':
            singles.update(open_grille_open='双肾格栅随动')
            pairs.update(grille='双肾格栅',grille_front='格栅正视',grille_low='格栅仰视')
        images=[state+'_'+name for name in pairs for state in ('gray','day')]+list(singles)
        if not preview:
            model_time=max(path.stat().st_mtime_ns for path in folder.glob('*.glb'))
            for im in images:
                path=SHOTS/k/(im+'.png')
                require(path.stat().st_mtime_ns>=model_time,'渲染早于独立模型 '+str(path))
                with Image.open(path) as src:
                    require(src.width>=1200 and abs(src.width*9/16-src.height)<1,str(path))
                    thumb=src.convert('L').resize((128,72))
                    require(ImageStat.Stat(thumb).stddev[0]>4.0,'疑似空镜头 '+str(path))
            require((QA/'对照'/(k+'.jpg')).is_file(),k+' 对照图缺失')
        frames+=len(images)
        inv=read(QA/'装配'/(k+'_parts.json'))
        inventory[k]=dict(reference_mm=b,design_mm=a,difference_mm=[x-y for x,y in zip(a,b)],
            stock_primitives=inv['stock_primitives'],closed_parts=len([p for p in C['parts'] if not p['optional']]),
            glb_files=inv['glb_files'],logical_materials=sorted({m for p in inv['parts'].values() for m in p['slots']}),
            texture_bytes=sum(x.stat().st_size for x in (ROOT/'tex').glob('T_'+k+'_*.png')),
            plate=port.get('plate'),lens_count=n,case_contacts=case,seal_contacts=len(lamp['seal_contacts']))
        data[k]=dict(title=title,full=r['model'],ref=b,dimensions=a,parts=[[p['name'],p['title'],p['parent'] or '',p['open_deg'],p['tris'],p['optional']] for p in C['parts']],
            mounts=r['mounts'],lod=[level['tris'] for level in r['levels']],pair=pairs,views=singles,
            game={key:UE_VIEWS[key] for key in metrics[k]},lenses=n,ports=list(port['openings']),
            coverage=r['coverage_pct'],iou=r['reference_iou'],err=r['reference_p95_mm'],housing=case,
            samples=metrics[k],plates=r['plates'],gap=r['gap_mm'])
    ms=[x for d in metrics.values() for x in d.values()]
    result=dict(ids=data,shots=frames,game=len(ms),summary=q['summary'],engine=engine['summary'])
    if not preview:
        write(ROOT/'曲面检查.json',geometry)
        write(QA/'交付核对.json',dict(cars=inventory,cycles_frames=frames,ue_frames=len(ms),mean_frame_intervals_ms=metrics,
            median_of_capture_means_ms=statistics.median(ms),capture_note='车库抓帧前各取 40 帧，关闭动态交通，同机有渲染负载。帧间隔仅描述测试条件。'))
    template=Path(__file__).with_name('gallery.html').read_text()
    (QA/('preview.html' if preview else 'index.html')).write_text(template.replace('/*DATA*/',json.dumps(result,ensure_ascii=False).replace('</','<\\/')))
    print(len(data),'辆车',frames,'张 Cycles',len(ms),'张 UE')
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview',action='store_true')
    main(parser.parse_args().preview)
