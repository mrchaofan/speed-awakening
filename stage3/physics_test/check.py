"""读 run.sh -cmp 的表，逐条验收：实车误差、三种驱动与马力的可区分性。用法 check.py 对照表.tsv [输出.md]"""
import sys
R=[l.rstrip('\n').split('\t') for l in open(sys.argv[1]) if '\t' in l]; h=R[0]; n=[i for i,x in enumerate(h) if x=='实车']; D={r[0]:r for r in R[1:]}; g=lambda k,c:float(D[k][h.index(c)])
FF=('golf2','santana','p406'); FR=('ae86','e30m3','e46gtr','fd3s','supra'); MR=('nsx','f40'); RR=('p993',); AR=('r34','r35'); AC=('evo9',); AF=('v60',)
O=['| 车 | 0–100 s 实/模 | 极速 | 100–0 m 实/模（口径） | 侧向 g | 转弯直径 m |','|---|---|---|---|---|---|']; bad=[]
def cell(k,a,b,lim,f,tail=''):
    e=a/b-1; over=abs(e)>lim+5e-4; bad.extend([k+' '+tail]*over); return '%s / %s（%+.1f%%）%s'%(f%b,f%a,100*e,' **超**' if over else '')
for k in D:
    ab=D[k][h.index('实车ABS')]=='1'; r=lambda i:float(D[k][n[i]])
    O.append('| %s | %s | %s | %s，%s | %s | %s |'%(k,cell(k,g(k,'控油0-100'),r(0),.08,'%.1f','加速'),cell(k,g(k,'极速'),r(1),.05,'%.0f','极速'),cell(k,g(k,'ABS刹停' if ab else '最佳踏板刹停'),r(2),.06,'%.1f','制动'),'ABS 开' if ab else '无 ABS，最佳踏板',cell(k,g(k,'侧向g'),r(3),.06,'%.2f','侧向'),cell(k,g(k,'转弯直径'),r(4),.08,'%.1f','转弯')))
print('\n'.join(O)); print('\n超出目标：',('、'.join(bad) or '无'))
mx=lambda G,c:max(g(k,c) for k in G); mn=lambda G,c:min(g(k,c) for k in G)
C=[('前驱全油都推头：横摆 ≤0.85×',mx(FF,'全油横摆×')<=.85,mx(FF,'全油横摆×')),('前驱收油都收紧：横摆 ≥1.05×',mn(FF,'收油横摆×')>=1.05,mn(FF,'收油横摆×')),('前驱起步前轮打滑大于后轮 2 m/s 以上',min(g(k,'起步前滑')-g(k,'起步后滑') for k in FF)>=2,min(g(k,'起步前滑')-g(k,'起步后滑') for k in FF)),
 ('横置前驱有扭矩转向跑偏，纵置 santana 没有',min(g(k,'跑偏') for k in('golf2','p406'))>.05>g('santana','跑偏'),min(g(k,'跑偏') for k in('golf2','p406'))),('前置后驱全油车尾滑出：侧偏 ≥5°',mn(FR,'全油β')>=5,mn(FR,'全油β')),('四驱前倾向（v60、evo9）全油不甩尾：侧偏 <3°',mx(AC+AF,'全油β')<3,mx(AC+AF,'全油β')),
 ('四驱偏后（r34、r35）全油侧偏大于 evo9',mn(AR,'全油β')>g('evo9','全油β'),mn(AR,'全油β')),('四驱起步打滑小于同级后驱 supra 的一半',mx(AR+AC,'起步后滑')<g('supra','起步后滑')/2,mx(AR+AC,'起步后滑')),('f40 响应最快档：横摆响应 <0.17 s',g('f40','响应s')<.17,g('f40','响应s')),
 ('后置 993 入弯过快时收油甩尾大于前置后驱均值',g('p993','极限收油β')>sum(g(k,'极限收油β') for k in FR)/len(FR),g('p993','极限收油β')),('小马力可全油：golf2/santana/ae86 键盘全踩打滑 <1.5 m/s',mx(('golf2','santana','ae86'),'全踩滑')<1.5,mx(('golf2','santana','ae86'),'全踩滑')),('大马力后驱全踩明显打滑：e46gtr、supra >3 m/s',mn(('e46gtr','supra'),'全踩滑')>3,mn(('e46gtr','supra'),'全踩滑')),
 ('点按能控住：所有车点按打滑 <1.5 m/s',mx(D,'点按滑')<1.5,mx(D,'点按滑')),('涡轮迟滞 f40 最长、r35/v60 最短',g('f40','起压s')==mx(D,'起压s') and max(g('r35','起压s'),g('v60','起压s'))<min(g(k,'起压s') for k in('supra','fd3s','r34','evo9','f40')),g('f40','起压s'))]
print(); [print('通过' if ok else '未过',t,'　实际 %.2f'%v) for t,ok,v in C]
if len(sys.argv)>2: open(sys.argv[2],'w').write('\n'.join(O)+'\n')
