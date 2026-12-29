"""取参考照片缩略图（仅供建模参考，不进游戏；作者与授权见 commons_index.json）"""
import urllib.request,urllib.parse,json,time
idx=json.load(open('stage0/reference/commons_index.json'))
N=["File:Building of Liziba Station, 2017-09-21.jpg","File:李子坝站外景.jpg","File:李子坝站外景 2244.jpg","File:李子坝站列车穿楼而过 2272.jpg","File:嘉陵江-李子坝站 2391.jpg","File:View from Liziba Station 1.jpg","File:View from Liziba Station 3.jpg","File:李子坝2.jpg","File:20230624 重庆轨道交通李子坝站 01.jpg","File:Liziba Station 20180430 164424.jpg","File:重庆轻轨李子坝站.jpg","File:CRT Line 2 The 8-car Train Arriving at Liziba Station 20230704.jpg"]
H={'User-Agent':'map-research-script/0.1'}
q=urllib.parse.urlencode({'action':'query','format':'json','prop':'imageinfo','iiprop':'url','iiurlwidth':960,'titles':'|'.join(N)})
r=json.load(urllib.request.urlopen(urllib.request.Request('https://commons.wikimedia.org/w/api.php?'+q,headers=H),timeout=30))
for p in r['query']['pages'].values():
    if 'imageinfo' not in p: print('缺',p['title']);continue
    u=p['imageinfo'][0]['thumburl']; i=[n for n in range(len(N)) if N[n]==p['title']][0]
    for k in range(3):
        try:
            open(f'stage0/reference/photos/{i:02d}.jpg','wb').write(urllib.request.urlopen(urllib.request.Request(u,headers=H),timeout=30).read()); break
        except Exception as e: print(i,e); time.sleep(4)
    time.sleep(.6)
