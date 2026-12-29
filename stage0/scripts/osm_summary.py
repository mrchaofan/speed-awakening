import json, collections
E = json.load(open("stage0/data/osm_raw.json"))["elements"]
print("要素", len(E))
R = {"motorway","trunk","primary","secondary","tertiary","residential","unclassified","service"}
print("车站:")
for e in E:
    if e["type"] == "node": print(" ", e["tags"].get("name"), e["lat"], e["lon"])
g = collections.defaultdict(list)
for e in E:
    t = e.get("tags", {})
    if e["type"] == "way" and t.get("highway","").replace("_link","") in R: g[t.get("name","(无名)")].append(e)
for k, ws in sorted(g.items(), key=lambda x: -len(x[1]))[:60]:
    P = [p for w in ws for p in w["geometry"]]
    print(k, len(ws), sorted({w["tags"]["highway"] for w in ws}), "lat %.4f-%.4f lon %.4f-%.4f" % (min(p["lat"] for p in P), max(p["lat"] for p in P), min(p["lon"] for p in P), max(p["lon"] for p in P)), "layer", sorted({w["tags"].get("layer","0") for w in ws}))
