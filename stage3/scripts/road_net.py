import sys,os,pickle; R="/Users/mi/Desktop/chongqing_racing"; os.chdir(R); sys.dont_write_bytecode=True
sys.path[:0]=[R+"/stage2/scripts","stage1/scripts","stage0/scripts"]; g={"__name__":"make_map"}; s=open(R+"/stage2/scripts/gen_city.py").read(); exec(s[:s.index("exec(src);")],g); exec(g["src"],g); exec(open(R+"/stage2/scripts/junctions.py").read(),g)
pickle.dump(dict(RD=[{k:d[k] for k in("P","Z","W","ds","closed","n","ext")} for d in g["RD"]],EDG=g["EDG"],OPN=g["OPN"],JN=[{k:J[k] for k in("pg","road","z","pts","r")} for J in g["JN"]],c=g["c"] if "c" in g else None,src=g["src"]),open(R+"/stage3/data/roads.pkl","wb"))
print(len(g["RD"]),[(i,len(d["P"]),d["ds"],d["closed"],round(float(d["W"].mean()),1)) for i,d in enumerate(g["RD"])])
