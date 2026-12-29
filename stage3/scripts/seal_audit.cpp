// 漏面审计的射线核心：两级包围盒树，多线程。由 seal_audit.py 编译调用。
// 读 场景.bin（下面 load 的格式），写 漏点.bin。单位米，坐标系同 UE（y 已取反）；看得见的一侧 = -cross(b-a,c-a)。
#include <algorithm>
#include <atomic>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>
using namespace std;
struct V3 { float x, y, z; };
static V3 operator-(V3 a, V3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
static V3 operator+(V3 a, V3 b) { return {a.x+b.x, a.y+b.y, a.z+b.z}; }
static V3 operator*(V3 a, float s) { return {a.x*s, a.y*s, a.z*s}; }
static float dot(V3 a, V3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
static V3 cross(V3 a, V3 b) { return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x}; }
struct Box { V3 lo{1e30f,1e30f,1e30f}, hi{-1e30f,-1e30f,-1e30f};
	void add(V3 p) { lo={min(lo.x,p.x),min(lo.y,p.y),min(lo.z,p.z)}; hi={max(hi.x,p.x),max(hi.y,p.y),max(hi.z,p.z)}; }
	void add(const Box& b) { add(b.lo); add(b.hi); }
	float area() const { V3 d=hi-lo; return d.x<0?0:d.x*d.y+d.y*d.z+d.z*d.x; } };
struct Node { Box b; int l, n; };          // n>0 叶：l 起始；n==0 内部：左子 l，右子 l+1
struct Bvh {
	vector<Node> N; vector<int> I;
	void build(const vector<Box>& B) {
		int n=(int)B.size(); I.resize(n); for (int i=0;i<n;++i) I[i]=i; N.clear(); N.reserve(max(1,n)); N.push_back({}); if (!n) { N[0].n=0; N[0].l=-1; return; }
		vector<V3> C(n); for (int i=0;i<n;++i) C[i]=(B[i].lo+B[i].hi)*.5f;
		struct T { int k,a,b; }; vector<T> S{{0,0,n}};
		while (!S.empty()) {
			T t=S.back(); S.pop_back(); Box bb,cb; for (int i=t.a;i<t.b;++i) { bb.add(B[I[i]]); cb.add(C[I[i]]); } N[t.k].b=bb; int m=t.b-t.a;
			auto leaf=[&]{ N[t.k].l=t.a; N[t.k].n=m; }; if (m<=4) { leaf(); continue; }
			V3 e=cb.hi-cb.lo; int ax=e.x>e.y?(e.x>e.z?0:2):(e.y>e.z?1:2); auto g=[ax](V3 p){ return ax==0?p.x:ax==1?p.y:p.z; }; float lo=g(cb.lo), w=g(e); int mid;
			if (w<1e-6f) { mid=(t.a+t.b)/2; }
			else {
				constexpr int K=12; Box bn[K]; int cn[K]={}; for (int i=t.a;i<t.b;++i) { int q=min(K-1,int((g(C[I[i]])-lo)/w*K)); bn[q].add(B[I[i]]); ++cn[q]; }
				float R[K]; Box r; int c=0; for (int q=K-1;q>0;--q) { if (cn[q]) r.add(bn[q]); c+=cn[q]; R[q]=r.area()*c; } Box l; c=0; float best=FLT_MAX; int bq=1; for (int q=1;q<K;++q) { if (cn[q-1]) l.add(bn[q-1]); c+=cn[q-1]; float f=l.area()*c+R[q]; if (c&&c<m&&f<best) best=f,bq=q; }
				mid=int(partition(I.begin()+t.a,I.begin()+t.b,[&](int i){ return min(K-1,int((g(C[i])-lo)/w*K))<bq; })-I.begin()); if (mid==t.a||mid==t.b) mid=(t.a+t.b)/2;
			}
			int c=(int)N.size(); N[t.k].l=c; N[t.k].n=0; N.push_back({}); N.push_back({}); S.push_back({c,t.a,mid}); S.push_back({c+1,mid,t.b});
		}
	}
};
static bool slab(const Box& b, V3 o, V3 iv, float tm, float& t0) {
	float a=(b.lo.x-o.x)*iv.x, c=(b.hi.x-o.x)*iv.x, lo=min(a,c), hi=max(a,c); a=(b.lo.y-o.y)*iv.y; c=(b.hi.y-o.y)*iv.y; lo=max(lo,min(a,c)); hi=min(hi,max(a,c)); a=(b.lo.z-o.z)*iv.z; c=(b.hi.z-o.z)*iv.z; lo=max(lo,min(a,c)); hi=min(hi,max(a,c)); t0=max(lo,0.f); return hi>=t0*.99999f && t0<tm; }
struct Tri { V3 a, e1, e2; };
struct Mesh { vector<Tri> T; vector<uint8_t> f; Bvh b; int base; };          // f: 1=双面/镂空材质 2=水面
struct Hit { float f=1e9f, b=1e9f; int ft=-1, bt=-1, fi=-1, bi=-1; };          // 最近正面、最近背面
static V3 inv(V3 d) { auto g=[](float x){ return 1.f/(fabsf(x)<1e-9f?(x<0?-1e-9f:1e-9f):x); }; return {g(d.x),g(d.y),g(d.z)}; }
static void hitMesh(const Mesh& M, V3 o, V3 d, Hit& h, int inst) {
	V3 iv=inv(d); int st[96], sp=0; float t0; if (M.b.N[0].l<0||!slab(M.b.N[0].b,o,iv,h.f,t0)) return; st[sp++]=0;
	while (sp) {
		const Node& n=M.b.N[st[--sp]];
		if (n.n) { for (int i=n.l;i<n.l+n.n;++i) { int k=M.b.I[i]; if (M.f[k]&1) continue; const Tri& T=M.T[k]; V3 p=cross(d,T.e2); float q=dot(T.e1,p); if (fabsf(q)<1e-12f) continue; float iq=1/q; V3 s=o-T.a; float u=dot(s,p)*iq; if (u<-1e-6f||u>1.000001f) continue; V3 r=cross(s,T.e1); float v=dot(d,r)*iq; if (v<-1e-6f||u+v>1.000001f) continue; float t=dot(T.e2,r)*iq; if (t<1e-3f) continue;
			// q=dot(e1,cross(d,e2))= -dot(d,cross(e1,e2)) = dot(d,可见法线)；<0 为正面
			bool front=q<0; if (front) { if (t<h.f) h.f=t,h.ft=k,h.fi=inst; } else if (t<h.b) h.b=t,h.bt=k,h.bi=inst; } }
		else { float a,b; bool x=slab(M.b.N[n.l].b,o,iv,h.f,a), y=slab(M.b.N[n.l+1].b,o,iv,h.f,b); if (x&&y) { if (a<b) st[sp++]=n.l+1,st[sp++]=n.l; else st[sp++]=n.l,st[sp++]=n.l+1; } else if (x) st[sp++]=n.l; else if (y) st[sp++]=n.l+1; }
	}
}
// 镜像实例：引擎会同时反转剔除方向，所以在局部空间里判正反面，不用另外处理
struct Inst { int m; float M[12], W[12]; };          // M 局部→世界，W 逆
static V3 mulP(const float* m, V3 p) { return {m[0]*p.x+m[1]*p.y+m[2]*p.z+m[3], m[4]*p.x+m[5]*p.y+m[6]*p.z+m[7], m[8]*p.x+m[9]*p.y+m[10]*p.z+m[11]}; }
static V3 mulV(const float* m, V3 p) { return {m[0]*p.x+m[1]*p.y+m[2]*p.z, m[4]*p.x+m[5]*p.y+m[6]*p.z, m[8]*p.x+m[9]*p.y+m[10]*p.z}; }
static vector<Mesh> Ms; static vector<Inst> In; static Bvh Top;
static Hit trace(V3 o, V3 d) {
	Hit h; hitMesh(Ms[0],o,d,h,-1); V3 iv=inv(d); int st[96], sp=0; float t0; if (Top.N[0].l<0||!slab(Top.N[0].b,o,iv,h.f,t0)) return h; st[sp++]=0;
	while (sp) { const Node& n=Top.N[st[--sp]]; if (!slab(n.b,o,iv,h.f,t0)) continue;
		if (n.n) for (int i=n.l;i<n.l+n.n;++i) { int k=Top.I[i]; const Inst& I=In[k]; hitMesh(Ms[I.m],mulP(I.W,o),mulV(I.W,d),h,k); }
		else { float a,b; bool x=slab(Top.N[n.l].b,o,iv,h.f,a), y=slab(Top.N[n.l+1].b,o,iv,h.f,b); if (x&&y) { if (a<b) st[sp++]=n.l+1,st[sp++]=n.l; else st[sp++]=n.l,st[sp++]=n.l+1; } else if (x) st[sp++]=n.l; else if (y) st[sp++]=n.l+1; } }
	return h;
}
template<class T> static vector<T> rd(FILE* f, size_t n) { vector<T> v(n); if (n&&fread(v.data(),sizeof(T),n,f)!=n) { fprintf(stderr,"场景文件不完整\n"); exit(2); } return v; }
struct Out { float o[3], d[3], tb, tf; int kind, tri, inst, ray; };          // kind 1 背面 2 地平线以下见天 3 看到水面（是否在陆地底下由脚本判）
int main(int c, char** a) {
	FILE* f=fopen(a[1],"rb"); if (!f) return 1; int nm=rd<int>(f,1)[0]; Ms.resize(nm); vector<vector<Box>> B(nm);
	for (int m=0;m<nm;++m) { int n=rd<int>(f,1)[0]; auto P=rd<float>(f,size_t(n)*9); Ms[m].f=rd<uint8_t>(f,n); Ms[m].T.resize(n); B[m].resize(n); for (int i=0;i<n;++i) { V3 p[3]; memcpy(p,&P[size_t(i)*9],36); Ms[m].T[i]={p[0],p[1]-p[0],p[2]-p[0]}; for (V3 q:p) B[m][i].add(q); } }
	int ni=rd<int>(f,1)[0]; In.resize(ni); for (int i=0;i<ni;++i) { In[i].m=rd<int>(f,1)[0]; auto q=rd<float>(f,24); memcpy(In[i].M,q.data(),48); memcpy(In[i].W,q.data()+12,48); }
	int mode=rd<int>(f,1)[0]; int nr=rd<int>(f,1)[0]; auto R=rd<float>(f,size_t(nr)*(mode?6:3)); int nd=rd<int>(f,1)[0]; auto Dr=rd<float>(f,size_t(nd)*3); fclose(f);
	int nt=max(1,(int)thread::hardware_concurrency()-1); { atomic<int> k{0}; vector<thread> W; for (int t=0;t<nt;++t) W.emplace_back([&]{ for (int m;(m=k++)<nm;) Ms[m].b.build(B[m]); }); for (auto& t:W) t.join(); }
	vector<Box> ib(ni); for (int i=0;i<ni;++i) { const Box& b=Ms[In[i].m].b.N[0].b; for (int k=0;k<8;++k) ib[i].add(mulP(In[i].M,{k&1?b.hi.x:b.lo.x,k&2?b.hi.y:b.lo.y,k&4?b.hi.z:b.lo.z})); } Top.build(ib);
	// 背面后 3 cm（加距离 0.2%）内就有正面：薄板或背靠背双面，画面上没有差别，不算漏
	// 逐射线：mode 0 视点×方向（每视点绕竖轴随机转）；mode 1 指定 起点+方向；mode 2 同 1 但全部写出
	vector<vector<Out>> O(nt); atomic<int> k{0}; vector<thread> W;
	for (int t=0;t<nt;++t) W.emplace_back([&,t]{ for (int s;(s=k.fetch_add(64))<nr;) for (int i=s;i<min(nr,s+64);++i) {
		int m=mode?1:nd; float ang=float((i*2654435761u)>>8)*3.7450704e-7f, ca=cosf(ang), sa=sinf(ang);
		for (int j=0;j<m;++j) { V3 o,d; if (mode) { const float* q=&R[size_t(i)*6]; o={q[0],q[1],q[2]}; d={q[3],q[4],q[5]}; } else { const float* q=&R[size_t(i)*3]; o={q[0],q[1],q[2]}; const float* e=&Dr[size_t(j)*3]; d={e[0]*ca-e[1]*sa,e[0]*sa+e[1]*ca,e[2]}; }
			Hit h=trace(o,d); int kind=h.bt>=0&&h.b<h.f-.03f-.002f*h.b?1:h.ft<0&&d.z<-.004f?2:h.fi<0&&h.ft>=0&&(Ms[0].f[h.ft]&2)?3:0; if (!kind&&mode<2) continue; bool bk=kind==1;
			O[t].push_back({{o.x,o.y,o.z},{d.x,d.y,d.z},h.bt>=0&&h.b<h.f?h.b:1e9f,h.f,kind,bk?h.bt:h.ft,bk?h.bi:h.fi,mode?i:i*nd+j}); } } });
	for (auto& t:W) t.join(); FILE* g=fopen(a[2],"wb"); size_t n=0; for (auto& v:O) { fwrite(v.data(),sizeof(Out),v.size(),g); n+=v.size(); } fclose(g); printf("射线 %lld 漏 %zu\n",(long long)nr*(mode?1:nd),n);
}
