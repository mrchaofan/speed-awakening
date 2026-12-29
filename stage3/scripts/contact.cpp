// 三角网格检查（米）。BVH 只加速候选查询，最终做线段与三角形求交。
// 只记录穿过表面的交线，不将共面接触、共享顶点或边长为零的触点计为穿透。
#include <algorithm>
#include <vector>
#include <cmath>
#include <limits>
#include <numeric>
#include <cstdint>

struct V {
    double x,y,z;
    double operator[](int i) const {return i==0?x:i==1?y:z;}
    V operator+(V b) const {return {x+b.x,y+b.y,z+b.z};}
    V operator-(V b) const {return {x-b.x,y-b.y,z-b.z};}
    V operator*(double t) const {return {x*t,y*t,z*t};}
    double dot(V b) const {return x*b.x+y*b.y+z*b.z;}
    V cross(V b) const {return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
    double size2() const {return dot(*this);}
};
struct Box {
    V l={1e20,1e20,1e20},u={-1e20,-1e20,-1e20};
    void add(V p) {
        l={std::min(l.x,p.x),std::min(l.y,p.y),std::min(l.z,p.z)};
        u={std::max(u.x,p.x),std::max(u.y,p.y),std::max(u.z,p.z)};
    }
    bool overlap(const Box &b) const {
        return l.x<=b.u.x && u.x>=b.l.x && l.y<=b.u.y && u.y>=b.l.y && l.z<=b.u.z && u.z>=b.l.z;
    }
    double dist2(V p) const {
        auto gap=[](double a,double b,double c){return std::max(std::max(a-c,c-b),0.);};
        return V{gap(l.x,u.x,p.x),gap(l.y,u.y,p.y),gap(l.z,u.z,p.z)}.size2();
    }
};
struct Tri {
    V a,b,c;
    Box box() const {Box bb;bb.add(a);bb.add(b);bb.add(c);return bb;}
    V centroid() const {return (a+b+c)*(1./3.);}
    bool segment(V p,V q,V &hit) const {
        V d=q-p,e1=b-a,e2=c-a,h=d.cross(e2);
        double det=h.dot(e1);
        if(std::abs(det)<1e-18) return false;
        V s=p-a;
        double u=s.dot(h)/det;
        if(u< -1.e-8||u>1+1.e-8)return false;
        V r=s.cross(e1);
        double v=d.dot(r)/det;
        if(v< -1.e-8||u+v>1+1.e-8)return false;
        double t=e2.dot(r)/det;
        if(t<1.e-7||t>1.-1.e-7)return false;
        hit=p+d*t;return true;
    }
    bool cut(const Tri& other,V &p,V &q) const {
        V pts[6];int n=0;
        if(segment(other.a,other.b,pts[n]))++n;
        if(segment(other.b,other.c,pts[n]))++n;
        if(segment(other.c,other.a,pts[n]))++n;
        if(other.segment(a,b,pts[n]))++n;
        if(other.segment(b,c,pts[n]))++n;
        if(other.segment(c,a,pts[n]))++n;
        if(n<2)return false;
        double best=1.e-14;
        for(int i=0;i<n;++i) for(int j=i+1;j<n;++j) {
            double d=(pts[j]-pts[i]).size2();
            if(d>best){best=d;p=pts[i];q=pts[j];}
        }
        return best>1.e-14;
    }
    V closest(V p) const {
        V e0=b-a,e1=c-a,v=p-a;
        const double d1=e0.dot(v),d2=e1.dot(v);
        if(d1<=0 && d2<=0)return a;
        V bp=p-b;
        const double d3=e0.dot(bp),d4=e1.dot(bp);
        if(d3>=0 && d4<=d3)return b;
        const double vc=d1*d4-d3*d2;
        if(vc<=0 && d1>=0 && d3<=0)return a+e0*(d1/(d1-d3));
        V cp=p-c;
        const double d5=e0.dot(cp),d6=e1.dot(cp);
        if(d6>=0 && d5<=d6)return c;
        const double vb=d5*d2-d1*d6;
        if(vb<=0 && d2>=0 && d6<=0)return a+e1*(d2/(d2-d6));
        const double va=d3*d6-d5*d4;
        if(va<=0 && (d4-d3)>=0 && (d5-d6)>=0)return b+(c-b)*((d4-d3)/((d4-d3)+(d5-d6)));
        double h=1./(va+vb+vc);
        return a+e0*(vb*h)+e1*(vc*h);
    }
};
struct Node {Box box;int lo,hi,left=-1,right=-1;};
struct Hit {int a,b;V p,q;};
static_assert(sizeof(Hit)==56);
struct Index {
    std::vector<Tri> t;
    std::vector<int> order;
    std::vector<Node> nodes;
    Index(int n, const Tri* src):t(src,src+n),order(n) {
        std::iota(order.begin(),order.end(),0);
        nodes.reserve(n); build(0,n);
    }
    int build(int l,int r) {
        Box bb;
        for(int i=l;i<r;i++){const Tri &a=t[order[i]];bb.add(a.a);bb.add(a.b);bb.add(a.c);}
        int id=(int)nodes.size();nodes.push_back({bb,l,r});
        if(r-l>8){
            int mid=(l+r)/2;
            V size=bb.u-bb.l;
            int k=size.x>=size.y?0:1;if(size.z>size[k])k=2;
            std::nth_element(order.begin()+l,order.begin()+mid,order.begin()+r,
                [&](int a,int b){return t[a].centroid()[k]<t[b].centroid()[k];});
            int a=build(l,mid),b=build(mid,r);
            nodes[id].left=a;nodes[id].right=b;
        }
        return id;
    }
    void near(int node,V p,double &best,V &out,int &idx) const {
        auto &b=nodes[node];
        if(b.left<0){
            for(int i=b.lo;i<b.hi;i++){
                V q=t[order[i]].closest(p);
                double d=(q-p).size2();
                if(d<best){best=d;out=q;idx=order[i];}
            }
            return;
        }
        int i=b.left,j=b.right;
        double a=nodes[i].box.dist2(p),c=nodes[j].box.dist2(p);
        if(c<a){std::swap(a,c);std::swap(i,j);}
        if(a<best)near(i,p,best,out,idx);
        if(c<best)near(j,p,best,out,idx);
    }
    void cut(int node,int j,const Tri& tri,const Box &test,Hit* dst,int cap,int &n) const {
        auto &b=nodes[node];
        if(!b.box.overlap(test))return;
        if(b.left<0){
            for(int i=b.lo;i<b.hi;i++) {
                V p,q;
                if(t[order[i]].cut(tri,p,q)){
                    if(n<cap)dst[n]={order[i],j,p,q};
                    ++n;
                }
            }
        } else {
            cut(b.left,j,tri,test,dst,cap,n);
            cut(b.right,j,tri,test,dst,cap,n);
        }
    }
};
extern "C" {
    Index *construct_index(int n,const Tri* t){return new Index(n,t);}
    void free_index(Index* a){delete a;}
    int intersections(Index *a,int n,const Tri *b,Hit *out,int cap) {
        int count=0;
        for(int j=0;j<n;j++)a->cut(0,j,b[j],b[j].box(),out,cap,count);
        return count;
    }
    void surface(Index *a,int n,const V *q,V *p,int *idx) {
        for(int j=0;j<n;j++){double best=1e20;idx[j]=-1;a->near(0,q[j],best,p[j],idx[j]);}
    }
}
