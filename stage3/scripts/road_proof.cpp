// B: 外沿 nb×6，离外沿 in 米以内的点不算（护墙本来就立在外沿上）
// 碰撞面按 st 米取点，找出落在路面上方 (lo,hi) 高度内的点。T: 路面 n×9，C: 碰撞面 m×9；输出 (碰撞面号, x,y,z, 高出)。返回个数（超过 cap 只记前 cap 个），*tot 为取点总数
#include <vector>
#include <cmath>
#include <algorithm>
#include <thread>
#include <atomic>
struct H{int i;double v[4];};
extern "C" long over(const double*T,long n,const double*C,long m,const double*B,long nb,double in,double st,double lo,double hi,long cap,int*oi,double*ov,long*tot){
  const double cs=1; double x0=1e18,y0=1e18,x1=-1e18,y1=-1e18; for(long i=0;i<n*3;++i){x0=std::min(x0,T[3*i]);x1=std::max(x1,T[3*i]);y0=std::min(y0,T[3*i+1]);y1=std::max(y1,T[3*i+1]);}
  long nx=long((x1-x0)/cs)+1,ny=long((y1-y0)/cs)+1; std::vector<int> hs(nx*ny+1,0),it; auto each=[&](long t,auto f){const double*q=T+9*t; long a=long((std::min({q[0],q[3],q[6]})-x0)/cs),b=long((std::max({q[0],q[3],q[6]})-x0)/cs),c=long((std::min({q[1],q[4],q[7]})-y0)/cs),d=long((std::max({q[1],q[4],q[7]})-y0)/cs); for(long i=a;i<=b;++i)for(long j=c;j<=d;++j)f(i*ny+j);};
  for(long t=0;t<n;++t) each(t,[&](long k){++hs[k+1];}); for(long i=0;i<nx*ny;++i)hs[i+1]+=hs[i]; it.resize(hs[nx*ny]); std::vector<int> at(hs.begin(),hs.end()-1); for(long t=0;t<n;++t) each(t,[&](long k){it[at[k]++]=int(t);});
  std::vector<int> bs(nx*ny+1,0),bi; auto eb=[&](long t,auto f){const double*q=B+6*t; long a=std::max(0L,long((std::min(q[0],q[3])-in-x0)/cs)),b=std::min(nx-1,long((std::max(q[0],q[3])+in-x0)/cs)),c=std::max(0L,long((std::min(q[1],q[4])-in-y0)/cs)),d=std::min(ny-1,long((std::max(q[1],q[4])+in-y0)/cs)); for(long i=a;i<=b;++i)for(long j=c;j<=d;++j)f(i*ny+j);};
  for(long t=0;t<nb;++t) eb(t,[&](long k){++bs[k+1];}); for(long i=0;i<nx*ny;++i)bs[i+1]+=bs[i]; bi.resize(bs[nx*ny]); {std::vector<int> a2(bs.begin(),bs.end()-1); for(long t=0;t<nb;++t) eb(t,[&](long k){bi[a2[k]++]=int(t);});}
  auto rim=[&](long k,double x,double y,double z){for(int j=bs[k];j<bs[k+1];++j){const double*q=B+6*bi[j]; double dx=q[3]-q[0],dy=q[4]-q[1],l=dx*dx+dy*dy,t=l>0?std::min(1.,std::max(0.,((x-q[0])*dx+(y-q[1])*dy)/l)):0,a=x-q[0]-t*dx,b=y-q[1]-t*dy; if(a*a+b*b<in*in&&std::fabs(q[2]+t*(q[5]-q[2])-z)<1)return true;} return false;};
  const int W=6; std::vector<H> R[W]; std::vector<std::thread> th; std::atomic<long> nxt{0},pts{0};
  for(int w=0;w<W;++w) th.emplace_back([&,w]{ long c=0; for(;;){ long b=nxt.fetch_add(256); if(b>=m) break; for(long i=b;i<std::min(m,b+256);++i){ const double*q=C+9*i; double e=0; for(int k=0;k<3;++k){int l=(k+1)%3; double d=0; for(int a=0;a<3;++a)d+=(q[3*k+a]-q[3*l+a])*(q[3*k+a]-q[3*l+a]); e=std::max(e,std::sqrt(d));}
    int v=std::max(1,int(std::ceil(e/st))); for(int a=0;a<=v;++a)for(int g=0;a+g<=v;++g){ double s=double(a)/v,u=double(g)/v,x=q[0]+s*(q[3]-q[0])+u*(q[6]-q[0]),y=q[1]+s*(q[4]-q[1])+u*(q[7]-q[1]),z=q[2]+s*(q[5]-q[2])+u*(q[8]-q[2]); ++c; if(x<x0||y<y0||x>x1||y>y1)continue; long k=long((x-x0)/cs)*ny+long((y-y0)/cs);
      for(int j=hs[k];j<hs[k+1];++j){const double*p=T+9*it[j]; double ax=p[3]-p[0],ay=p[4]-p[1],bx=p[6]-p[0],by=p[7]-p[1],d=ax*by-ay*bx; if(std::fabs(d)<1e-9)continue; double wx=x-p[0],wy=y-p[1],r=(wx*by-wy*bx)/d,h=(ax*wy-ay*wx)/d; if(r<-1e-6||h<-1e-6||r+h>1.000001)continue; double dz=z-(p[2]+r*(p[5]-p[2])+h*(p[8]-p[2])); if(dz>lo&&dz<hi){if(!rim(k,x,y,z-dz))R[w].push_back({int(i),{x,y,z,dz}});break;}} } } } pts+=c; });
  for(auto&t:th)t.join(); long k=0; for(auto&r:R)for(auto&h:r){ if(k<cap){oi[k]=h.i;for(int a=0;a<4;++a)ov[4*k+a]=h.v[a];} ++k; } *tot=pts; return k; }
