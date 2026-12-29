// 每个点上各层三角面的高度（竖直投影）。T: n×9 双精度，P: m×2；输出 (点号, 高度)，按点号排序。返回个数；放不下时返回负的所需个数
#include <vector>
#include <cmath>
#include <algorithm>
#include <unordered_map>
#include <thread>
extern "C" long fh(const double* T,long n,const double* P,long m,double cs,long cap,int* oi,double* oz){
  if(!n||!m) return 0; double x0=1e18,y0=1e18,x1=-1e18,y1=-1e18; for(long i=0;i<m;++i){x0=std::min(x0,P[2*i]);x1=std::max(x1,P[2*i]);y0=std::min(y0,P[2*i+1]);y1=std::max(y1,P[2*i+1]);}
  long nx=long((x1-x0)/cs)+1,ny=long((y1-y0)/cs)+1; std::vector<int> hs(nx*ny+1,0),it; auto box=[&](long t,long*b){const double*q=T+9*t; double a=std::min({q[0],q[3],q[6]}),c=std::max({q[0],q[3],q[6]}),d=std::min({q[1],q[4],q[7]}),e=std::max({q[1],q[4],q[7]}); if(!(c>=x0-1e-6&&a<=x1+1e-6&&e>=y0-1e-6&&d<=y1+1e-6)) return false; b[0]=std::max(0L,long(std::floor((a-x0)/cs-1e-6)));b[1]=std::min(nx-1,long(std::floor((c-x0)/cs+1e-6)));b[2]=std::max(0L,long(std::floor((d-y0)/cs-1e-6)));b[3]=std::min(ny-1,long(std::floor((e-y0)/cs+1e-6)));return b[0]<=b[1]&&b[2]<=b[3];};
  long b[4]; for(long t=0;t<n;++t) if(box(t,b)) for(long i=b[0];i<=b[1];++i) for(long j=b[2];j<=b[3];++j) ++hs[i*ny+j+1];
  for(long i=0;i<nx*ny;++i) hs[i+1]+=hs[i]; it.resize(hs[nx*ny]); std::vector<int> at(hs.begin(),hs.end()-1); for(long t=0;t<n;++t) if(box(t,b)) for(long i=b[0];i<=b[1];++i) for(long j=b[2];j<=b[3];++j) it[at[i*ny+j]++]=int(t);
  const int W=4; std::vector<std::pair<int,double>> R[W]; std::vector<std::thread> th; for(int w=0;w<W;++w) th.emplace_back([&,w]{ for(long i=m*w/W;i<m*(w+1)/W;++i){ double x=P[2*i],y=P[2*i+1]; if(!(x==x&&y==y)) continue; long c=long((x-x0)/cs)*ny+long((y-y0)/cs);
    for(int k=hs[c];k<hs[c+1];++k){ const double*q=T+9*it[k]; double ax=q[3]-q[0],ay=q[4]-q[1],bx=q[6]-q[0],by=q[7]-q[1],d=ax*by-ay*bx; if(std::fabs(d)<=1e-9) continue; double wx=x-q[0],wy=y-q[1],g=(wx*by-wy*bx)/d,h=(ax*wy-ay*wx)/d; if(g>=-1e-4&&h>=-1e-4&&g+h<=1.0002) R[w].push_back({int(i),q[2]+g*(q[5]-q[2])+h*(q[8]-q[2])}); } } });
  for(auto&t:th) t.join(); long s=0; for(auto&r:R) s+=long(r.size()); if(s>cap) return -s; long k=0; for(auto&r:R) for(auto&p:r){oi[k]=p.first;oz[k++]=p.second;} return s; }
