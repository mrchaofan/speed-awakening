// 误差驱动的自适应离散：从源曲面的密集采样出发，按“位置+法线”二次误差合并边。
// 顶点只从原采样里挑（始终精确落在源曲面函数上，法线也是函数的解析值）；零件/标签边界只能沿边界线合并，交汇点固定。
#include <vector>
#include <queue>
#include <cmath>
#include <algorithm>
#include <unordered_map>
#include <cstdint>
using namespace std; typedef double D;
struct Q{D a[28];D w;Q(){fill(a,a+28,0.);w=0;} void add(const Q&o){for(int i=0;i<28;i++)a[i]+=o.a[i];w+=o.w;}};
struct H{float c;int u,v,su,sv;bool operator<(const H&o)const{return c>o.c;}};
extern "C" long decimate(long nv,const D*V,const D*N,long nf,int*F,const int*G,const uint8_t*lock,const float*tolv,D lam,D cosmax,D maxlen,long target,uint8_t*alive){
  auto X=[&](int i,D*x){for(int k=0;k<3;k++){x[k]=V[3*i+k];x[3+k]=lam*N[3*i+k];}};
  vector<Q> q(nv); vector<vector<int>> vf(nv); vector<int> st(nv,0); vector<uint8_t> dead(nv,0);
  auto cross=[](const D*a,const D*b,D*o){o[0]=a[1]*b[2]-a[2]*b[1];o[1]=a[2]*b[0]-a[0]*b[2];o[2]=a[0]*b[1]-a[1]*b[0];};
  auto fn=[&](int a,int b,int c,D*n){D e[3],f[3];for(int k=0;k<3;k++){e[k]=V[3*b+k]-V[3*a+k];f[k]=V[3*c+k]-V[3*a+k];}cross(e,f,n);D l=sqrt(n[0]*n[0]+n[1]*n[1]+n[2]*n[2]);if(l>1e-15)for(int k=0;k<3;k++)n[k]/=l;return l/2;};
  long live=0;
  for(long f=0;f<nf;f++){alive[f]=1;live++;int*t=F+3*f;for(int k=0;k<3;k++)vf[t[k]].push_back(f);
    D n[3];D A=fn(t[0],t[1],t[2],n);if(A<1e-12)continue; D p[6],r[6],s[6],e1[6],e2[6];X(t[0],p);X(t[1],r);X(t[2],s);D l=0;for(int k=0;k<6;k++){e1[k]=r[k]-p[k];l+=e1[k]*e1[k];}l=sqrt(l);if(l<1e-12)continue;for(int k=0;k<6;k++)e1[k]/=l;D d=0;for(int k=0;k<6;k++)d+=e1[k]*(s[k]-p[k]);l=0;for(int k=0;k<6;k++){e2[k]=s[k]-p[k]-d*e1[k];l+=e2[k]*e2[k];}l=sqrt(l);if(l<1e-12)continue;for(int k=0;k<6;k++)e2[k]/=l;
    D pe1=0,pe2=0,pp=0;for(int k=0;k<6;k++){pe1+=p[k]*e1[k];pe2+=p[k]*e2[k];pp+=p[k]*p[k];}Q z;int m=0;for(int i=0;i<6;i++)for(int j=i;j<6;j++)z.a[m++]=((i==j)-e1[i]*e1[j]-e2[i]*e2[j])*A;for(int i=0;i<6;i++)z.a[m++]=(pe1*e1[i]+pe2*e2[i]-p[i])*A;z.a[27]=(pp-pe1*pe1-pe2*pe2)*A;z.w=A;for(int k=0;k<3;k++)q[t[k]].add(z);}
  auto sharef=[&](int u,int v,int*o){int n=0;for(int f:vf[u]){int*t=F+3*f;if(t[0]==v||t[1]==v||t[2]==v){if(n<8)o[n]=f;n++;}}return n;};
  auto seam=[&](int u,int v){int o[8];int n=sharef(u,v,o);return n!=2||G[o[0]]!=G[o[1]];};
  auto nb=[&](int u,vector<int>&o){o.clear();for(int f:vf[u])for(int k=0;k<3;k++){int v=F[3*f+k];if(v!=u)o.push_back(v);}sort(o.begin(),o.end());o.erase(unique(o.begin(),o.end()),o.end());};
  vector<uint8_t> ty(nv,0);vector<int> a,b;vector<Q> sq(nv);
  for(long u=0;u<nv;u++){nb(u,a);int c=0;for(int v:a)if(seam(u,v)){c++;if(u<v){int o[8];int m=sharef(u,v,o);D t[3],l=0;for(int k=0;k<3;k++){t[k]=V[3*v+k]-V[3*u+k];l+=t[k]*t[k];}l=sqrt(l);if(l<1e-9)continue;for(int k=0;k<3;k++)t[k]/=l;D n[3],s[3];int*g=F+3*o[0];fn(g[0],g[1],g[2],n);cross(t,n,s);D pl[7]={s[0],s[1],s[2],0,0,0,0};for(int k=0;k<3;k++)pl[6]-=s[k]*V[3*u+k];Q z;D W=l;int m2=0;for(int i=0;i<6;i++)for(int j=i;j<6;j++)z.a[m2++]=pl[i]*pl[j]*W;for(int i=0;i<6;i++)z.a[m2++]=pl[i]*pl[6]*W;z.a[27]=pl[6]*pl[6]*W;z.w=W;sq[u].add(z);sq[v].add(z);}}ty[u]=c==0?0:c==2?1:2;if(lock[u])ty[u]=2;}
  auto ev=[&](const Q&z,const D*x){D r=z.a[27];int m=0;for(int i=0;i<6;i++)for(int j=i;j<6;j++)r+=z.a[m++]*x[i]*x[j]*(i==j?1:2);for(int i=0;i<6;i++)r+=2*z.a[m++]*x[i];return max(r,0.);};
  auto cost=[&](int u,int v){D x[6];X(v,x);Q z=q[u];z.add(q[v]);D c=ev(z,x)/max(z.w,1e-12);if(ty[u]==1){Q s=sq[u];s.add(sq[v]);if(s.w>0)c+=ev(s,x)/s.w;}return sqrt(c);};
  priority_queue<H> h;auto push=[&](int u,int v){if(ty[u]==2||(ty[u]==1&&!seam(u,v)))return;D l=0;for(int k=0;k<3;k++){D d=V[3*u+k]-V[3*v+k];l+=d*d;}D c=cost(u,v)/max(1e-9,(D)min(tolv[u],tolv[v]))+1e-3*sqrt(l);for(int f:vf[u]){D n0[3];int*t=F+3*f;fn(t[0],t[1],t[2],n0);D m=0;for(int k=0;k<3;k++)for(int j=0;j<3;j++)m+=n0[j]*N[3*t[k]+j];if(m<2.){c*=.15;break;}}      /* 折叠/竖起的碎面优先并掉 */h.push({(float)c,u,v,st[u],st[v]});};
  for(long u=0;u<nv;u++){nb(u,a);for(int v:a)push(u,v);}
  while(!h.empty()&&live>target){H e=h.top();h.pop();if(e.c>1.)break;int u=e.u,v=e.v;if(dead[u]||dead[v]||st[u]!=e.su||st[v]!=e.sv)continue;
    nb(u,a);nb(v,b);int cm=0;for(int x:a)if(binary_search(b.begin(),b.end(),x))cm++;int o[8];int sh=sharef(u,v,o);if(sh<1||sh>2||cm!=sh)continue;
    if(ty[u]==1&&!seam(u,v))continue; if(b.size()+a.size()>16)continue;
    bool ok=true;for(int f:vf[u]){int t[3]={F[3*f],F[3*f+1],F[3*f+2]};if(t[0]==v||t[1]==v||t[2]==v)continue;D n0[3],n1[3];fn(t[0],t[1],t[2],n0);D m0=1;for(int k=0;k<3;k++){D d=0;for(int j=0;j<3;j++)d+=n0[j]*N[3*t[k]+j];m0=min(m0,d);}for(int k=0;k<3;k++)if(t[k]==u)t[k]=v;D A=fn(t[0],t[1],t[2],n1);D m1=1,per=0,mx=0;for(int k=0;k<3;k++){D d=0,l=0;for(int j=0;j<3;j++){d+=n1[j]*N[3*t[k]+j];D g=V[3*t[k]+j]-V[3*t[(k+1)%3]+j];l+=g*g;}m1=min(m1,d);per+=l;mx=max(mx,l);}
      D dd=n0[0]*n1[0]+n0[1]*n1[1]+n0[2]*n1[2]; if(m0<.65){if(m1<min(.5,m0+.02)){ok=false;break;}continue;}
      if(m1<min(cosmax,m0-1e-3)||dd<.7||A*6.9282/per<.06||mx>maxlen*maxlen){ok=false;break;}}
    if(!ok)continue;
    for(int f:vf[u]){int*t=F+3*f;if(t[0]==v||t[1]==v||t[2]==v){alive[f]=0;live--;for(int k=0;k<3;k++)if(t[k]!=u){auto&w=vf[t[k]];w.erase(find(w.begin(),w.end(),f));}}else{for(int k=0;k<3;k++)if(t[k]==u)t[k]=v;vf[v].push_back(f);}}
    vf[u].clear();dead[u]=1;q[v].add(q[u]);sq[v].add(sq[u]);st[v]++;nb(v,a);for(int x:a){push(v,x);push(x,v);}}
  return live;}
