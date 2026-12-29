// 整张路面逐格向下探地（不开车）。格距 G cm。查：针孔、台阶、法线与周围坡面不符、坏三角、整圈裂缝
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <algorithm>
#include <thread>
#include <atomic>
#include <mutex>
using namespace std; struct T{double p[9];float nx,ny,nz,h;}; 
int main(int c,char**v){ FILE*f=fopen(v[1],"rb"); double G=atof(v[2]); fseek(f,0,2); size_t n=ftell(f)/72; rewind(f); vector<T>A(n); double lo[2]={1e18,1e18},hi[2]={-1e18,-1e18}; long bad=0;
 for(auto&t:A){ if(fread(t.p,8,9,f)!=9) return 1; double*a=t.p; double u[3],w[3]; for(int k=0;k<3;k++){u[k]=a[3+k]-a[k];w[k]=a[6+k]-a[k];} double N[3]={u[1]*w[2]-u[2]*w[1],u[2]*w[0]-u[0]*w[2],u[0]*w[1]-u[1]*w[0]}; double L=sqrt(N[0]*N[0]+N[1]*N[1]+N[2]*N[2]); double s=N[2]<0?-1:1; if(L<1e-12)L=1e-12; t.nx=s*N[0]/L;t.ny=s*N[1]/L;t.nz=s*N[2]/L; double mx=0; for(int i=0;i<3;i++){double q=0;for(int k=0;k<3;k++){double d=a[i*3+k]-a[((i+1)%3)*3+k];q+=d*d;} mx=max(mx,sqrt(q));} t.h=L/max(mx,1e-9); if(t.h<1&&t.nz<.9)bad++; for(int i=0;i<3;i++)for(int k=0;k<2;k++){lo[k]=min(lo[k],a[i*3+k]);hi[k]=max(hi[k],a[i*3+k]);} }
 const double B=3200; int W=(hi[0]-lo[0])/B+1,H=(hi[1]-lo[1])/B+1; const double PAD=100; vector<vector<int>>C(W*H); for(size_t i=0;i<n;i++){double*a=A[i].p; double x0=min({a[0],a[3],a[6]})-PAD,x1=max({a[0],a[3],a[6]})+PAD,y0=min({a[1],a[4],a[7]})-PAD,y1=max({a[1],a[4],a[7]})+PAD; for(int x=max(0,(int)((x0-lo[0])/B));x<=min(W-1,(int)((x1-lo[0])/B));x++)for(int y=max(0,(int)((y0-lo[1])/B));y<=min(H-1,(int)((y1-lo[1])/B));y++)C[x*H+y].push_back(i);}
 atomic<int>next(0); mutex mu; long np=0,hole=0,s1=0,s2=0,s5=0,n5=0,n15=0,n45=0; vector<array<double,5>>ex; 
 auto run=[&]{ int R=ceil(PAD/G),K=ceil(B/G),S=K+2*R; for(int q;(q=next++)<W*H;){ auto&I=C[q]; if(I.empty())continue; double ox=lo[0]+(q/H)*B-R*G+G*.37,oy=lo[1]+(q%H)*B-R*G+G*.41; vector<vector<pair<float,int>>>g(S*S);
  for(int i:I){double*a=A[i].p; double d=(a[3]-a[0])*(a[7]-a[1])-(a[4]-a[1])*(a[6]-a[0]); if(fabs(d)<1e-12)continue; int x0=max(0,(int)ceil((min({a[0],a[3],a[6]})-ox)/G)),x1=min(S-1,(int)floor((max({a[0],a[3],a[6]})-ox)/G)),y0=max(0,(int)ceil((min({a[1],a[4],a[7]})-oy)/G)),y1=min(S-1,(int)floor((max({a[1],a[4],a[7]})-oy)/G)); for(int x=x0;x<=x1;x++)for(int y=y0;y<=y1;y++){double X=ox+x*G-a[0],Y=oy+y*G-a[1]; double u=(X*(a[7]-a[1])-Y*(a[6]-a[0]))/d,w=((a[3]-a[0])*Y-(a[4]-a[1])*X)/d; if(u>=-1e-9&&w>=-1e-9&&u+w<=1+1e-9)g[x*S+y].push_back({float(a[2]+u*(a[5]-a[2])+w*(a[8]-a[2])),i});}}
  for(auto&e:g){sort(e.begin(),e.end(),[](auto&a,auto&b){return a.first>b.first;}); vector<pair<float,int>>k; for(auto&h:e)if(k.empty()||k.back().first-h.first>150)k.push_back(h); e=k;}   // 1.5 m 内只留最上面一层，车只碰得到它
  auto at=[&](int x,int y,double z,double tol)->const pair<float,int>*{const pair<float,int>*b=0; for(auto&h:g[x*S+y])if(fabs(h.first-z)<tol&&(!b||fabs(h.first-z)<fabs(b->first-z)))b=&h; return b;};
  long a0=0,a1=0,a2=0,a3=0,a4=0,a5=0,a6=0,a7=0; vector<array<double,5>>E; int st=max(1,(int)round(30/G));
  for(int x=R;x<R+K;x++)for(int y=R;y<R+K;y++){ auto&e=g[x*S+y];
   // 针孔：左右或上下 30 cm 内都有同高路面，自己没有
   for(int ax=0;ax<2;ax++){ const pair<float,int>*l=0; for(auto&h:g[(ax?x:x-1)*S+(ax?y-1:y)]){ bool ok=false; for(auto&m:e)if(fabs(m.first-h.first)<25)ok=true; if(ok)continue; for(int k=1;k<=st&&!l;k++){auto*r=at(ax?x:x+k,ax?y+k:y,h.first,8); if(r)l=r;} if(l){a1++; if(E.size()<4000)E.push_back({1,ox+x*G,oy+y*G,h.first,0}); break;} } if(l)break; }
   for(auto&h:e){ a0++; const T&t=A[h.second]; auto*r1=at(x-1,y,h.first,25),*r2=at(x+1,y,h.first,25),*r3=at(x,y-1,h.first,25),*r4=at(x,y+1,h.first,25);
    auto*f1=at(x-st,y,h.first,25),*f2=at(x+st,y,h.first,25),*f3=at(x,y-st,h.first,25),*f4=at(x,y+st,h.first,25);
    if(f1&&f2&&f3&&f4){ double gx=(f2->first-f1->first)/(2*st*G),gy=(f4->first-f3->first)/(2*st*G),L=sqrt(gx*gx+gy*gy+1); double an=acos(min(1.,(-gx*t.nx-gy*t.ny+t.nz)/L))*57.2958; if(an>5)a5++; if(an>15){a6++; if(E.size()<4000)E.push_back({2,ox+x*G,oy+y*G,h.first,an});} if(an>45)a7++;
      double sx=r2?fabs(r2->first-h.first-gx*G):0,sy=r4?fabs(r4->first-h.first-gy*G):0,s=max(sx,sy); if(s>1)a2++; if(s>2){a3++; if(E.size()<4000)E.push_back({3,ox+x*G,oy+y*G,h.first,s});} if(s>5)a4++; } } }
  lock_guard<mutex>k(mu); np+=a0;hole+=a1;s1+=a2;s2+=a3;s5+=a4;n5+=a5;n15+=a6;n45+=a7; ex.insert(ex.end(),E.begin(),E.end()); } };
 vector<thread>th; for(int i=0;i<8;i++)th.emplace_back(run); for(auto&t:th)t.join();
 printf("三角 %zu 坏三角(高<1cm且倾斜) %ld | 格距 %.0f cm 探点 %ld (%.0f m²) | 针孔 %ld | 台阶 >1cm %ld >2cm %ld >5cm %ld | 法线偏离坡面 >5° %ld >15° %ld >45° %ld\n",n,bad,G,np,np*G*G/1e4,hole,s1,s2,s5,n5,n15,n45);
 if(c>3){FILE*o=fopen(v[3],"w"); for(auto&e:ex)fprintf(o,"%d %.1f %.1f %.1f %.2f\n",(int)e[0],e[1],e[2],e[3],e[4]);fclose(o);} }
