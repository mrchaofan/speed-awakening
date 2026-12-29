// 可达性洪泛：把带碰撞的三角形栅格化成分层高度场，按车宽、坡度、台阶求车能开到的面。由 reach_audit.py 编译调用。
// 坐标：米，UE 朝向（x, y, z 上）。面分两类：|nz|≥0.25 的当落脚面，其余当墙。
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <vector>
using std::vector;
struct Fl{int32_t c; float z; uint8_t k;}; struct Bl{int32_t c; float a,b; int8_t nx,ny; uint8_t k;};
struct Grid{
  int W,H; float ox,oy,cs; vector<uint32_t> fo,bo; vector<Fl> F; vector<Bl> B; vector<uint8_t> fw,rv,ok; vector<int32_t> par; vector<uint8_t> ds;
  int at(float x,float y)const{int i=(int)floorf((x-ox)/cs),j=(int)floorf((y-oy)/cs);return i<0||j<0||i>=W||j>=H?-1:j*W+i;}
};
static int clip(const float*in,int n,float*out,int ax,float v,int sg){int m=0;for(int i=0;i<n;i++){const float*a=in+3*i,*b=in+3*((i+1)%n);float da=sg*(a[ax]-v),db=sg*(b[ax]-v);if(da>=0){memcpy(out+3*m++,a,12);}if((da>=0)!=(db>=0)){float t=da/(da-db);for(int k=0;k<3;k++)out[3*m+k]=a[k]+(b[k]-a[k])*t;m++;}}return m;}
extern "C"{
Grid* sa_build(int nt,const float*T,const float*N,const uint8_t*K,float ox,float oy,float cs,int W,int H){
  Grid*g=new Grid;g->W=W;g->H=H;g->ox=ox;g->oy=oy;g->cs=cs;auto&F=g->F;auto&B=g->B;F.reserve(W*(size_t)H*5/4);
  for(int t=0;t<nt;t++){const float*p=T+9*t,*n=N+3*t;float x0=std::min({p[0],p[3],p[6]}),x1=std::max({p[0],p[3],p[6]}),y0=std::min({p[1],p[4],p[7]}),y1=std::max({p[1],p[4],p[7]});
    int i0=std::max(0,(int)floorf((x0-ox)/cs)),i1=std::min(W-1,(int)floorf((x1-ox)/cs)),j0=std::max(0,(int)floorf((y0-oy)/cs)),j1=std::min(H-1,(int)floorf((y1-oy)/cs));
    float ux=p[3]-p[0],uy=p[4]-p[1],uz=p[5]-p[2],vx=p[6]-p[0],vy=p[7]-p[1],vz=p[8]-p[2],cx=uy*vz-uz*vy,cy=uz*vx-ux*vz,cz=ux*vy-uy*vx,L=sqrtf(cx*cx+cy*cy+cz*cz);if(L<1e-9f)continue;
    if(fabsf(cz)/L>=.25f){for(int j=j0;j<=j1;j++)for(int i=i0;i<=i1;i++){float x=ox+(i+.5f)*cs-p[0],y=oy+(j+.5f)*cs-p[1],u=(x*vy-y*vx)/cz,v=(ux*y-uy*x)/cz;const float e=-1e-3f;if(u<e||v<e||u+v>1-e)continue;F.push_back({j*W+i,p[2]+u*uz+v*vz,(uint8_t)(K[t]|(n[2]<-.2f?128:0))});}}
    else{float nl=sqrtf(n[0]*n[0]+n[1]*n[1])+1e-9f;for(int j=j0;j<=j1;j++)for(int i=i0;i<=i1;i++){float a[30],b[30];int m=clip(p,3,a,0,ox+i*cs,1);m=clip(a,m,b,0,ox+(i+1)*cs,-1);m=clip(b,m,a,1,oy+j*cs,1);m=clip(a,m,b,1,oy+(j+1)*cs,-1);if(!m)continue;float lo=1e9,hi=-1e9;for(int k=0;k<m;k++){lo=std::min(lo,b[3*k+2]);hi=std::max(hi,b[3*k+2]);}B.push_back({j*W+i,lo,hi,(int8_t)lrintf(n[0]/nl*100),(int8_t)lrintf(n[1]/nl*100),K[t]});}}
  }
  // 每格按高度排序；离得很近的面合并成上面那张。朝下的面（板底、补的反向面）不盖掉同高的落脚面
  size_t NC=(size_t)W*H;auto bucket=[&](auto&V,vector<uint32_t>&o){o.assign(NC+1,0);for(auto&v:V)o[v.c+1]++;for(size_t i=0;i<NC;i++)o[i+1]+=o[i];auto Q=V;vector<uint32_t> q(o.begin(),o.end()-1);for(auto&v:V)Q[q[v.c]++]=v;V.swap(Q);};
  bucket(F,g->fo);bucket(B,g->bo);vector<Fl> G;G.reserve(F.size());vector<uint32_t> no(NC+1,0);
  for(size_t c=0;c<NC;c++){auto a=F.begin()+g->fo[c],b=F.begin()+g->fo[c+1];std::sort(a,b,[](const Fl&x,const Fl&y){return x.z<y.z;});size_t s=G.size();for(auto i=a;i<b;++i){if(G.size()>s&&i->z-G.back().z<.06f){uint8_t k=G.back().k;if((i->k&128)&&!(k&128))continue;G.back().z=i->z;if(!(i->k&128)&&(k&128)){G.back().k=i->k;continue;}if(!((k&127)>=1&&(k&127)<=2&&(i->k&127)==0))G.back().k=i->k;}else G.push_back(*i);}no[c+1]=G.size();}
  F.swap(G);g->fo.swap(no);
  // 站得住：头顶 1.3 m 内没有别的面，半径 0.85 m 内没有挡在车身高度的墙或悬空的板
  int R=(int)ceilf(.85f/cs);vector<int> D;for(int j=-R;j<=R;j++)for(int i=-R;i<=R;i++)if(hypotf(std::max(abs(i)-.5f,0.f),std::max(abs(j)-.5f,0.f))*cs<.85f){D.push_back(i);D.push_back(j);}
  g->ok.assign(F.size(),0);
  for(int j=R;j<H-R;j++)for(int i=R;i<W-R;i++){size_t c=j*(size_t)W+i;for(uint32_t f=g->fo[c];f<g->fo[c+1];f++){if(f+1<g->fo[c+1]&&F[f+1].z-F[f].z<1.3f)continue;float z=F[f].z;bool ok=true;
      for(size_t d=0;d<D.size()&&ok;d+=2){size_t q=(j+D[d+1])*(size_t)W+i+D[d];{bool lo=false;for(uint32_t e=g->fo[q];e<g->fo[q+1]&&ok;e++){float h=F[e].z-z;if(h>-1&&h<=.42f)lo=true;else if(lo&&h>.42f&&h<1.2f)ok=false;}if(!ok)break;}if(g->bo[q]==g->bo[q+1])continue;float zl=z,bd=1.2f;for(uint32_t e=g->fo[q];e<g->fo[q+1];e++)if(fabsf(F[e].z-z)<bd){bd=fabsf(F[e].z-z);zl=F[e].z;}
        float zz=std::max(z,zl);for(uint32_t e=g->bo[q];e<g->bo[q+1];e++)if(g->B[e].b>zz+.42f&&g->B[e].a<z+1.15f){ok=false;break;}}
      g->ok[f]=ok;}}
  return g;}
void sa_free(Grid*g){delete g;}
long sa_nf(Grid*g){return g->F.size();}
void sa_get(Grid*g,int32_t*c,float*z,uint8_t*k,uint8_t*ok,uint8_t*fw,uint8_t*rv,int32_t*par,uint8_t*ds){size_t n=g->F.size();for(size_t i=0;i<n;i++){c[i]=g->F[i].c;z[i]=g->F[i].z;k[i]=g->F[i].k;ok[i]=g->ok[i];fw[i]=g->fw[i];rv[i]=g->rv[i];par[i]=g->par[i];ds[i]=g->ds[i];}}
static int32_t stepTo(const Grid*g,uint32_t f,int di,int dj,float up){const Fl&a=g->F[f];int i=a.c%g->W+di,j=a.c/g->W+dj;if(i<0||j<0||i>=g->W||j>=g->H)return -1;size_t q=j*(size_t)g->W+i;float lim=a.z+up*(di&&dj?1.414f:1);for(int64_t e=(int64_t)g->fo[q+1]-1;e>=(int64_t)g->fo[q];e--)if(g->F[e].z<=lim)return g->ok[e]?(int32_t)e:-1;return -1;}
/** 冲出路沿：前方落差超过 0.5 m 且紧邻处站不住时，沿原方向飞出去找第一处站得住的落点，途中车身高度不能有墙 */
static int32_t leap(const Grid*g,uint32_t f,int di,int dj){const Fl&a=g->F[f];int i=a.c%g->W,j=a.c/g->W;for(int s=1;s<=7;s++){int x=i+di*s,y=j+dj*s;if(x<0||y<0||x>=g->W||y>=g->H)return -1;size_t q=y*(size_t)g->W+x;for(uint32_t e=g->bo[q];e<g->bo[q+1];e++)if(g->B[e].b>a.z+.42f&&g->B[e].a<a.z+1.15f)return -1;
    int64_t t=-1;for(int64_t e=(int64_t)g->fo[q+1]-1;e>=(int64_t)g->fo[q];e--){float h=g->F[e].z-a.z;if(h>.42f&&h<1.2f)return -1;if(h<=.42f){t=e;break;}}if(t<0)return -1;if(g->F[t].z>a.z-.5f)return -1;if(g->ok[t])return t;}return -1;}
/** 正向：从种子出发能到的面；反向：能开回种子的面（只在正向集合里算）。返回正向面数。up：每格允许上升量 */
/** hard：硬路面类别位；far：离开硬路面最多走多少格（0 为不限） */
long sa_flood(Grid*g,int ns,const float*S,float up,uint32_t hard,int far){size_t n=g->F.size();g->fw.assign(n,0);g->rv.assign(n,0);g->par.assign(n,-1);g->ds.assign(n,0);if(far>250)far=250;vector<uint32_t> Q,Sd;
  for(int s=0;s<ns;s++){int c=g->at(S[3*s],S[3*s+1]);if(c<0)continue;int32_t b=-1;float bd=.7f;for(uint32_t e=g->fo[c];e<g->fo[c+1];e++)if(g->ok[e]&&fabsf(g->F[e].z-S[3*s+2])<bd){bd=fabsf(g->F[e].z-S[3*s+2]);b=e;}if(b>=0&&!g->fw[b]){g->fw[b]=1;Q.push_back(b);}}
  Sd=Q;static const int X[8]={1,-1,0,0,1,1,-1,-1},Y[8]={0,0,1,-1,1,-1,1,-1};
  for(size_t h=0;h<Q.size();h++){uint32_t f=Q[h];for(int d=0;d<8;d++){int32_t e=stepTo(g,f,X[d],Y[d],up);if(e<0)e=leap(g,f,X[d],Y[d]);if(e<0)continue;int m=!far||((hard>>(g->F[e].k&127))&1)?0:g->ds[f]+1;if(m>far&&far)continue;if(g->fw[e]){if(m<g->ds[e]){g->ds[e]=m;Q.push_back(e);}continue;}g->fw[e]=1;g->ds[e]=m;g->par[e]=f;Q.push_back(e);}}
  long r=0;for(auto x:g->fw)r+=x;Q=Sd;for(auto q:Q)g->rv[q]=1;
  for(size_t h=0;h<Q.size();h++){const Fl&a=g->F[Q[h]];int i=a.c%g->W,j=a.c/g->W;for(int dj=-1;dj<=1;dj++)for(int di=-1;di<=1;di++){if(!di&&!dj)continue;int x=i+di,y=j+dj;if(x<0||y<0||x>=g->W||y>=g->H)continue;size_t q=y*(size_t)g->W+x;for(uint32_t e=g->fo[q];e<g->fo[q+1];e++)if(g->fw[e]&&!g->rv[e]&&stepTo(g,e,-di,-dj,up)==(int32_t)Q[h]){g->rv[e]=1;Q.push_back(e);}}}
  return r;}
/** 从 (x,y,z) 向 16 个方向找最近的墙，数一下看到背面的方向：多数为背面即在封闭壳体里。out：背面数、总命中数 */
void sa_inside(Grid*g,int n,const float*P,float rng,int32_t*out){for(int q=0;q<n;q++){int bk=0,al=0;for(int d=0;d<16;d++){float a=d*.3926991f+.1f,dx=cosf(a),dy=sinf(a);for(float t=.1f;t<rng;t+=g->cs*.8f){int c=g->at(P[3*q]+dx*t,P[3*q+1]+dy*t);if(c<0)break;float best=0;bool hit=false;for(uint32_t e=g->bo[c];e<g->bo[c+1];e++)if(g->B[e].a<=P[3*q+2]&&g->B[e].b>=P[3*q+2]){float o=(g->B[e].nx*dx+g->B[e].ny*dy)/100;if(fabsf(o)>fabsf(best)){best=o;hit=true;}}if(hit){al++;bk+=best>0;break;}}}out[2*q]=bk;out[2*q+1]=al;}}
}
