#include <cmath>
#include <algorithm>
struct v3{float x,y,z;};
extern "C" void draw(int w,int h,int nf, const v3* vs, const v3* ns,const int* fs, const int* labels,float* depth,int* ids,v3* normals) {
    for(int f=0;f<nf;++f){
        const auto a=fs[3*f],b=fs[3*f+1],c=fs[3*f+2];
        auto A=vs[a],B=vs[b],C=vs[c];
        float dx=B.x-A.x,dy=B.y-A.y,dz=C.x-A.x,dw=C.y-A.y,det=dx*dw-dy*dz;
        if(std::abs(det)<1e-9f)continue;
        int x0=std::max(0,(int)std::ceil(std::min({A.x,B.x,C.x}))), x1=std::min(w-1,(int)std::floor(std::max({A.x,B.x,C.x})));
        int y0=std::max(0,(int)std::ceil(std::min({A.y,B.y,C.y}))), y1=std::min(h-1,(int)std::floor(std::max({A.y,B.y,C.y})));
        for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x){
            float t=((x-A.x)*dw-(y-A.y)*dz)/det, u=(dx*(y-A.y)-dy*(x-A.x))/det, s=1-u-t;
            if(std::min({s,t,u})<-1.e-5f)continue;
            float z=A.z*s+B.z*t+C.z*u; int i=y*w+x;
            if(z<depth[i])continue;
            depth[i]=z; ids[i]=labels[f]; auto m=ns[a],n=ns[b],p=ns[c];
            normals[i]={s*m.x+t*n.x+u*p.x,s*m.y+t*n.y+u*p.y,s*m.z+t*n.z+u*p.z};
        }
    }
}
