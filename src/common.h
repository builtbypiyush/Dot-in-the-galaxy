#pragma once
#include <cmath>
#include <vector>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <functional>
#include <string>
#define PI 3.14159265f
struct V{float x,y,z;V(float a=0):x(a),y(a),z(a){}V(float a,float b,float c):x(a),y(b),z(c){}};
static inline V operator+(V a,V b){return V(a.x+b.x,a.y+b.y,a.z+b.z);}
static inline V operator-(V a,V b){return V(a.x-b.x,a.y-b.y,a.z-b.z);}
static inline V operator*(V a,V b){return V(a.x*b.x,a.y*b.y,a.z*b.z);}
static inline V operator*(V a,float b){return V(a.x*b,a.y*b,a.z*b);}
static inline V operator*(float b,V a){return a*b;}
static inline V operator/(V a,float b){return a*(1.f/b);}
static inline V operator-(V a){return V(-a.x,-a.y,-a.z);}
static inline V&operator+=(V&a,V b){a=a+b;return a;}
static inline V&operator-=(V&a,V b){a=a-b;return a;}
static inline V&operator*=(V&a,float b){a=a*b;return a;}
static inline float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
static inline V cross(V a,V b){return V(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x);}
static inline float len(V a){return sqrtf(dot(a,a));}
static inline V norm(V a){float l=len(a);return l>1e-12f?a/l:V(0,1,0);}
static inline V normS(V a){float m=std::max(fabsf(a.x),std::max(fabsf(a.y),fabsf(a.z)));return m>0?norm(V(a.x/m,a.y/m,a.z/m)):V(0,1,0);} // safe for micron-sized geometry
static inline float clampf(float a,float lo=0,float hi=1){return a<lo?lo:(a>hi?hi:a);}
static inline float lerp(float a,float b,float t){return a+(b-a)*t;}
static inline V lerp(V a,V b,float t){return a+(b-a)*t;}
static inline float sstep(float a,float b,float x){float t=clampf((x-a)/(b-a));return t*t*(3-2*t);}
static inline float fractf(float x){return x-floorf(x);}
struct M3{V c[3];}; // columns
static inline V mul(const M3&m,V v){return m.c[0]*v.x+m.c[1]*v.y+m.c[2]*v.z;}
static inline V mulT(const M3&m,V v){return V(dot(m.c[0],v),dot(m.c[1],v),dot(m.c[2],v));}
static inline M3 mul(const M3&a,const M3&b){M3 r;for(int i=0;i<3;i++)r.c[i]=mul(a,b.c[i]);return r;}
static inline M3 I3(){M3 m;m.c[0]=V(1,0,0);m.c[1]=V(0,1,0);m.c[2]=V(0,0,1);return m;}
static inline M3 rotX(float a){M3 m;float c=cosf(a),s=sinf(a);m.c[0]=V(1,0,0);m.c[1]=V(0,c,s);m.c[2]=V(0,-s,c);return m;}
static inline M3 rotY(float a){M3 m;float c=cosf(a),s=sinf(a);m.c[0]=V(c,0,-s);m.c[1]=V(0,1,0);m.c[2]=V(s,0,c);return m;}
static inline M3 rotZ(float a){M3 m;float c=cosf(a),s=sinf(a);m.c[0]=V(c,s,0);m.c[1]=V(-s,c,0);m.c[2]=V(0,0,1);return m;}
static inline void basis(V n,V&t,V&b){t=fabsf(n.y)<.9f?norm(cross(V(0,1,0),n)):norm(cross(V(1,0,0),n));b=cross(n,t);}
struct Rng{uint64_t s;Rng(uint64_t a=1){s=a*0x9E3779B97F4A7C15ull+0x1234567;next();next();}
 uint32_t next(){s^=s<<13;s^=s>>7;s^=s<<17;return(uint32_t)(s>>32);}
 float f(){return (next()>>8)*(1.f/16777216.f);} float r(float a,float b){return a+(b-a)*f();}
 float g(){float a=sqrtf(-2*logf(f()+1e-9f));return a*cosf(2*PI*f());}};
static inline uint32_t hashi(int x,int y,int z){uint32_t h=x*374761393u+y*668265263u+z*2147483647u*3u+z*1274126177u;h=(h^(h>>13))*1274126177u;h^=h>>16;h*=2246822519u;return h^(h>>13);}
static inline float h1(int x,int y=0,int z=0){return (hashi(x,y,z)>>8)*(1.f/16777216.f);}
static inline float vnoise(float x,float y,float z=0){int X=(int)floorf(x),Y=(int)floorf(y),Z=(int)floorf(z);float fx=x-X,fy=y-Y,fz=z-Z;
 fx=fx*fx*fx*(fx*(fx*6-15)+10);fy=fy*fy*fy*(fy*(fy*6-15)+10);fz=fz*fz*fz*(fz*(fz*6-15)+10);
 auto L=[&](int zz){return lerp(lerp(h1(X,Y,zz),h1(X+1,Y,zz),fx),lerp(h1(X,Y+1,zz),h1(X+1,Y+1,zz),fx),fy);};
 float a=L(Z);if(z==0&&fz==0)return a;return lerp(a,L(Z+1),fz);}
static inline float vnoise(V p){return vnoise(p.x,p.y,p.z);}
static inline float fbm(V p,int o=4){float s=0,a=.5,n=0;for(int i=0;i<o;i++){s+=a*vnoise(p);n+=a;p=V(p.y*2.03f+7.1f,p.z*2.03f+3.3f,p.x*2.03f+1.7f);a*=.5f;}return s/n;}
static inline float n1(float t,int s){return vnoise(t,s*17.31f+.5f)*2-1;}
static inline float hexc(int c){float s=c/255.f;return s<=.04045f?s/12.92f:powf((s+.055f)/1.055f,2.4f);}
static inline V hex(uint32_t h){return V(hexc(h>>16&255),hexc(h>>8&255),hexc(h&255));}
// smooth keyframes (monotone-ish cubic)
struct Key{float f,v;};
static float keys(const std::vector<Key>&k,float f){int n=k.size();if(f<=k[0].f)return k[0].v;if(f>=k[n-1].f)return k[n-1].v;
 int i=0;while(f>k[i+1].f)i++;auto sl=[&](int j){return(k[j+1].v-k[j].v)/(k[j+1].f-k[j].f);};
 auto tg=[&](int j){if(j==0)return sl(0);if(j==n-1)return sl(n-2);float a=sl(j-1),b=sl(j);if(a*b<=0)return 0.f;return 2*a*b/(a+b);};
 float h=k[i+1].f-k[i].f,t=(f-k[i].f)/h,m0=tg(i)*h,m1=tg(i+1)*h,t2=t*t,t3=t2*t;
 return (2*t3-3*t2+1)*k[i].v+(t3-2*t2+t)*m0+(-2*t3+3*t2)*k[i+1].v+(t3-t2)*m1;}
struct Cam{V p,r,u,f;float mm,focus,ap;};
static void camLook(Cam&c,V p,V tgt,float roll){c.p=p;c.f=norm(tgt-p);V r=norm(cross(V(0,1,0),c.f));V u=cross(c.f,r);float co=cosf(roll),s=sinf(roll);c.r=r*co+u*s;c.u=u*co-r*s;}
// ---------- timeline: 24fps, 144bpm => 10 frames per beat, 40 per bar
// flicker rhythm shared by lamp 0, last star and buzz audio. tau in frames, 40 frame loop
static float flick(float f){float t=f-40*floorf(f/40);const float d[][3]={{6,1.3,.75},{10,1.0,.5},{23,2.2,.9},{28.5,1.0,.6},{31.5,.9,.45}};float v=1;for(auto&q:d){float x=(t-q[0])/q[1];v*=1-q[2]*expf(-x*x);}return v;}
// lamps: z, side, death frame
struct Lamp{float z,side,die;};
static const Lamp LAMPS[]={{15.5,1,120},{24.7,-1,210},{28.0,1,240},{35.6,-1,290},{44.6,1,9999},{57,-1,9999},{70,1,9999}};
static const int NL=7;
static float lampOn(int i,float f){float v=1;if(i==0&&f<96)v=flick(f);if(i==0&&f>=96)v=1-.25f*(vnoise(f*.35f,3.3f));
 float x=f-LAMPS[i].die;if(x>-5&&x<0)v*=1-.35f*sstep(-5,-1,x)*(1-sstep(-3,0,x))*2*.5f;
 if(x>=0){v*=x<1?1-.85f*x:.15f*expf(-(x-1)*.45f);if(x>25)v=0;}return v;}
static V lampPos(int i){return V(LAMPS[i].side*1.35f,6.05f,LAMPS[i].z);}
