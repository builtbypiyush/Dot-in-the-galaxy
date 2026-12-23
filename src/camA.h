#pragma once
#include "human.h"
struct Tgt{V p,tau,e1,e2;}; // hair target frame; e2 towards camera
static Tgt hairTarget(float f){static std::vector<int>gs;if(gs.empty())for(int g=0;g<NG;g++)if(gdir[g].z<-.35f&&gdir[g].x>-.25f&&gdir[g].x<.7f&&gdir[g].y<.8f)gs.push_back(g);
  auto at=[&](float w){std::vector<V>h;lerpTab(HG,NG*GN,w,h);V a(0),b(0);for(int g:gs){a+=h[g*GN+14];b+=h[g*GN+11]-h[g*GN+17];}return std::make_pair(a/(float)gs.size(),b/(float)gs.size());};
  float w=W(f);auto r=at(w);Tgt T;T.p=r.first+V(.0f,.0f,.0f);T.tau=norm(r.second);T.e2=norm(V(-.22f,.02f,-1));T.e2=norm(T.e2-T.tau*dot(T.e2,T.tau));T.e1=cross(T.tau,T.e2);return T;}
static Cam camA(float f){Cam c;float w=W(f);V her=herPos(w);
  // smoothed subject position so the camera glides, not bobs
  V hs(0);float ws=0;for(int i=-6;i<=6;i++){float g=expf(-i*i/18.f);hs+=herPos(w+i*1.3f)*g;ws+=g;}hs=hs/ws;
  float d=keys({{0,14.35f},{80,15.9f},{104,10.2f},{118,8.1f},{160,7.5f},{182,5.1f},{238,4.9f},{262,3.7f},{292,2.1f},{318,1.02f},{400,1.02f}},f);
  float h=keys({{0,.40f},{76,.44f},{112,1.34f},{236,1.32f},{262,.24f},{278,.30f},{306,1.22f},{320,1.30f}},f);
  float x=keys({{0,-.50f},{60,-.46f},{100,.10f},{160,.30f},{240,.0f},{262,-.18f},{300,.12f}},f);
  float z0=.0f+f*.0145f; // slow push in shot 1
  float zf=hs.z-d;float z=lerp(z0,zf,sstep(70,96,f));
  float fear=keys({{0,.0f},{80,.02f},{160,.07f},{236,.14f},{252,.75f},{300,1.25f},{330,.5f},{360,.04f},{400,.0f}},f);
  float frz=1-sstep(123,125.5f,f)*(1-sstep(135,145,f)); // breath held for one beat
  float fp=f;if(f>125&&f<135)fp=125;else if(f>=135)fp=f-10+0; // sway clock stops too
  float t=fp/24.f;
  // creature breathing: slow rise and fall with a catch, plus padding gait
  float br=sinf(t*2*PI*.24f)+.22f*sinf(t*2*PI*.48f+.8f);float pad=sinf(t*2*PI*lerp(.8f,2.4f,sstep(160,300,f)));
  float amp=.18f+.5f*clampf(fear);
  V p(x+laneX(z)*.5f,h,z);
  if(f>123&&f<151){float zz=hs.z-d;static float fz=-1;if(fz<0){float w5=W(125);V a(0);float s=0;for(int i=-6;i<=6;i++){float g=expf(-i*i/18.f);a+=herPos(w5+i*1.3f)*g;s+=g;}a=a/s;fz=a.z-keys({{118,8.1f},{160,7.5f}},125);}float k=sstep(121,125,f)*(1-sstep(135,150,f));p.z=lerp(zz,fz,k);}
  p.y+=.014f*br*(.6f+amp);p.x+=.045f*sinf(t*2*PI*.15f+.6f)*(.4f+amp)+.02f*pad*fear;p.y+=.018f*fabsf(pad)*fear;
  p.z+=.10f*n1(t*.45f,31)*sstep(80,110,f)*(1-sstep(300,320,f))*(f>120&&f<141?0.f:1.f)*(1-sstep(112,120,f)*(1-sstep(141,150,f)));
  V tgt(hs.x*.8f+.15f,keys({{0,1.35f},{70,1.30f},{112,1.22f},{236,1.15f},{260,.42f},{276,.50f},{304,1.18f},{320,1.22f}},f),hs.z);
  tgt.x+=lerp(-.9f,0,sstep(60,110,f));
  float roll=keys({{0,.01f},{80,.015f},{120,.03f},{150,.03f},{172,.105f},{236,.105f},{262,-.10f},{296,.209f},{318,.17f},{345,.05f},{372,.22f},{400,.35f}},f);
  float sh=fear*(f>360?0:1);auto hh=[&](float fr,int s){return n1(t*fr,s)*.65f+n1(t*fr*2.3f,s+7)*.35f;};
  float ay=hh(3.1f,1)*.010f*sh,ax=hh(3.4f,2)*.011f*sh,ar=hh(2.6f,3)*.012f*sh;p+=V(hh(2.7f,11),hh(3.0f,12),0)*.022f*sh;
  ay+=.008f*sinf(t*2*PI*.13f)*(f<330);
  V dir=tgt-p;float D=len(dir);dir=norm(dir);dir=norm(dir+V(ay,ax,0));
  c.mm=keys({{0,24},{74,24.5f},{112,35},{318,35},{362,100},{400,100}},f);
  V pos=p,look=dir;
  c.focus=D;c.ap=.006f;if(f<60)c.ap=.004f;
  float k5=sstep(306,324,f);
  if(k5>0){Tgt T=hairTarget(f);float dd=d5(f);V q=T.p+T.e2*dd;V dl=-T.e2;pos=lerp(p,q,k5);look=norm(lerp(dir,dl,k5));c.focus=lerp(D,dd,k5);c.ap=lerp(c.ap,dd*.0010f,k5);if(f<345)look=norm(look+V(ay,ax,0)*(1-sstep(324,345,f)));/* flinch as hair drags over the glass */{float br=sstep(322,330,f)*(1-sstep(356,372,f));roll+=.020f*br*n1(f*.33f,71);look=norm(look+V(n1(f*.27f,72),n1(f*.31f,73),0)*(.012f*br));}}
  camLook(c,pos,pos+look,roll+ar);return c;}
