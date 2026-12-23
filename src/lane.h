#pragma once
#include "human.h"
#include <array>
enum Mat{ROAD,CONC,PLAST,PAINTM,GLASS,LEAF,BARK,CABLE,BODYP,RUBBER,CHROME,SEAT,BULB,WINLIT,TANK,DIRT,TAILL};
struct SMesh{std::vector<V>v,n;std::vector<unsigned>t;std::vector<int>m;std::vector<V>c; // per tri
  void tri(V a,V b,V d,V N,int mt,V col){unsigned i=v.size();v.push_back(a);v.push_back(b);v.push_back(d);n.push_back(N);n.push_back(N);n.push_back(N);t.push_back(i);t.push_back(i+1);t.push_back(i+2);m.push_back(mt);c.push_back(col);}
  void quad(V a,V b,V d,V e,int mt,V col){V N=norm(cross(b-a,d-a));tri(a,b,d,N,mt,col);tri(a,d,e,N,mt,col);}
  void box(V lo,V hi,int mt,V col,float ry=0,V piv=V(0)){V p[8];for(int i=0;i<8;i++){p[i]=V(i&1?hi.x:lo.x,i&2?hi.y:lo.y,i&4?hi.z:lo.z);if(ry!=0)p[i]=piv+mul(rotY(ry),p[i]-piv);}
    int f[6][4]={{0,1,3,2},{4,5,7,6},{0,1,5,4},{2,3,7,6},{0,2,6,4},{1,3,7,5}};for(auto&q:f)quad(p[q[0]],p[q[1]],p[q[2]],p[q[3]],mt,col);}
  void cyl(V a,V b,float r0,float r1,int mt,V col,int seg=12,bool cap=true){V d=norm(b-a),x,y;basis(d,x,y);for(int i=0;i<seg;i++){float A=2*PI*i/seg,B=2*PI*(i+1)/seg;V na=x*cosf(A)+y*sinf(A),nb=x*cosf(B)+y*sinf(B);unsigned k=v.size();v.insert(v.end(),{a+na*r0,a+nb*r0,b+nb*r1,b+na*r1});n.insert(n.end(),{na,nb,nb,na});t.insert(t.end(),{k,k+1,k+2,k,k+2,k+3});m.push_back(mt);m.push_back(mt);c.push_back(col);c.push_back(col);if(cap)tri(b,b+na*r1,b+nb*r1,d,mt,col);}}
};
struct Wire{std::vector<V>p;float r;int m;V c;};
static SMesh SM;static std::vector<Wire> WR;
static Mesh SCO;static std::vector<int>SCOM;
static int SCOG;
static float rbox(V p,V b,float r){V q(fabsf(p.x)-b.x+r,fabsf(p.y)-b.y+r,fabsf(p.z)-b.z+r);V m(std::max(q.x,0.f),std::max(q.y,0.f),std::max(q.z,0.f));return len(m)+std::min(std::max(q.x,std::max(q.y,q.z)),0.f)-r;}
static float scooterSDF(V p){float best=1e9;auto U=[&](float d,int g){if(d<best){best=d;SCOG=g;}};float ax=fabsf(p.x);V q(ax,p.y,p.z);
  // body shell
  float taper=.72f+.28f*sstep(-.95f,-.3f,p.z);float body=rbox(V(p.x/taper,p.y-.50f-.10f*(-.3f-p.z)*.5f,p.z+.46f),V(.165f,.165f,.42f),.11f)*.8f;
  body=std::max(body,-(len(V(0,p.y-.22f,p.z+.60f))-.255f)); // rear wheel arch
  float fl=rbox(p-V(0,.285f,.08f),V(.165f,.035f,.26f),.03f);body=smin(body,fl,.06f);
  float t=clampf((p.y-.28f)/.66f);float zc=.36f+.13f*t-.05f*sinf(t*3.1f);float w=.155f+.06f*sinf(t*PI*.9f);float apr=rbox(V(p.x,p.y-.61f,(p.z-zc)+.35f*ax*ax*4),V(w,.35f,.030f),.028f)*.8f;body=smin(body,apr,.05f);
  float cow=ell(p-V(0,1.0f,.42f),V(.135f,.095f,.125f));body=smin(body,cow,.05f);
  float fen=std::max(fabsf(len(V(0,p.y-.22f,p.z-.64f))-.265f)-.012f,std::max(ax-.075f,.24f-p.y));body=smin(body,fen,.02f);U(body,BODYP);
  U(rbox(p-V(0,.735f+.03f*sinf((p.z+.35f)*5),-.36f),V(.135f,.045f,.37f),.045f),SEAT);
  for(float z:{-.60f,.64f}){V o=p-V(0,.22f,z);float rr=len(V(0,o.y,o.z))-.170f;U(sqrtf(rr*rr+o.x*o.x)-.050f,RUBBER);U(rbox(V(rr>0?0:0,0,0)+V(o.x,std::max(0.f,len(V(0,o.y,o.z))-.12f),0),V(.028f,.005f,.02f),.004f),CHROME);}
  U(caps(q,V(0,1.02f,.38f),V(.30f,1.03f,.31f),.016f,.016f),RUBBER);U(caps(q,V(.21f,1.026f,.335f),V(.335f,1.03f,.30f),.021f,.021f),RUBBER);
  U(caps(q,V(.225f,1.03f,.36f),V(.275f,1.21f,.36f),.006f,.006f),CHROME);U(ell(q-V(.285f,1.25f,.36f),V(.065f,.045f,.016f)),RUBBER);
  U(caps(q,V(.20f,1.0f,.40f),V(.31f,1.0f,.40f),.007f,.006f),CHROME);
  U(caps(q,V(.05f,.45f,.52f),V(.06f,.22f,.64f),.022f,.02f),CHROME);
  U(caps(q,V(.11f,.72f,-.66f),V(.085f,.76f,-.93f),.012f,.012f),CHROME);U(caps(q,V(.0f,.77f,-.945f),V(.085f,.76f,-.93f),.012f,.012f),CHROME);
  U(rbox(p-V(0,.605f,-.875f),V(.085f,.035f,.03f),.02f),TAILL);U(caps(p,V(.13f,.27f,-.35f),V(.14f,.30f,-.82f),.035f,.045f),CHROME);
  U(caps(p,V(-.12f,.25f,-.1f),V(-.24f,.02f,-.02f),.012f,.012f),CHROME);
  U(rbox(p-V(0,.40f,-.93f),V(.07f,.09f,.008f),.006f),RUBBER);
  return best;}
static void addMesh(const Mesh&M,const std::vector<int>&mt,V pos,float ry,V paint,float lean=0){unsigned b=SM.v.size();M3 R=mul(rotY(ry),rotZ(lean));for(size_t i=0;i<M.v.size();i++){SM.v.push_back(pos+mul(R,M.v[i]));SM.n.push_back(mul(R,M.n[i]));}
  for(size_t i=0;i<M.t.size();i+=3){for(int k=0;k<3;k++)SM.t.push_back(b+M.t[i+k]);int m=mt[M.t[i]];SM.m.push_back(m);SM.c.push_back(m==BODYP?paint:m==CHROME?V(.35f):m==TAILL?V(.25f,.01f,.01f):V(.018f));}}
static void leafAt(Rng&R,V p,float s,int s2=0){V d=norm(V(R.g(),R.g()*.5f-.2f,R.g())),x,y;basis(d,x,y);V col=lerp(hex(0x2b2a17),hex(0x4d4628),R.f());float a=s,b=s*.36f;if(s2>0){V u=d*(b*.55f);V m0=p-x*a,m1=p+x*a,l0=p-x*(a*.35f)+y*b+u,l1=p+x*(a*.3f)+y*(b*.85f)+u,r0=p-x*(a*.35f)-y*b+u,r1=p+x*(a*.3f)-y*(b*.85f)+u;SM.quad(m0,l0,l1,m1,LEAF,col);SM.quad(m0,r0,r1,m1,LEAF,col);}else SM.quad(p-x*a,p+y*b,p+x*a,p-y*b,LEAF,col);}
static void branch(Rng&R,V p,V d,float r,float L,int lev,V cc,V cr){Wire w;w.m=BARK;w.c=hex(0x3a3027);w.r=r;int n=6;w.p.push_back(p);for(int i=0;i<n;i++){d=norm(d+V(R.g(),R.g()*.6f,R.g())*.13f+V(0,lev==0?.06f:-.02f,0));p+=d*(L/n);w.p.push_back(p);
    if(lev>0&&i>=1&&R.f()<.75f&&lev<4){V a,b;basis(d,a,b);float A=R.f()*2*PI;V nd=norm(d+(a*cosf(A)+b*sinf(A))*.85f+V(0,.05f,0));branch(R,p,nd,r*.55f,L*.62f,lev+1,cc,cr);}
    if(lev>=3){for(int k=0;k<10;k++)leafAt(R,p+V(R.g(),R.g()*.7f,R.g())*.27f,R.r(.026f,.055f));}}
  WR.push_back(w);if(lev==0){for(int k=0;k<6;k++){float A=k*1.05f+R.f();branch(R,p,norm(V(cosf(A),.55f+.3f*R.f(),sinf(A))),r*.55f,3.0f,1,cc,cr);}}}
static void gate(Rng&R,float x,float z0,float z1,float h,V col,int type){float s=x>0?1:-1;float dx=.03f;auto bar=[&](float za,float zb,float ya,float yb,float t){SM.box(V(x-t,ya,za),V(x+t,yb,zb),PAINTM,col);};
  bar(z0,z1,.12f,.18f,dx);bar(z0,z1,h-.06f,h,dx);bar(z0,z1,h*.52f,h*.52f+.05f,dx);bar((z0+z1)/2-.03f,(z0+z1)/2+.03f,.12f,h,dx);bar(z0,z0+.05f,.1f,h,dx);bar(z1-.05f,z1,.1f,h,dx);
  if(type!=1)bar(z0,z1,.16f,h*.53f,.008f);if(type==2)bar(z0,z1,.16f,h-.1f,.008f);
  for(float z=z0+.12f;z<z1;z+=.12f)bar(z-.009f,z+.009f,.15f,h+(type==1?.12f:0),.009f);}
static void initLane(){Rng R(77);SM.box(V(-3.16f,1.58f,34.12f),V(-3.02f,1.82f,34.28f),BULB,V(-2));SM.box(V(-3.2f,1.82f,34.06f),V(-2.98f,1.86f,34.34f),PAINTM,V(.05f));SM.box(V(3.02f,1.93f,47.12f),V(3.16f,2.17f,47.28f),BULB,V(-1));SM.box(V(2.98f,2.17f,47.06f),V(3.2f,2.21f,47.34f),PAINTM,V(.05f));
  // road strip and ground
  SM.quad(V(-2.75f,0,-6),V(2.75f,0,-6),V(2.75f,0,130),V(-2.75f,0,130),ROAD,V(.05f));
  SM.quad(V(-30,-.02f,-6),V(30,-.02f,-6),V(30,-.02f,130),V(-30,-.02f,130),DIRT,V(.07f,.055f,.04f));
  for(int s=-1;s<=1;s+=2)for(float z=-6;z<110;){float L=R.r(.55f,.95f);float dy=R.r(-.015f,.02f);if(R.f()>.05f)SM.box(V(s*3.0f-.29f,-.1f,z+.012f),V(s*3.0f+.29f,.11f+dy,z+L-.012f),CONC,V(R.r(.16f,.24f))*V(1,.97f,.9f),R.g()*.012f,V(s*3.f,0,z));z+=L;}
  V pal[]={hex(0xa89272),hex(0x8d8272),hex(0xb3a083),hex(0x93775a),hex(0x857c70),hex(0xa58b62),hex(0x7d7462),hex(0x9a8268)};
  for(int s=-1;s<=1;s+=2)for(float z=-9+(s>0?3.5f:0);z<105;){float W=R.r(9,12);float z1=z+W-.5f;V pc=pal[R.next()%8];V wc=lerp(pc,V(.35f),R.f()*.6f);float wx=3.32f;float h=R.r(1.35f,1.75f);
    float gz=z+R.r(.8f,W-4.6f),gw=R.r(2.8f,3.3f);auto wall=[&](float a,float b){if(b-a<.1f)return;SM.box(V(std::min(s*wx,s*(wx+.18f)),0,a),V(std::max(s*wx,s*(wx+.18f)),h,b),PLAST,wc);SM.box(V(std::min(s*(wx-.05f),s*(wx+.23f)),h,a),V(std::max(s*(wx-.05f),s*(wx+.23f)),h+.07f,b),CONC,V(.25f));};
    wall(z,gz-.35f);wall(gz+gw+.35f,z1+.5f);
    for(float q:{gz-.35f,gz+gw}){SM.box(V(std::min(s*(wx-.08f),s*(wx+.28f)),0,q),V(std::max(s*(wx-.08f),s*(wx+.28f)),h+.35f,q+.35f),PLAST,wc*.9f);SM.box(V(std::min(s*(wx-.13f),s*(wx+.33f)),h+.35f,q-.05f),V(std::max(s*(wx-.13f),s*(wx+.33f)),h+.43f,q+.4f),CONC,V(.25f));}
    V gc[]={hex(0x2e2b27),hex(0x3a2c20),hex(0x26231e),hex(0x555048)};gate(R,s*(wx+.08f),gz,gz+gw,h+.12f,gc[R.next()%4],R.next()%3);
    // house
    int fl=2+(R.f()<.55f);float hx=wx+R.r(1.5f,2.3f),fh=3.15f;float D=9;float x0=std::min(s*hx,s*(hx+D)),x1=std::max(s*hx,s*(hx+D));SM.box(V(x0,0,z+.4f),V(x1,fl*fh,z1-.4f),PLAST,pc);
    // parapet, stair room, tank
    float top=fl*fh;SM.box(V(s*hx-.08f,top,z+.35f),V(s*hx+.08f,top+.95f,z1-.35f),PLAST,pc*.9f);SM.box(V(x0,top,z+.35f),V(x1,top+.95f,z+.5f),PLAST,pc*.9f);SM.box(V(x0,top,z1-.5f),V(x1,top+.95f,z1-.35f),PLAST,pc*.9f);
    float sz=R.r(z+1,z1-4);SM.box(V(std::min(s*(hx+2),s*(hx+5)),top,sz),V(std::max(s*(hx+2),s*(hx+5)),top+2.4f,sz+3),PLAST,pc*.8f);V tk(s*(hx+3.2f),top+2.4f,sz+1.4f);SM.cyl(tk,tk+V(0,1.3f,0),.62f,.6f,TANK,V(.02f),20);SM.cyl(tk+V(0,1.3f,0),tk+V(0,1.55f,0),.6f,.2f,TANK,V(.02f),20);
    for(int f=0;f<fl;f++){float y=f*fh;int nw=2+(W>10.5f);for(int k=0;k<nw;k++){float wz=z+.4f+(k+.5f)*(W-1.3f)/nw,ww=R.r(.55f,.85f);bool door=f>0&&k==(int)(R.f()*nw);float y0=y+(door?.12f:.95f),y1=y+2.25f;float fx=s*hx;float o=-s*.0f;
        bool lit=R.f()<.10f&&z>4;V wl=R.f()<.6f?V(1,.62f,.28f):V(1,.78f,.5f);
        SM.box(V(std::min(fx-s*.02f,fx+s*.1f),y0,wz-ww),V(std::max(fx-s*.02f,fx+s*.1f),y1,wz+ww),lit?WINLIT:GLASS,lit?wl*R.r(.25f,.6f):V(.012f,.016f,.018f));
        SM.box(V(fx-s*.0f-.05f,y0-.06f,wz-ww-.06f),V(fx+.05f,y0,wz+ww+.06f),CONC,V(.3f));
        for(int b=0;b<=6;b++){float bz=wz-ww+b*ww/3;SM.box(V(fx-s*.055f-.008f,y0,bz-.008f),V(fx-s*.055f+.008f,y1,bz+.008f),PAINTM,V(.03f));}for(int b=1;b<4;b++){float by=lerp(y0,y1,b/4.f);SM.box(V(fx-s*.055f-.008f,by-.008f,wz-ww),V(fx-s*.055f+.008f,by+.008f,wz+ww),PAINTM,V(.03f));}
        SM.box(V(std::min(fx,fx-s*.5f),y1+.1f,wz-ww-.2f),V(std::max(fx,fx-s*.5f),y1+.17f,wz+ww+.2f),CONC,V(.28f));
        if(R.f()<.25f&&f>0)SM.box(V(std::min(fx,fx-s*.32f),y0-.75f,wz-.4f),V(std::max(fx,fx-s*.32f),y0-.2f,wz+.4f),PAINTM,V(.45f));}
      if(f>0&&R.f()<.8f){float a=z+R.r(.6f,2.5f),b=a+R.r(3,5);b=std::min(b,z1-.5f);float dp=R.r(.9f,1.3f);float fx=s*hx;SM.box(V(std::min(fx,fx-s*dp),y-.12f,a),V(std::max(fx,fx-s*dp),y+.02f,b),CONC,pc*.85f);
        if(R.f()<.5f){SM.box(V(fx-s*dp-.05f,y,a),V(fx-s*dp+.05f,y+.95f,b),PLAST,pc*.95f);}else{for(float q=a;q<b;q+=.13f)SM.box(V(fx-s*dp-.01f,y,q-.01f),V(fx-s*dp+.01f,y+.95f,q+.01f),PAINTM,V(.04f));SM.box(V(fx-s*dp-.025f,y+.93f,a),V(fx-s*dp+.025f,y+.98f,b),PAINTM,V(.05f));}
        // clothes line
        if(R.f()<.5f)for(int k=0;k<4;k++){float q=lerp(a+.4f,b-.4f,(k+.5f)/4);float ww=R.r(.18f,.32f),hh=R.r(.5f,.95f);SM.quad(V(fx-s*dp*.8f,y+2.0f,q-ww),V(fx-s*dp*.8f,y+2.0f,q+ww),V(fx-s*dp*.82f,y+2.0f-hh,q+ww*.9f),V(fx-s*dp*.78f,y+2.0f-hh,q-ww*.95f),SEAT,lerp(pal[R.next()%8],V(.1f),.4f));}}}
    for(int k=0;k<2;k++){float q=R.r(z+.6f,z1-.6f);SM.cyl(V(s*hx-s*.06f,0,q),V(s*hx-s*.06f,top,q),.045f,.045f,PAINTM,V(.2f),8,false);}
    // pots on wall / plants
    for(int k=0;k<3;k++)if(R.f()<.6f){float q=R.r(z+.3f,gz-.6f>z+.4f?gz-.6f:z+.5f);V b(s*(wx+.09f),h+.07f,q);SM.cyl(b,b+V(0,.2f,0),.08f,.12f,PLAST,hex(0x5e5040),12);for(int j=0;j<60;j++)leafAt(R,b+V(R.g()*.13f,.32f+R.g()*.12f,R.g()*.13f),R.r(.03f,.06f),1);}
    if(R.f()<.75f){float q=R.r(z+1,z1-1);V b(s*(wx+.75f),h+.5f,q);for(int j=0;j<1700;j++)leafAt(R,b+V(R.g()*.32f,R.g()*.38f,R.g()*.75f),R.r(.026f,.050f),1);}
    z+=W;}
  // lamp posts
  for(int i=0;i<NL;i++){float s=LAMPS[i].side,z=LAMPS[i].z;SM.cyl(V(s*2.72f,0,z),V(s*2.72f,6.1f,z),.075f,.05f,PAINTM,V(.12f),14);SM.cyl(V(s*2.72f,6.0f,z),V(s*1.55f,6.22f,z),.03f,.025f,PAINTM,V(.12f),8);SM.box(V(s*1.35f-.30f,6.13f,z-.10f),V(s*1.35f+.30f,6.24f,z+.10f),PAINTM,V(.14f));SM.box(V(s*2.72f-.12f,1.5f,z-.1f),V(s*2.72f+.12f,2.0f,z+.1f),PAINTM,V(.2f));}
  // utility poles + cables
  std::vector<V>pole;for(int s=-1;s<=1;s+=2)for(float z=(s>0?4:9.5f);z<100;z+=R.r(10.5f,13)){V p(s*2.80f,0,z);SM.cyl(p,p+V(0,7.4f,0),.12f,.085f,CONC,V(.22f),12);SM.box(p+V(-.7f,6.7f,-.05f),p+V(.7f,6.8f,.05f),PAINTM,V(.1f));
      for(int k=0;k<5;k++){Wire w;w.r=.008f;w.m=CABLE;w.c=V(.012f);V c=p+V(-s*.16f,R.r(5.2f,6.3f),R.g()*.1f);float rr=R.r(.14f,.30f);for(int j=0;j<=26;j++){float a=j*.72f;w.p.push_back(c+V(R.g()*.025f-s*.04f,cosf(a)*rr*(1+.25f*R.g()*.4f),sinf(a)*rr*.8f));}WR.push_back(w);}
      pole.push_back(p);}
  for(size_t i=0;i+1<pole.size();i++){V a=pole[i],b=pole[i+1];if(a.x*b.x<0)continue;for(int k=0;k<11;k++){Wire w;w.r=R.r(.005f,.013f);w.m=CABLE;w.c=V(.012f);float y=R.r(5.3f,6.9f);V p=a+V(R.g()*.25f,y,0),q=b+V(R.g()*.25f,y+R.g()*.2f,0);float sag=R.r(.15f,.85f);for(int j=0;j<=16;j++){float t=j/16.f;w.p.push_back(lerp(p,q,t)-V(R.g()*.012f,sag*4*t*(1-t),0));}WR.push_back(w);}}
  for(size_t i=0;i<pole.size();i++){for(int k=0;k<4;k++){V p=pole[i]+V(0,R.r(5.4f,6.7f),0);float s=pole[i].x>0?-1:1;V q=k<3?V(s*R.r(4.8f,5.6f),R.r(5.f,7.5f),p.z+R.r(-6,6)):V(-s*5.2f,R.r(4,7),p.z+R.r(-3,3));Wire w;w.r=R.r(.005f,.010f);w.m=CABLE;w.c=V(.012f);float sag=R.r(.2f,.9f);for(int j=0;j<=16;j++){float t=j/16.f;w.p.push_back(lerp(p,q,t)-V(0,sag*4*t*(1-t),0));}WR.push_back(w);}}
  // rain trees
  float tz[][2]={{1,8.3f},{-1,18.8f},{1,31.8f},{-1,41},{1,52},{-1,64}};for(auto&q:tz){V p(q[0]*2.95f,0,q[1]);branch(R,p,V(-q[0]*.10f,1,0),.23f,4.6f,0,p,V(4));}
  // scooters
  marchTet([&](V p){return scooterSDF(p);},V(-.40f,-.02f,-1.0f),V(.40f,1.34f,.98f),.0085f,SCO);SCOM.resize(SCO.v.size());for(size_t i=0;i<SCO.v.size();i++){scooterSDF(SCO.v[i]);SCOM[i]=SCOG;}
  addMesh(SCO,SCOM,V(-1.20f,0,2.45f),.34f,hex(0x3b3834),-.10f);
  addMesh(SCO,SCOM,V(2.25f,0,11.2f),-1.15f,hex(0x4a3524),.10f);addMesh(SCO,SCOM,V(2.2f,0,12.3f),-1.05f,hex(0x20242a),.10f);
  addMesh(SCO,SCOM,V(-2.25f,0,24.6f),1.2f,hex(0x3d3a34),-.1f);addMesh(SCO,SCOM,V(2.3f,0,33.5f),-1.3f,hex(0x7b7264),.1f);addMesh(SCO,SCOM,V(-2.3f,0,38.4f),1.15f,hex(0x55402c),-.1f);addMesh(SCO,SCOM,V(-2.28f,0,39.4f),1.2f,hex(0x22262a),-.1f);addMesh(SCO,SCOM,V(2.3f,0,49),-1.2f,hex(0x4b4638),.1f);
}
