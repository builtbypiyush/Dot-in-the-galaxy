#pragma once
#include "rt.h"
#include "micro.h"
#include "camA.h"
// =============== colour that flows, never flashes ==========================
static V wave(float p){static const V C[4]={V(1.f,.015f,.36f),V(.22f,1.f,.015f),V(.20f,.03f,1.f),V(1.f,.26f,.012f)};p=p-floorf(p);p*=4;int i=(int)p;float u=p-i;u=sstep(.22f,.78f,u);V a=C[i&3],b=C[(i+1)&3];V m=lerp(a,b,u);float s=1-.80f*4*u*(1-u);return m*s;}
static float kick(float f){if(f<400)return 0;float b=(f-400)/10.f;float u=b-floorf(b);return expf(-u*3.4f)*sstep(-.02f,.06f,u);} // one per beat, 2.4 Hz, gentle
static float bassMove(float f){return f/10.f;}
static float frostR(float f){return f<519?0:expf(keys({{519,-3.f},{527,.1f},{533,.75f},{543,2.6f},{552,4.3f},{560,6.4f},{568,9.f},{590,11.f}},f))-.05f;}
static float warpB(float f){return f>=520||f<=400?f:keys({{400,400},{404,409},{410,422},{420,438},{436,459},{458,484},{488,505},{520,520}},f);}
// frost spreads in fingers, not as a circle: distance is warped by noise fixed to the ground
static float frostD(float x,float z){float d=sqrtf(x*x+z*z);if(d<.05f)return d;float c=x/d,s=z/d,l=logf(d+1);float k=sstep(1.2f,5.f,d);float n=(fbm(V(c*2.3f+l*1.5f+3,s*2.3f-l*.8f+5,l*1.9f),4)-.5f)*2.1f+(vnoise(x*.55f+9,z*.55f)-.5f)*.55f;return d*expf(k*n);}
static float camD(float f){return expf(keys({{400,logf(.23f)},{404,logf(.80f)},{410,logf(1.85f)},{420,logf(4.1f)},{436,logf(8.7f)},{455,logf(18.f)},{478,logf(39.f)},{500,logf(70.f)},{522,logf(104.f)},{548,logf(128.f)},{578,logf(152.f)},{606,logf(205.f)},{622,logf(400.f)},{636,logf(900.f)},{652,logf(4200.f)},{668,logf(26000.f)},{690,logf(1.5e5f)}},f));}
static float kappa(float f){return f<566?0:expf(keys({{566,logf(1e-6f)},{580,logf(.0007f)},{594,logf(.0034f)},{608,logf(.0076f)},{618,logf(.0088f)}},f));}
static const V TB(.30f,.42f,-.56f);
struct CamB{Cam c;float D;};
static float rollMatch(){static float r=99;if(r>90){Cam c=camA(389);Tgt T=hairTarget(389);r=atan2f(dot(T.tau,c.r),dot(T.tau,c.u));}return r;}
static float kick(float f);
static CamB camB(float f0){CamB B;float D=camD(f0);D*=1-.030f*kick(f0)*sstep(406,430,f0)*(1-sstep(520,545,f0));float f=warpB(f0);B.D=D;float k=kappa(f);
  float el=keys({{400,.02f},{410,-.14f},{424,-.10f},{440,.09f},{460,.15f},{480,.25f},{500,.33f},{520,.37f},{560,.44f},{590,.55f},{606,.72f},{618,.55f},{630,.20f},{645,.16f},{700,.16f}},f);
  float az=keys({{400,-.52f},{420,-.42f},{460,-.30f},{520,-.16f},{600,.10f},{630,.34f},{660,.42f},{720,.5f}},f);
  V e(sinf(az)*cosf(el),sinf(el),-cosf(az)*cosf(el));
  V piv=lerp(TB,V(0,1.5f,0),sstep(404,436,f));if(k>0){float s=sstep(585,622,f);piv=lerp(piv,V(0,-1/k,0),s*std::min(1.f,(D*D)*k*k*.35f));}
  V p=piv+e*D;if(p.y<.12f&&k<1e-5f)p.y=.12f+(p.y-.12f)*.05f;
  V tg=TB;float g=sstep(405,420,f);tg=lerp(tg,V(.05f,2.25f,0),g*(1-sstep(434,456,f)));tg=lerp(tg,V(0,2.0f,0),sstep(434,456,f));
  // once the field opens, lift the gaze so the hero sinks and the horizon comes in
  float up=sstep(462,500,f)*(1-sstep(596,618,f));tg=tg+V(0,D*.17f*up,0)+V(0,0,D*.10f*up);
  if(k>0)tg=lerp(tg,V(0,-1/k,0),sstep(592,618,f));
  float mm=keys({{400,100},{416,42},{430,26},{460,25},{520,24},{600,27},{640,35},{720,35}},f);
  float t=(f-400)/24;float roll=rollMatch()*(1-sstep(400,446,f))+.05f*sinf(t*.7f)*sstep(430,470,f)+keys({{600,0},{640,.25f},{720,.42f}},f);
  camLook(B.c,p,tg,roll);B.c.mm=mm;B.c.focus=lerp(len(p-TB),len(p-V(0,2,0)),sstep(405,430,f));B.c.ap=D<60?B.c.focus*lerp(.0010f,.0035f,sstep(404,430,f)):0;
  B.c.p+=V(n1(t*1.1f,41),n1(t*1.3f,42),0)*(B.D*.006f);{float sh=.050f*expf(-(f0-400)/5.f);float q=f0-400;B.c.p+=(B.c.r*n1(q*.9f,81)+B.c.u*n1(q*.9f,82))*(sh*B.D);}return B;}
// =============== mushroom -> ice tower =====================================
static const int NLV=18,NVAR=3;
struct BM{std::vector<V>v,n;std::vector<unsigned>t;int nu,nj;};
static const int J0=16,J1=16,J2=5,J3=26;
static void profile(int j,float&r,float&y,int&part,float&s){ // mushroom profile (unit: cap radius 1.6, height ~3.2)
  if(j<=J0){s=j/(float)J0;part=0;y=2.12f*s;r=.27f+.26f*expf(-y*3.2f)+.05f*sinf(s*PI)-.03f*s;}
  else if(j<=J0+J1){s=(j-J0)/(float)J1;part=1;r=lerp(.24f,1.55f,s);y=2.12f+.20f*sinf(s*PI*.55f)-.32f*s*s;}
  else if(j<=J0+J1+J2){s=(j-J0-J1)/(float)J2;part=2;float a=-PI*.5f+s*PI*.72f;r=1.55f+.07f*cosf(a);y=2.0f+.03f+.07f*sinf(a);}
  else{s=(j-J0-J1-J2)/(float)J3;part=3;float a=s*PI*.5f;r=1.585f*powf(cosf(a),.86f);y=2.05f+.98f*powf(sinf(a),.92f)+.10f*expf(-powf(r/.35f,2));if(j==J0+J1+J2+J3)r=0;}}
static float gillf(float th,int n){float x=fractf(th*n/(2*PI));return 1-fabsf(2*x-1);}
static BM makeM(int nu,int sub,float m,int var,bool gills){BM M;M.nu=nu;int nj=(J0+J1+J2+J3)*sub;M.nj=nj;M.v.resize((nu+1)*(nj+1));
  for(int j=0;j<=nj;j++){float jf=j/(float)sub;int a=std::min((int)jf,J0+J1+J2+J3-1);float fu=jf-a;float r0,y0,r1,y1,s0,s1;int p0,p1;profile(a,r0,y0,p0,s0);profile(a+1,r1,y1,p1,s1);float r=lerp(r0,r1,fu),y=lerp(y0,y1,fu);float q=j/(float)nj;
    for(int i=0;i<=nu;i++){float th=2*PI*i/nu;float rr=r*(1+.045f*sinf(3*th+var*2)+.02f*sinf(7*th+var)),yy=y+(jf>J0?.07f*sinf(2*th+var)*r/1.6f:0);
      if(gills&&jf>J0&&jf<J0+J1){float s=(jf-J0)/J1;yy-=.115f*powf(gillf(th,96),.7f)*sinf(PI*clampf(s*1.02f))*1.0f;}
      V a0(rr*cosf(th),yy,rr*sinf(th));
      // ice: leaning faceted spire with shoulder crystals
      float h=6.2f+1.6f*var;float hex=cosf(PI/6)/cosf(fmodf(th+var*.4f+q*.5f,PI/3)-PI/6);float shoulder=0;for(int c=0;c<4;c++){float ca=c*1.7f+var,ch=.22f+.13f*c;float dt=cosf(th-ca);shoulder=std::max(shoulder,std::max(0.f,dt-.55f)*1.5f*(q<ch?1.f-.35f*q/ch:std::max(0.f,1-(q-ch)*7)));}
      float ri=(1.05f*(1-powf(q,1.25f))+.03f*(1-q))*hex*(1+.10f*sinf(q*23+var))+shoulder*.8f;float yi=h*powf(q,1.05f);V b0(ri*cosf(th)+q*q*.35f*sinf(var*2.1f),yi,ri*sinf(th)+q*q*.3f);if(j==nj){b0=V(q*q*.35f*sinf(var*2.1f),yi,.3f);}
      float mm=sstep(0,1,clampf(m*1.5f-.5f*(1-q)));M.v[j*(nu+1)+i]=lerp(a0,b0,mm);}}
  for(int j=0;j<nj;j++)for(int i=0;i<nu;i++){unsigned a=j*(nu+1)+i;for(unsigned q:{a,a+1,a+nu+2,a,a+nu+2,a+nu+1})M.t.push_back(q);}
  M.n.assign(M.v.size(),V(0));for(size_t k=0;k<M.t.size();k+=3){V c=cross(M.v[M.t[k+1]]-M.v[M.t[k]],M.v[M.t[k+2]]-M.v[M.t[k]]);for(int q=0;q<3;q++)M.n[M.t[k+q]]+=c;}
  for(int j=0;j<=nj;j++){V s=M.n[j*(nu+1)]+M.n[j*(nu+1)+nu];M.n[j*(nu+1)]=M.n[j*(nu+1)+nu]=s;}for(auto&n:M.n)n=norm(n);return M;}
static BM MB[NVAR][NLV+1];static RTCScene MS[NVAR][NLV+1];
struct Inst{float x,z,s,ry,seed,tx,tz;int var;};static std::vector<Inst>IN;
static std::vector<F4>RTV;static std::vector<unsigned>RTI;static std::vector<float>RTS;static std::vector<int>RTK; // roots
static void initB(){if(WT.empty())initHuman();
  #pragma omp parallel for collapse(2) schedule(dynamic)
  for(int v=0;v<NVAR;v++)for(int l=0;l<=NLV;l++)MB[v][l]=makeM(72,1,l/(float)NLV,v,false);
  for(int v=0;v<NVAR;v++)for(int l=0;l<=NLV;l++){MS[v][l]=rtcNewScene(DEV);attach(MS[v][l],triGeom({MB[v][l].v},MB[v][l].t),0);rtcCommitScene(MS[v][l]);}
  std::vector<V>path;for(float f=400;f<500;f+=2){V p=camB(f).c.p;if(p.y<5)path.push_back(p);}
  Rng R(31);const float SX=4.7f,SZ=4.1f;for(int i=-90;i<=90;i++)for(int j=-103;j<=103;j++){if(i==0&&j==0)continue;Inst n;n.x=i*SX+R.g()*.22f;n.z=j*SZ+(i&1?SZ*.5f:0)+R.g()*.28f;n.s=R.r(.72f,1.12f);n.ry=R.f()*6.28f;n.seed=R.f();n.var=R.next()%NVAR;n.tx=R.g()*.05f;n.tz=R.g()*.05f;float dc=sqrtf(n.x*n.x+n.z*n.z);if(dc>420)continue;bool ok=true;for(auto&p:path){float dx=p.x-n.x,dz=p.z-n.z;float need=p.y<3.6f*n.s+.3f?1.72f*n.s+.30f:0;if(dx*dx+dz*dz<need*need)ok=false;}if(ok)IN.push_back(n);}
  // roots: the hair's own strands, bent into a mushroom's mycelium
  const Micro&M=micro();const float U=.105f;V e2=norm(camB(400).c.p-TB);V tau=norm(V(0,1,0)-e2*e2.y);V e1=cross(tau,e2);
  struct Cl{V p,f,r;float D;};std::vector<Cl>clr;for(float f=399.5f;f<409;f+=.75f){CamB q=camB(f);clr.push_back({q.c.p,q.c.f,q.c.r,std::min(q.D,1.2f)});}
  auto addC=[&](const std::vector<V>&p_,const std::vector<float>&r_,int k){std::vector<V>p;std::vector<float>rr2;for(size_t j=0;j+1<p_.size();j++)for(int q=0;q<4;q++){float u=q*.25f;V a=p_[j?j-1:0],b=p_[j],c=p_[j+1],d=p_[std::min(p_.size()-1,j+2)];p.push_back(b+(c-a+(a*2-b*5+c*4-d+((b-c)*3+d-a)*u)*u)*(.5f*u));rr2.push_back(lerp(r_[j],r_[j+1],u));}const std::vector<float>&r=rr2;{float best=1e9,sg=1;for(auto&q:p)for(auto&w:clr){V e=q-w.p;float a=dot(e,w.f);if(a<-.05f*w.D||a>.7f*w.D)continue;V pe=e-w.f*a;float rr=len(pe)/w.D;if(rr<best){best=rr;sg=dot(pe,e1)>=0?1:-1;}}
    for(auto&q:p){float mv=0;for(auto&w:clr){V e=q-w.p;float a=dot(e,w.f);float wa=sstep(-.12f,.02f,a/w.D)*(1-sstep(.55f,.95f,a/w.D));if(wa<=0)continue;float x=dot(e,e1)*sg;V ot=e-w.f*a-e1*(x*sg);float y=len(ot);mv=std::max(mv,.30f*w.D*wa*expf(-(x*x+y*y)/(.30f*w.D*w.D)));}q+=e1*(sg*mv);}}for(size_t j=0;j<p.size();j++){if(j+1<p.size()){RTI.push_back(RTV.size());RTK.push_back(k);}RTV.push_back({p[j].x,p[j].y,p[j].z,r[j]});RTS.push_back(j*.25f);}};
  for(int k=0;k<MN;k++){std::vector<V>p;std::vector<float>r;Rng Q(k+900);float A=Q.f()*2*PI;V out0;for(int j=0;j<MP;j++){V l=M.p[k*MP+j]*U;float s=l.y;V q=TB+e1*l.x+e2*l.z;float y=TB.y+s;float rad=M.r[k*MP+j]*U;
      if(s>0){float us=1.55f*tanhf(s/1.55f);y=TB.y+us;float g=sstep(.3f,2.6f,s);V ax(q.x,0,q.z);float L=len(ax);V hug=norm(ax)*(.27f+.26f*expf(-y*3.2f)+.012f);q=lerp(V(q.x,0,q.z),hug,g);rad*=1-.75f*sstep(.6f,2.5f,s);}
      else{float lim=TB.y-.05f;float down=-s;float dn=lim*tanhf(down/lim);float ex=down-dn;y=TB.y-dn+.03f*sinf(ex*3+k)*sstep(0,1,ex)*.6f;V o=norm(V(q.x+.35f*cosf(A),0,q.z+.35f*sinf(A)));float wig=n1(ex*.9f+k*3.1f,5)*.5f+n1(ex*2.9f+k*1.7f,6)*.16f;q=V(q.x,0,q.z)+o*ex+V(-o.z,0,o.x)*(wig*sstep(0,.8f,ex));rad*=1-.45f*sstep(1,6,ex);}
      p.push_back(V(q.x,std::max(y,.004f),q.z));r.push_back(std::max(rad,.0016f));}addC(p,r,k);}
  for(int k=0;k<420;k++){Rng Q(k+7000);float A=Q.f()*2*PI;{V dA(cosf(A),0,sinf(A));if(dot(dA,norm(V(e2.x,0,e2.z)))>.35f)continue;}float rr=.45f;V p(cosf(A)*rr,.45f*Q.f()+.05f,sinf(A)*rr);V d=norm(V(cosf(A),-.35f,sinf(A)));std::vector<V>P;std::vector<float>r;float r0=.004f+.016f*powf(Q.f(),3);for(int j=0;j<46;j++){P.push_back(p);r.push_back(r0*(1-.6f*j/46.f));d=norm(d+V(Q.g(),Q.g()*.25f,Q.g())*.22f);if(p.y<.03f)d.y=fabsf(d.y)*.3f;else d.y-=.05f;p+=d*(.05f+.0035f*j);p.y=std::max(p.y,.006f);}addC(P,r,MN+k);}
  fprintf(stderr,"instances %zu, root segs %zu\n",IN.size(),RTI.size());}
// =============== patterns ==================================================
static float voro(float x,float y,float&id){int X=(int)floorf(x),Y=(int)floorf(y);float d1=9,d2=9;V a,b;for(int j=-1;j<=1;j++)for(int i=-1;i<=1;i++){float px=X+i+h1(X+i,Y+j,1)-x,py=Y+j+h1(X+i,Y+j,2)-y;float d=px*px+py*py;if(d<d1){d2=d1;b=a;d1=d;a=V(px,py,0);id=h1(X+i,Y+j,3);}else if(d<d2){d2=d;b=V(px,py,0);}}V m=(a+b)*.5f,n=norm(b-a);return fabsf(dot(m,n));}
static V capGlow(float u,float th,float f,float D,float seed,float ph,float lod){ // u 0 centre .. 1 rim : rings unfold outwards
  float t=(f-400)/24;float lr=logf(u+.045f);float z=lr*2.1f+1.5f*u*u*u-t*.85f-logf(std::max(D,.5f))*.55f+seed*6;int n=6+2*(int)(seed*4);float a=fabsf(fractf(th*n/(2*PI))*2-1);
  float w1=sinf(z*2*PI*.5f+a*3.2f+1.3f*sinf(a*5+z*3));float w2=sinf(z*2*PI-a*6.5f+1.1f*cosf(z*4.1f+a*9));float w3=sinf(z*2*PI*2+a*13+2*w1);
  float soft=1+lod*2;float l1=expf(-fabsf(w1)*12.f/soft),l2=expf(-fabsf(w2)*10.f/soft),l3=expf(-fabsf(w3)*4.5f/soft)*(1-clampf(lod));
  V A=wave(ph),B_=wave(ph+.17f),C=wave(ph+.5f);float fill=.012f+.05f*powf(w2*.5f+.5f,2)+.34f*lod;V o_=A*(powf(l1,1.4f)*2.0f+fill)+B_*(powf(l2,1.5f)*(1-.6f*clampf(lod)))*(1-l1*.7f);return o_+C*(powf(l3,1.5f)*.45f*(1-l1)*(1-l2));}
static float fieldPh(float x,float z,float f){float d=sqrtf(x*x+z*z);return .36f+.0135f*d+.30f*vnoise(x*.018f+9,z*.018f+4)+.005f*x-(f-400)/24*.33f;}
static V auroraCol(float h){return lerp(V(.04f,1.f,.42f),V(.42f,.05f,1.f),sstep(.12f,.85f,h));}
// flat coordinates on the curling world
static inline void flat(V P,float k,float&fx,float&fz,V&N,float&alt){N=norm(V(k*P.x,1+k*P.y,k*P.z));float r=sqrtf(P.x*P.x+P.z*P.z);float s=1;if(k>1e-7f){float R=1/k;float a=atan2f(r,R+P.y);s=r>1e-6f?a*R/r:1;V c=P+V(0,R,0);alt=len(c)-R;if(R>1e5)alt=P.y;}else alt=P.y;fx=P.x*s;fz=P.z*s;}
static inline V bend(float x,float z,float k,V&up){float d=sqrtf(x*x+z*z);if(k<1e-7f||d<1e-5f){up=V(0,1,0);return V(x,0,z);}float R=1/k,a=d*k;float s=sinf(a),h=sinf(a*.5f);up=norm(V(s*x/d,cosf(a),s*z/d));return V(R*s*x/d,-2*R*h*h,R*s*z/d);}
static bool ground(V o,V d,float k,float&t){float A=k*.5f,B=k*dot(o,d)+d.y,C=k*dot(o,o)*.5f+o.y;if(A<1e-9f){if(B>=-1e-7f)return false;t=-C/B;return t>0;}float disc=B*B-4*A*C;if(disc<0||B>0)return false;t=2*C/(-B+sqrtf(disc));return t>0;}
// =============== additive splats ===========================================
struct Splat{int W,H;std::vector<V>b;const std::vector<float>*z;const CamB*c;float asp;
  bool proj(V p,float&x,float&y,float&w){V q=p-c->c.p;w=dot(q,c->c.f);if(w<1e-5f)return false;float k=c->c.mm/36/w;x=(dot(q,c->c.r)*k+.5f)*W;y=(-dot(q,c->c.u)*k/asp+.5f)*H;return true;}
  void add(int x,int y,V c_){if(x>=0&&y>=0&&x<W&&y<H){V&p=b[(size_t)y*W+x];p+=c_;}}
  void dot2(float x,float y,V c_){x-=.5f;y-=.5f;int X=(int)floorf(x),Y=(int)floorf(y);float u=x-X,v=y-Y;add(X,Y,c_*((1-u)*(1-v)));add(X+1,Y,c_*(u*(1-v)));add(X,Y+1,c_*((1-u)*v));add(X+1,Y+1,c_*(u*v));}
  void disc(float x,float y,float r,V c_,float zz){if(r<.8f){int X=x,Y=y;if(X<0||Y<0||X>=W||Y>=H||(z&&(*z)[(size_t)Y*W+X]<zz))return;dot2(x,y,c_);return;}int R=(int)(r+1);float n=1/(PI*r*r);for(int j=std::max(0,(int)y-R);j<=std::min(H-1,(int)y+R);j++)for(int i=std::max(0,(int)x-R);i<=std::min(W-1,(int)x+R);i++){float d=sqrtf((i+.5f-x)*(i+.5f-x)+(j+.5f-y)*(j+.5f-y));float a=clampf(r+.5f-d);if(a>0&&!(z&&(*z)[(size_t)j*W+i]<zz))b[(size_t)j*W+i]+=c_*(n*a*(.7f+.6f*d/r));}}
  void line(float x0,float y0,float x1,float y1,V c0,V c1){float dx=x1-x0,dy=y1-y0;float L=std::max(fabsf(dx),fabsf(dy));if((x0<-20&&x1<-20)||(y0<-20&&y1<-20)||(x0>W+20&&x1>W+20)||(y0>H+20&&y1>H+20)||L>6000)return;int n=std::max(1,(int)ceilf(L));for(int i=0;i<n;i++){float u=(i+.5f)/n;dot2(x0+dx*u,y0+dy*u,lerp(c0,c1,u)*(L/n));}}};
// =============== space ======================================================
static float galS(float f){return expf(keys({{628,logf(.030f)},{648,logf(.10f)},{668,logf(.55f)},{688,logf(1.75f)},{704,logf(2.35f)},{720,logf(2.55f)}},f));}
static const float STAR_R=.60f,STAR_A=3.02f;
static V galP(float r,float a,float h){return V(r*cosf(a),h,r*sinf(a));}
static CamB camG(float f){CamB B;float d=galS(f);V st=galP(STAR_R,STAR_A,0);float el=keys({{628,.35f},{668,.62f},{700,.86f},{720,.90f}},f),az=keys({{628,1.2f},{668,.75f},{720,.45f}},f);V e(sinf(az)*cosf(el),sinf(el),-cosf(az)*cosf(el));V tg=lerp(st,V(0),sstep(652,690,f));V p=lerp(st,V(0),sstep(640,686,f))+e*d;camLook(B.c,p,tg,-keys({{600,0},{640,.25f},{720,.42f}},f));B.c.mm=35;B.D=d;return B;}
static void galaxy(Splat&S,float f,float gain){static struct St{float r0,arm,w,ph,len,br;int c;}*G=nullptr;const int N=15000;if(!G){G=new St[N];Rng R(555);for(int i=0;i<N;i++){float q=R.f();G[i].r0=.035f+.95f*powf(q,.85f);G[i].arm=(R.next()%2)*PI+(R.f()<.22f?PI*.5f:0);float sp=.11f+.10f*(1-q);G[i].w=R.g()*sp*(R.f()<.25f?2.6f:1);G[i].ph=R.f()*100;G[i].len=R.r(.25f,1.05f);G[i].br=powf(R.f(),5.f)*6.5f+.12f;G[i].c=R.next()%100;}}
  float t=(f-640)/24;const float P=2.35f;std::vector<std::vector<V>>loc(omp_get_max_threads());
  #pragma omp parallel
  {Splat L=S;L.b.assign(S.b.size(),V(0));
   #pragma omp for schedule(dynamic,256)
   for(int i=0;i<N;i++){auto&g=G[i];int M=34;float px=0,py=0;V pc;bool pv=false;for(int j=0;j<=M;j++){float s=j/(float)M;float r=g.r0*expf(g.len*(s-.5f)*.62f);float a=g.arm+P*logf(r/.05f)+g.w*(1+.3f*sinf(s*5+g.ph))/(.35f+r)*.55f+.10f*n1(s*3.1f+g.ph,2)/(.3f+r)+t*.10f/(.25f+r);float h=(.018f+.05f*expf(-r*r*30))*n1(s*2.3f+g.ph,3)+.012f*n1(s*7+g.ph,4);V p=galP(r*(1+.035f*n1(s*4+g.ph,5)),a,h);float x,y,w;bool v=L.proj(p,x,y,w);
      float env=sinf(PI*s);V c=lerp(V(1.f,.52f,.36f),V(.80f,.10f,.62f),sstep(.05f,.26f,r));c=lerp(c,g.c<52?V(.16f,.12f,1.f):g.c<76?V(.02f,.55f,.85f):g.c<94?V(.75f,.05f,.75f):V(.15f,.9f,.45f),sstep(.16f,.52f,r));
      c=c*(env*g.br*(1.15f-.75f*clampf(r))*(.75f+.5f*sinf(s*9+g.ph-t*3)));float fade=v?sstep(.004f,.05f,w):0;c=c*(fade*gain*std::min(.55f,.36f+.10f/std::max(w,.5f))*sstep(.02f,.45f,w));if(j&&v&&pv)L.line(px,py,x,y,pc,c);px=x;py=y;pc=c;pv=v;}}
   #pragma omp critical
   for(size_t i=0;i<S.b.size();i++)S.b[i]+=L.b[i];}
}
static V nebula(V d,float f){float zm=keys({{618,0},{636,1.1f},{654,3.0f},{672,4.8f},{690,5.6f},{720,5.9f}},f);V s(0);float x=d.x/(.35f+fabsf(d.z)),y=d.y/(.35f+fabsf(d.z));float sum=0,n2=0;for(int k=0;k<5;k++){float lv=fractf((k+zm)/5.f)*5;float w=sinf(PI*lv/5);w*=w;float sc=.55f*expf(lv*.75f)*1.f;V q(x*sc+k*13.1f,y*sc+k*7.7f,k*3.3f+f*.004f);float wx=fbm(q+V(4.1f),3),wy=fbm(q+V(9.7f),3);float v=fbm(q+V(wx*1.7f,wy*1.7f,0),5);sum+=w*sstep(.44f,.80f,v);n2+=w*expf(-powf(fabsf(v-.52f)*13,1.1f));}
  sum=powf(sum*.55f,1.9f);return V(.16f,.018f,.80f)*(sum*.30f)+V(.80f,.03f,.50f)*(n2*sum*.30f)+V(.03f,.08f,.50f)*(n2*.018f);}
static V sky(V d,float f,V o,float k,float arc,float spc,Rng&R){V c(0);float h=std::max(0.f,d.y);
  c+=V(.075f,.006f,.085f)*(.22f*expf(-h*11)*(1-arc));c+=V(.006f,.030f,.055f)*(expf(-h*5)*arc*(1-spc));
  return c;}
static V aurora(V o,V d,float T,float k,float f,float amt,Rng&R){k=std::max(k,.0021f);if(amt<=0)return V(0);float lo=keys({{520,50},{555,74},{590,112}},f),hi=lo+85;V c(0);
  auto shell=[&](float H,float&t0,float&t1){float R_=k>1e-7f?1/k:1e7f;V q=o+V(0,R_,0);double b=(double)q.x*d.x+(double)q.y*d.y+(double)q.z*d.z,cc=((double)o.x*o.x+(double)o.z*o.z+(double)o.y*o.y+2.0*R_*o.y)-(2.0*R_*H+(double)H*H);double D=b*b-cc;if(D<0){t0=1;t1=0;return;}double s=sqrt(D);t0=-b-s;t1=-b+s;};
  float a0,a1,b0,b1;shell(hi,a0,a1);if(a0>a1||a1<0)return c;shell(lo,b0,b1);float sg[2][2];int ns=0;auto put=[&](float x,float y){x=std::max(0.f,x);y=std::min(y,T);y=std::min(y,x+2200);if(y>x){sg[ns][0]=x;sg[ns][1]=y;ns++;}};
  if(b0<b1){put(a0,b0);put(b1,a1);}else put(a0,a1);float tb=bassMove(f);const int N=14;
  for(int q=0;q<ns;q++){float t0=sg[q][0],t1=sg[q][1],dt=(t1-t0)/N;for(int i=0;i<N;i++){float t=t0+(i+R.f())*dt;V P=o+d*t;float fx,fz,al;V n;flat(P,k,fx,fz,n,al);float hh=clampf((al-lo)/(hi-lo));float wob=6*sinf(tb*2*PI*.25f+fx*.03f)+3*sinf(tb*2*PI*.5f+fz*.05f);float u=fx*.012f+wob*.004f,v=(fz+wob)*.012f;float w=fbm(V(u*.9f,v*.9f,f*.0035f),3);float r=fabsf(fractf(w*3.2f+v*.55f+.25f*sinf(u*1.3f))-.5f)*2;float cur=expf(-powf((1-r)*8.5f,1.2f))*sstep(.30f,.62f,fbm(V(u*.8f+5,v*.8f,f*.004f+3),3));hh=clampf((al-lo-16*vnoise(fx*.02f,fz*.02f))/(hi-lo));float ray=.55f+.75f*vnoise(fx*.16f+wob*.05f,fz*.16f);float ve=expf(-hh*2.6f)*sstep(0,.05f,hh);c+=auroraCol(hh)*(cur*ray*ve*dt*expf(-t*.0011f)*.6f);}}
  return c*(.052f*amt);}
static V iceGround(float x,float z,float D,float f,V&N,float&spec){ // frozen sea, cracks stay fine as we pull back
  float lv=clampf(logf(std::max(D,8.f)/16)/logf(4.f),0,3.999f);float wx=x+2.2f*n1(x*.21f,3)*1.f+1.5f*(fbm(V(x*.13f,z*.13f,3),3)-.5f)*4,wz=z+1.5f*(fbm(V(x*.13f,z*.13f,8),3)-.5f)*4;V c(0);float g=0,dk=1;int l0=(int)lv;for(int q=0;q<3;q++){int l=l0+q-1;float w=q==0?1-(lv-l0):q==2?(lv-l0):1;if(l<-1)continue;float S=5.5f*powf(4.f,l);float id;float e=voro(wx/S+l*7.1f,wz/S+l*3.7f,id)*S;float wd=S*.012f;float wide=S*.075f;float a=expf(-powf(e/wd,1.2f));float b=expf(-e/wide);g+=w*(a*1.0f+b*.16f);dk*=1-w*.10f*(id-.5f)*2;}
  float sn=fbm(V(x*.05f,z*.05f,1),4),s2=fbm(V(x*.55f/(1+D*.02f),z*.55f/(1+D*.02f),6),4);V base=lerp(V(.004f,.020f,.045f),V(.030f,.085f,.15f),sstep(.45f,.72f,sn*.6f+s2*.4f))*dk;float pul=.80f+.25f*sinf(sqrtf(x*x+z*z)*.05f-(f-520)/10.f*PI*.5f);
  spec=lerp(1.f,.25f,sstep(.45f,.72f,sn));N=norm(N+V(s2-.5f,0,fbm(V(z*.5f,x*.5f,2),2)-.5f)*.10f);return base+V(.02f,.85f,.78f)*(g*pul*.62f);}
struct FrB{RTCScene s;float f,k,D,rf,arc,spc,K;BM hero;std::vector<int>map;std::vector<float>mor;CamB C[5];V sun;V ringN;float Rp;};
static float SHB=.42f;
static V shadeB(const FrB&F,V o,V d,float tn,Rng&R,int depth,float&T,bool&hitSky);
static V glowAt(const FrB&F,float x,float z){return wave(fieldPh(x,z,F.f));}
static V ring(const FrB&F,V o,V d,float T,float&al){al=0;if(F.k<.0025f)return V(0);float vis=sstep(.0028f,.0072f,F.k);V c(0,-1/F.k,0);float dn=dot(d,F.ringN);if(fabsf(dn)<1e-5f)return V(0);float t=dot(c-o,F.ringN)/dn;if(t<=0||t>T)return V(0);V P=o+d*t-c;float r=len(P)*F.k; // in planet radii
  if(r<1.42f||r>3.0f)return V(0);float x=(r-1.42f)*46;float band=0;float px=t*.0006f*F.k*46/std::max(.05f,fabsf(dn));for(int q=0;q<5;q++){float fr=powf(2.3f,q);float w=clampf(1.4f-px*fr*1.6f);band+=(vnoise(x*fr+q*31,.5f)-.5f)*w*(q==0?1.2f:.62f);}
  float gap=sstep(1.42f,1.50f,r)*(1-sstep(2.75f,3.0f,r))*(1-.93f*expf(-powf((r-2.12f)/.045f,2)));float a=clampf(.34f+band*1.15f)*gap;V sh=P;float ds=dot(sh,F.sun);float per=len(sh-F.sun*ds)*F.k;float lit=ds<0&&per<1?.06f:1;float fs=powf(clampf(dot(d,F.sun)*.5f+.5f),6);V col=lerp(V(.40f,.30f,.85f),V(.95f,.42f,.22f),sstep(1.6f,2.7f,r+band*.3f));al=clampf(a*.9f)*vis;return col*(a*lit*vis*(.55f+1.6f*fs));}
static V shadeB(const FrB&F,V o,V d,float tn,Rng&R,int depth,float&T,bool&hs){Hit h=trace(F.s,o,d,tn,1e6f,0);float tg;bool g=ground(o,d,F.k,tg)&&tg>tn;hs=false;V c(0);T=1e6f;V N;V P;float fx,fz,al;
  bool useG=g&&(!h.ok||tg<h.t);
  if(!h.ok&&!g){hs=true;c=sky(d,F.f,o,F.k,F.arc,F.spc,R);}
  else if(useG){T=tg;P=o+d*tg;flat(P,F.k,fx,fz,N,al);float dc=sqrtf(fx*fx+fz*fz);float fr=0;if(F.rf>0){float fd=frostD(fx,fz);fr=sstep(0,.16f*F.rf+.5f,F.rf-fd);}float refl=.5f;V Ns=N;
    V m(0);if(fr<1){float gi=fbm(V(fx*1.7f,fz*1.7f,2),4);float fade=clampf(1-tg*.012f);V gl=glowAt(F,fx,fz);
       float cx=roundf(fx/4.7f);float dx=(fx-cx*4.7f);float cz=roundf((fz-(((int)cx)&1?2.05f:0))/4.1f)*4.1f+(((int)cx)&1?2.05f:0);float r=sqrtf(dx*dx+(fz-cz)*(fz-cz));float occ=lerp(1.f,.35f,expf(-r*r*1.1f));
       float lit=(.55f*expf(-powf((r-1.7f)/1.1f,2))+.22f)*occ;m=gl*(V(.055f,.05f,.06f)*(.4f+1.1f*gi))*(lit*1.2f*(.82f+.3f*F.K));
       float v1=fabsf(fbm(V(fx*1.1f,fz*1.1f,5),4)-.5f),v2=fabsf(fbm(V(fx*3.1f,fz*3.1f,9),3)-.5f);float vein=expf(-v1*110)*.8f+expf(-v2*70)*.35f;m+=wave(fieldPh(fx,fz,F.f)+.25f)*(vein*fade*.40f*expf(-r*.7f));
       Ns=norm(N+V(gi-.5f,0,fbm(V(fz*1.7f,fx*1.7f,7),3)-.5f)*.55f);refl=.55f*sstep(.42f,.62f,fbm(V(fx*.4f,fz*.4f,12),3))+.10f;}
    {float ed=sstep(340,420,dc);float far=expf(-dc/1100);m=lerp(m,glowAt(F,fx,fz)*(.075f+.07f*vnoise(fx*.2f,fz*.22f))*far,ed);refl*=1-ed;}
    if(fr>0){V Ni=N;float sp;V ic=iceGround(fx,fz,F.D,F.f,Ni,sp);float ndl=std::max(0.f,dot(Ni,F.sun));ic+=V(.06f,.12f,.24f)*(ndl*.55f*F.spc*(.5f+sp));float edge=fr*(1-fr)*4;ic+=V(.10f,.45f,.70f)*(edge*.10f);m=lerp(m,ic,fr);Ns=norm(lerp(Ns,Ni,fr));refl=lerp(refl,sp,fr);}
    c=m;if(depth==0&&tg<1200){float cv=std::max(0.f,-dot(Ns,d));float Fr=(.04f+.96f*powf(1-cv,5))*refl;if(Fr>.012f){V r=norm(d-Ns*(2*dot(Ns,d)));if(dot(r,N)<.01f)r=norm(r+N*(.02f-dot(r,N)));float t2;bool s2;V q=shadeB(F,P+N*.004f,r,.001f,R,1,t2,s2);q+=aurora(P,r,t2,F.k,F.f,F.arc*(1-F.spc),R);c+=q*Fr;}}}
  else{T=h.t;P=o+d*h.t;if(h.g==1){ // roots
      int k=RTK[h.p];float s=RTS[RTI[h.p]]+h.u*.25f;N=normS(h.ng);if(dot(N,d)>0)N=-N;float fr=sstep(0,.3f,F.rf-sqrtf(P.x*P.x+P.z*P.z));float fz0=1-fabsf(dot(N,d));float x=fractf(s/lerp(7.f,3.4f,h1(k,3))+h1(k,1)*7-(F.f-400)*.060f*(h1(k,2)>.5f?1:-1));float pu=expf(-powf((x-.5f)/.15f,2));float ph=.02f+h1(k,8)*.30f+P.y*.12f-(F.f-400)/24*.33f+.03f*F.f*0;V w=lerp(SOD*.75f,wave(ph),sstep(400.5f,406,F.f+h1(k,6)*3-1.5f));float nf=lerp(.30f+.70f*sstep(.20f,.80f,h.t/F.C[0].c.focus),1.f,sstep(403,408,F.f));
      {float e0=1-sstep(408,420,F.f);c=w*(lerp(.018f,.004f,e0)+lerp(.75f,1.25f,e0)*powf(fz0,lerp(2.6f,4.2f,e0))+pu*(lerp(.9f,.05f,e0)+2.4f*powf(fz0,lerp(1.5f,2.6f,e0))));}c=c*(.62f+.72f*F.K)*(h1(k,5)<.75f?1.f:.2f)*nf*lerp(1.f,.10f,sstep(414,438,F.f));V hf=norm(V(.4f,.8f,-.4f)-d);c+=(w+V(.3f))*(powf(std::max(0.f,dot(N,hf)),80)*.35f*nf);c=lerp(c,V(.05f,.45f,.62f)*(.25f+fz0),fr);}
    else{const BM*M;float seed=.13f;float m;float ox,oz,sc=1;bool isH=h.inst==RTC_INVALID_GEOMETRY_ID;if(isH){M=&F.hero;m=F.mor[0];ox=oz=0;unsigned a=M->t[h.p*3],b=M->t[h.p*3+1],e=M->t[h.p*3+2];N=M->n[a]*(1-h.u-h.v)+M->n[b]*h.u+M->n[e]*h.v;}
      else{int q=F.map[h.ip];const Inst&I=IN[q];m=F.mor[q+1];M=&MB[I.var][(int)lrintf(m*NLV)];seed=I.seed;ox=I.x;oz=I.z;sc=I.s;unsigned a=M->t[h.p*3],b=M->t[h.p*3+1],e=M->t[h.p*3+2];V nl=M->n[a]*(1-h.u-h.v)+M->n[b]*h.u+M->n[e]*h.v;V up;bend(I.x,I.z,F.k,up);V tx=norm(cross(up,V(0,0,1)));V tz=cross(tx,up);M3 B;B.c[0]=tx;B.c[1]=up;B.c[2]=tz;N=norm(mul(B,mul(rotY(I.ry),nl)));}
      V Ng=normS(h.ng);if(dot(Ng,d)>0)Ng=-Ng;N=norm(N);if(dot(N,d)>.0f)N=-N;
      int cell=h.p/2;int nu=M->nu;float iu=cell%nu,ju=cell/nu;float bu,bv;if(h.p&1){bu=h.u;bv=h.u+h.v;}else{bu=h.u+h.v;bv=h.v;}float th=2*PI*(iu+bu)/nu;float jf=(ju+bv)/(M->nj/(float)(J0+J1+J2+J3));
      float ph=fieldPh(ox,oz,F.f)+seed*.05f;float lod=clampf(T*.019f-.25f,0,1.4f);V mu(0);float fzr=1-std::max(0.f,-dot(N,d));float amp=(.60f+.72f*F.K);
      if(m<1){ // living mushroom
        if(jf<=J0){float y=jf/J0;float fib=.7f+.5f*vnoise(th*14,y*5+seed*9);V w=wave(ph+.16f+.10f*y);mu=w*((.02f+.30f*powf(y,3)+.10f*expf(-y*7))*fib)+w*(.40f*powf(fzr,3));}
        else if(jf<=J0+J1){float s=(jf-J0)/J1;float gl=gillf(th,96);float tip=powf(gl,1.5f);V w=wave(ph+.10f+.30f*s-.0f);V w2=wave(ph+.45f+.2f*s);float run=.55f+.45f*sinf(s*14-(F.f-400)/10.f*PI+th*0);float lodg=clampf(T*.05f);mu=lerp(w*(.03f+1.25f*powf(1-gl,3.0f))+w2*(powf(tip,3)*.40f*run),w*.32f,lodg*.8f)*(.45f+.9f*(1-s)*(1-s));}
        else{float s=clampf((jf-J0-J1-J2)/J3);float u=cosf(s*PI*.5f);if(jf<J0+J1+J2)u=1;mu=capGlow(u,th,F.f,F.D,seed,ph,lod)*(.80f);mu+=wave(ph+.12f)*(powf(fzr,4)*.45f+.75f*sstep(.93f,1.f,u)*(.4f+.6f*powf(.5f+.5f*sinf(th*34),2)));float wart=sstep(.60f,.66f,vnoise(u*cosf(th)*4.5f+seed*50,u*sinf(th)*4.5f));{float wr=sstep(.60f,.63f,vnoise(u*cosf(th)*4.5f+seed*50,u*sinf(th)*4.5f))-sstep(.64f,.70f,vnoise(u*cosf(th)*4.5f+seed*50,u*sinf(th)*4.5f));mu=lerp(mu,V(.006f,.004f,.010f),wart*.85f)+wave(ph+.52f)*(wr*1.3f*(1-lod*.5f));}}
        mu*=amp;V l(.35f,.85f,-.35f);V hf=norm(norm(l)-d);mu+=V(.75f,.8f,1.f)*(powf(std::max(0.f,dot(N,hf)),90)*.35f);}
      float pdist=isH||F.rf<=0?sqrtf(P.x*P.x+P.z*P.z):frostD(P.x,P.z);float fr=isH?sstep(0,.10f+.10f*F.rf,F.rf-pdist-.25f*fbm(V(P.x*4,P.y*4,P.z*4),3)):sstep(0,.05f*F.rf+.4f,F.rf-pdist);fr=std::max(fr,m);
      V ic(0);if(fr>0){V Ni=norm(lerp(N,Ng,.75f*m));V q=P*1.3f;float ck=fabsf(fbm(q,4)-.5f);float vein=expf(-ck*60);float dep=fbm(P*.55f+d*1.7f,3);float hgt=clampf(jf/(float)(J0+J1+J2+J3));float f2=1-std::max(0.f,-dot(Ni,d));
        ic=lerp(V(.001f,.010f,.036f),V(.010f,.085f,.24f),sstep(.38f,.72f,dep))*(.25f+.9f*hgt*hgt)+V(.015f,.34f,.62f)*(vein*.13f)+V(.02f,.62f,.72f)*(.16f*expf(-hgt*10))+V(.10f,.30f,.62f)*(.30f*powf(hgt,4))+V(.16f,.50f,.95f)*(powf(f2,4)*.30f);{float fc=.5f+.5f*dot(Ng,norm(V(.8f,.2f,-.5f)));ic=ic*(.35f+1.3f*fc*fc);}
        ic+=V(.30f,.46f,.75f)*(std::max(0.f,dot(Ni,F.sun))*F.spc*.55f);V hf=norm(norm(V(-.3f,.8f,.5f))-d);ic+=V(.5f,1.f,.85f)*(powf(std::max(0.f,dot(Ni,hf)),50)*.6f);
        ic+=V(.12f,.42f,.62f)*(fr*(1-fr)*4*.22f);if(fr<1){float cr=sstep(.42f,.56f,fbm(V(P.x*9,P.y*9,P.z*9),4)+fr-.5f);ic=lerp(mu,ic,cr);}N=norm(lerp(N,Ni,fr));}
      c=lerp(mu,ic,sstep(0,.35f,fr))*sstep(400.5f,407,F.f);
      if(depth==0&&T<160){float cv=std::max(0.f,-dot(N,d));float Fr=(.045f+.95f*powf(1-cv,5))*lerp(.65f,1.f,fr);if(Fr>.02f){V r=norm(d-N*(2*dot(N,d)));float t2;bool s2;V q=shadeB(F,P+Ng*.004f,r,.002f,R,1,t2,s2);q+=aurora(P,r,t2,F.k,F.f,F.arc*(1-F.spc),R);c+=q*Fr;}}}}
  // coloured mist hugging the farm, cold air over the sea
  if(F.spc<1){float Tm=std::min(T,900.f);float den=(1-F.spc)*lerp(.040f/(1+F.D*.055f),.0050f/(1+F.D*.012f),F.arc);float hh=std::max(.5f,o.y+d.y*Tm*.5f);den*=expf(-hh*lerp(.10f,.012f,F.arc));float a=1-expf(-den*Tm);V Q=o+d*std::min(Tm*.6f,120.f);V mc=lerp(V(.017f,.0015f,.021f)*(.85f+.2f*F.K)+glowAt(F,Q.x*.5f,Q.z*.5f)*.012f,V(.0015f,.010f,.022f),F.arc);c=lerp(c,mc,a);}
  return c;}
static void renderB(float f,int W_,int H_,int spp,Img&I){SHB=f<440?lerp(.10f,.42f,sstep(404,430,f)):.42f;FrB F;F.f=f;F.k=kappa(f+SHB/2);F.D=camD(f);F.rf=frostR(f);F.arc=sstep(522,560,f);F.spc=sstep(592,620,f);F.K=kick(f)*(1-.85f*sstep(520,545,f));F.sun=norm(V(-.75f,.50f,.25f));F.Rp=F.k>0?1/F.k:1e9;
  for(int q=0;q<5;q++)F.C[q]=camB(f+SHB*q/4.f);{ // ring plane: the camera crosses it on the way out
    V n=norm(V(.45f,.80f,.40f));V e=camB(615).c.p-V(0,-1/kappa(615),0);e=norm(e);n=norm(n-e*dot(n,e));F.ringN=n;}
  bool planet=f<664;float bump=1+.14f*F.K;F.s=rtcNewScene(DEV);std::vector<unsigned>mapv;
  if(planet){F.mor.assign(IN.size()+1,0);auto mor=[&](float d){return F.rf<=0?0.f:clampf((F.rf-d-1.2f)/(1.8f+.20f*F.rf));};F.mor[0]=mor(1.2f);int hu=f<560?384:192;F.hero=makeM(hu,f<560?3:2,F.mor[0],0,F.mor[0]<.7f);for(auto&v:F.hero.v){float y=v.y;v.x*=1+(bump-1)*.8f*sstep(1.5f,2.5f,y);v.z*=1+(bump-1)*.8f*sstep(1.5f,2.5f,y);v.y*=1+(bump-1)*.35f;}
    attach(F.s,triGeom({F.hero.v},F.hero.t),0);if(F.D<60&&F.mor[0]<.98f){RTCGeometry g=curveGeom({RTV},RTI,1);attach(F.s,g,1);}
    static std::vector<RTCScene>all;if(all.empty())for(int v=0;v<NVAR;v++)for(int l=0;l<=NLV;l++)all.push_back(MS[v][l]);std::vector<float>tr;std::vector<unsigned>ix;
    for(size_t q=0;q<IN.size();q++){const Inst&n=IN[q];float d=sqrtf(n.x*n.x+n.z*n.z);float m=F.rf<=0?0:mor(frostD(n.x,n.z)*expf(.35f*(fractf(n.seed*57.1f)-.5f)));F.mor[q+1]=m;float s=n.s*(1+(bump-1)*(1-m));float keep=1;if(m>.0f){float lim=62+45*n.seed;if(d>lim&&fractf(n.seed*37.7f)>.035f)keep=1-sstep(.10f,.8f,m);if(d<=lim&&fractf(n.seed*91.3f)>.62f)keep=1-sstep(.2f,.9f,m)*.72f;}if(keep<.02f)continue;if(m>0)s*=lerp(1.f,.75f+.9f*fractf(n.seed*17.3f),m)*keep;if(F.D>150&&s<.05f)continue;
      V up;V p=bend(n.x,n.z,F.k,up);V tx=norm(cross(up,V(0,0,1)));V tz=cross(tx,up);M3 B;B.c[0]=tx;B.c[1]=up;B.c[2]=tz;M3 L=mul(B,mul(mul(rotX(n.tx),rotZ(n.tz)),rotY(n.ry)));for(int c=0;c<3;c++){tr.push_back(L.c[c].x*s);tr.push_back(L.c[c].y*s);tr.push_back(L.c[c].z*s);}tr.push_back(p.x);tr.push_back(p.y);tr.push_back(p.z);ix.push_back(n.var*(NLV+1)+(int)lrintf(m*NLV));F.map.push_back(q);}
    if(!ix.empty()){RTCGeometry g=rtcNewGeometry(DEV,RTC_GEOMETRY_TYPE_INSTANCE_ARRAY);rtcSetGeometryInstancedScenes(g,all.data(),all.size());memcpy(rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_INDEX,0,RTC_FORMAT_UINT,4,ix.size()),ix.data(),4*ix.size());memcpy(rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_TRANSFORM,0,RTC_FORMAT_FLOAT3X4_COLUMN_MAJOR,48,ix.size()),tr.data(),4*tr.size());rtcCommitGeometry(g);attach(F.s,g,2);}}
  rtcCommitScene(F.s);float asp=H_/(float)W_;float neb=sstep(600,640,f)*(1-.80f*sstep(664,692,f));CamB G=camG(f);float pf=1-sstep(652,663,f);
  #pragma omp parallel for schedule(dynamic,4)
  for(int y=0;y<H_;y++)for(int x=0;x<W_;x++){V L(0);float zs=0;Rng R(((uint64_t)(int)(f*8)*73856093ull)^((uint64_t)y*19349663ull)^((uint64_t)x*83492791ull));
    for(int s=0;s<spp;s++){float tm=(s+R.f())/spp*4;int k=std::min(3,(int)tm);float u=tm-k;const Cam&A=F.C[k].c,&B=F.C[k+1].c;Cam c;c.p=lerp(A.p,B.p,u);c.f=norm(lerp(A.f,B.f,u));c.r=norm(lerp(A.r,B.r,u));c.u=norm(lerp(A.u,B.u,u));c.mm=lerp(A.mm,B.mm,u);c.focus=lerp(A.focus,B.focus,u);c.ap=A.ap;
      float jx=fractf((s+.5f)*.7548777f+R.f()/spp),jy=fractf((s+.5f)*.5698403f+R.f()/spp);float sx=((x+jx)/W_-.5f)*36/c.mm,sy=-((y+jy)/H_-.5f)*36*asp/c.mm;V d=norm(c.f+c.r*sx+c.u*sy);V o=c.p;if(c.ap>0){V fp=c.p+d*(c.focus/std::max(.2f,dot(d,c.f)));float ra=c.ap*sqrtf(R.f()),aa=2*PI*R.f();o=c.p+c.r*(ra*cosf(aa))+c.u*(ra*sinf(aa));d=norm(fp-o);}
      V col(0);float T=1e6f;bool hs=true;if(planet&&pf>0){V dd=d;col=shadeB(F,o,d,F.D*lerp(.30f,.015f,sstep(402,409,f)),R,0,T,hs);if(F.arc>0)col+=aurora(o,d,hs?1e6f:T,F.k,f,F.arc*(1-sstep(588,618,f)),R);col=col*pf;if(f<409){float k_=sstep(401.5f,408,f);col=col*lerp(1-.90f*sstep(1.3f,3.0f,T/F.D),1.f,k_);}if(hs)T=1e6f;
        if(F.spc>0&&F.k>0){ // atmosphere rim
          V cc=V(0,-1/F.k,0)-o;float tc=dot(cc,d);float b=len(cc-d*tc)*F.k;if(tc>0){float rim=b>1?expf(-(b-1)*26):powf(clampf(b),14)*.55f;float lit=.25f+.75f*clampf(dot(norm(o+d*tc+V(0,1/F.k,0)),F.sun)*.6f+.5f);col+=V(.04f,.34f,.75f)*(rim*lit*F.spc*.75f*pf);}float al;V rg=ring(F,o,d,hs?1e6f:T,al);col=lerp(col,rg,al*pf)+rg*.25f*pf;if(al>.2f)hs=false;}}
      if((hs||pf<1)&&neb>0){float nw=hs?1.f:1-pf;float jj=0;(void)jj;if(s<2||spp<3)col+=nebula(norm(d+V(0,0,0)),f)*(nw*neb*(float)spp/std::min(spp,2));}
      L+=col;zs+=hs?1e6f:T;}
    I.c[y*W_+x]=L/spp;I.d[y*W_+x]=zs/spp;}
  // ---- additive layers
  Splat S;S.W=W_;S.H=H_;S.asp=asp;S.b.assign(I.c.size(),V(0));S.z=&I.d;float px=W_/1920.f;
  if(f<600){ // spores drifting up, wrapped in a box around the camera, bokeh by distance
    float a=1-sstep(520,560,f);float box=clampf(F.D*1.6f,3.f,60.f);static float bx0=0;(void)bx0;int lv0=(int)floorf(log2f(box));for(int lv=lv0;lv<=lv0+1;lv++){float w=lv==lv0?1-(log2f(box)-lv0):log2f(box)-lv0;float Bx=powf(2.f,lv)*1.5f;for(int i=0;i<2600;i++){Rng R(i*31+lv*977+11);float t=(f-400)/24;V q(R.f()*Bx+.25f*Bx*.1f*sinf(t*1.1f+i),R.f()*Bx+t*(.25f+.5f*R.f())*(.6f+.05f*Bx),R.f()*Bx+.02f*Bx*cosf(t*.9f+i));float bri=R.f();float siz=R.r(.5f,1.4f);for(int kk=0;kk<2;kk++){S.c=&F.C[kk*4];V cp=S.c->c.p;V p;p.x=cp.x+(fractf((q.x-cp.x)/Bx+.5f)-.5f)*Bx;p.y=fractf(q.y/Bx)*Bx;p.z=cp.z+(fractf((q.z-cp.z)/Bx+.5f)-.5f)*Bx;float x,y,z;if(p.y<.02f||!S.proj(p,x,y,z)||z<Bx*.02f)continue;float edge=1-sstep(.36f,.5f,std::max(fabsf(p.x-cp.x),fabsf(p.z-cp.z))/Bx);edge*=1-sstep(.75f,1.f,p.y/Bx);float r=siz*.0011f*Bx/z*W_*.5f*S.c->c.mm/24+fabsf(1/z-1/F.C[0].c.focus)*F.C[0].c.focus*.0035f*W_*S.c->c.mm/36;float e=siz*siz*powf(.0022f*Bx/z*W_,2)*S.c->c.mm/24;V wc=wave(fieldPh(p.x,p.z,f)+.12f);r*=.45f;S.disc(x,y,std::min(r,8.f*px),(wc*.9f+V(.05f))*(e*bri*a*w*edge*.30f),z);}}}
    if(F.arc>0){ // ice dust
      float Bx=40;for(int i=0;i<2500;i++){Rng R(i*17+5);float t=(f-520)/24;V q(R.f()*Bx+t*14,R.f()*Bx-t*2,R.f()*Bx+t*5);S.c=&F.C[2];V cp=S.c->c.p;V p(cp.x+(fractf((q.x-cp.x)/Bx+.5f)-.5f)*Bx,cp.y+(fractf((q.y-cp.y)/Bx+.5f)-.5f)*Bx,cp.z+(fractf((q.z-cp.z)/Bx+.5f)-.5f)*Bx);float x,y,z;if(!S.proj(p,x,y,z)||z<1)continue;S.disc(x,y,std::max(.6f,14*px/z*3),V(.6f,.85f,1.f)*(F.arc*(1-F.spc)*R.f()*9*px*px*std::min(1.f,60/(z*z))),z);}}}
  if(f>540){ // stars: shells at every scale so the pull-back never stops
    float st=sstep(545,600,f);float zm=keys({{540,0},{600,.12f},{628,.7f},{650,2.2f},{672,3.7f},{700,4.5f},{720,4.7f}},f);for(int i=0;i<9000;i++){Rng R(i*7919+3);V d=norm(V(R.g(),R.g(),R.g()));float lv=fractf(R.f()+zm*.22f);float z0=d.z;(void)z0;float br=powf(R.f(),7)*3+.10f;int far=i%3;V p;if(far){p=d;}else{p=norm(d+F.C[0].c.f*(lv*1.4f));}
      const Cam&c=F.C[0].c;float w=dot(p,c.f);if(w<.05f)continue;float k=c.mm/36/w;float x=(dot(p,c.r)*k+.5f)*W_,y=(-dot(p,c.u)*k/asp+.5f)*H_;if(x<0||y<0||x>=W_||y>=H_)continue;if(I.d[(size_t)((int)y)*W_+(int)x]<9e5f)continue;V sc=lerp(V(1,.75f,.55f),V(.6f,.75f,1),R.f());float tw=.85f+.15f*sinf(f*.4f+i);float fd=far?1:sinf(PI*lv);float hz=F.spc<1?lerp(sstep(.0f,.35f,p.y),1.f,F.spc):1;S.disc(x,y,(.55f+.35f*br)*px,sc*(br*st*tw*fd*hz*1.1f*px*px),0);}}
  if(F.k>.0025f&&f<650){ // ring debris whipping past the lens
    float vis=sstep(.0028f,.0072f,F.k)*pf;V c0(0,-1/F.k,0);V a,b;basis(F.ringN,a,b);float R0=1/F.k;for(int i=0;i<26000;i++){Rng R(i*13+77);float r=R0*R.r(1.45f,2.95f),t=R.f()*2*PI+f*.0009f;V p=c0+(a*cosf(t)+b*sinf(t))*r+F.ringN*(R.g()*R0*.010f);float x[2],y[2],z[2];bool ok=true;for(int q=0;q<2;q++){S.c=&F.C[q*4];ok&=S.proj(p,x[q],y[q],z[q]);}if(!ok||z[0]<1.5f)continue;int X=x[0],Y=y[0];if(X<-300||Y<-300||X>W_+300||Y>H_+300)continue;if(X>=0&&Y>=0&&X<W_&&Y<H_&&I.d[(size_t)Y*W_+X]<z[0]*.98f)continue;float e=R.r(.3f,1.f)*std::min(60.f,powf(260*px/z[0],2))*vis;V cl=lerp(V(.55f,.45f,1.f),V(1,.55f,.3f),R.f());float L=std::max(1.f,hypotf(x[1]-x[0],y[1]-y[0]));S.line(x[0],y[0],x[1],y[1],cl*(e*.5f/L),cl*(e*.5f/L));}}
  if(f>=628){float gg=sstep(630,662,f);S.c=&G;int sub=f<690?2:1;for(int q=0;q<sub;q++){CamB g2=camG(f+q*.3f);S.c=&g2;galaxy(S,f,gg*.17f*px/sub*1.f*(1920.f/1920));}
    S.c=&G;float x,y,w;S.proj(V(0),x,y,w); // core glow
    float cr=.10f/std::max(w,.05f)*W_;if(gg>0)
    #pragma omp parallel for
    for(int j=0;j<H_;j++)for(int i=0;i<W_;i++){float r=hypotf(i-x,j-y)/cr;V c=V(1.f,.45f,.30f)*(.42f*expf(-r*r*5.f))+V(.8f,.10f,.50f)*(.10f/(1+r*r*2.6f));S.b[(size_t)j*W_+i]+=c*(gg*sstep(.6f,1.7f,G.D));}
    // the last star: sodium orange, same flicker as the lamp in shot 1
    V sp=galP(STAR_R,STAR_A,0);if(S.proj(sp,x,y,w)){float gx_=x,gy_=y,grow=1;if(f<676&&F.k>0){S.c=&F.C[2];float X,Y,w3;if(S.proj(V(0,-1/F.k,0),X,Y,w3)){float t=sstep(652,676,f);x=lerp(X,gx_,t);y=lerp(Y,gy_,t);float ap=(1/F.k)/w3*F.C[2].c.mm/36*W_/(6.5f*px);grow=lerp(std::max(1.f,ap*.9f),1.f,sstep(648,664,f));}S.c=&G;}float on=sstep(690,697,f);float ember=sstep(646,662,f)*(1-on);float fl=flick(f-680);float a=on*fl;V cc=V(1.f,.323f,.050f);float R0=6.5f*px*grow;
      for(int j=std::max(0,(int)(y-420*px));j<std::min(H_,(int)(y+420*px));j++)for(int i=std::max(0,(int)(x-420*px));i<std::min(W_,(int)(x+420*px));i++){float r=hypotf(i+.5f-x,j+.5f-y)/R0;float core=expf(-r*r*.7f);float halo=.030f/(1+r*r*.05f)*sstep(76,30,r);{float cut=1-on*expf(-r*r*.12f)*.92f;S.b[(size_t)j*W_+i]*=cut;I.c[(size_t)j*W_+i]*=cut;}S.b[(size_t)j*W_+i]+=(V(1.f,.24f,.020f)*(halo*13.f)+V(1,.20f,.006f)*(core*3.4f))*a+V(.7f,.75f,1)*(core*2.0f*ember/sqrtf(grow));}}
    // everything else dims so the star is the last thing alive
    float dim=1-.55f*sstep(694,714,f);if(dim<1){V sp2=sp;float X,Y,w2;S.proj(sp2,X,Y,w2);for(int j=0;j<H_;j++)for(int i=0;i<W_;i++){float r=hypotf(i-X,j-Y)/(260*px);float k=lerp(dim,1.f,expf(-r*r));S.b[(size_t)j*W_+i]*=k;I.c[(size_t)j*W_+i]*=k;}}}
  for(size_t i=0;i<I.c.size();i++)I.c[i]+=S.b[i];
  // the drop: light is already there on frame 400
  if(f<420){float hit=1+1.1f*expf(-(f-400)/4.5f);for(auto&c:I.c)c=c*hit;}
  rtcReleaseScene(F.s);}
