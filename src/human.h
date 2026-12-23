#pragma once
#include "common.h"
// ===================== world time (slow motion in shot 5) ==================
static float d5(float f){ // distance to the hair target, metres
  static const std::vector<Key>k={{312,logf(1.02f)},{320,logf(.62f)},{329,logf(.30f)},{340,logf(.125f)},{352,logf(.042f)},{365,logf(.0125f)},{378,logf(.0047f)},{390,logf(.0024f)}};
  return expf(keys(k,f));}
static std::vector<float> WT;
static float wrate(float f){float r=1;if(f>312){r=lerp(1,.17f,sstep(312,330,f));float d=d5(f);r*=clampf(d/.40f);}return r;}
static void initWT(){WT.resize(401*8+1);float w=0;for(size_t i=0;i<WT.size();i++){WT[i]=w;w+=wrate(i/8.f)/8;}}
static float W(float f){if(f<=0)return f;float x=std::min(f*8,(float)WT.size()-1.01f);int i=(int)x;return lerp(WT[i],WT[i+1],x-i);}
// ===================== footfalls ===========================================
struct Step{float t,z,x,L;int s;bool halt;};
static std::vector<Step> ST;
static float runF(float w){return sstep(236,252,w);} 
static float fastF(float w){return sstep(150,172,w);}
static float laneX(float z){return .25f*sinf(z*.21f+.4f)+.1f*sinf(z*.53f);}
static void initSteps(){float z=14.0f-.62f*5;int s=1;float t=-75;
  auto add=[&](float t,float L,bool h=false){z+=L;float wd=lerp(.075f,.05f,runF(t));ST.push_back({t,z,laneX(z)+s*wd,L,s,h});s=-s;};
  for(;t<=105;t+=15)add(t,.62f+.02f*sinf(t));
  add(120,.40f);add(127,.10f,true); // feet come together: silent half shuffle, she has stopped
  add(150,.50f);add(160,.66f);
  for(t=170;t<=240;t+=10)add(t,lerp(.82f,.95f,(t-170)/70));
  float L=1.04f;int q=0;static const float J[]={.00f,.05f,-.06f,.04f,-.30f,-.10f,.10f,-.03f,.06f,-.05f},X[]={.0f,.02f,-.025f,.01f,.055f,-.03f,.015f,-.02f,.02f,.0f};for(t=247.5;t<=460;t+=7.5f){float j=q<10?J[q]:0,x=q<10?X[q]:0;add(t,L+j);ST.back().x+=x*ST.back().s;L=std::min(1.29f,L+.065f);q++;} }
static float stum(float w){float x=(w-281.f)/4.2f;return expf(-x*x);} // the stumble
static float imp(float w);
struct Foot{V ank;float pitch;bool st;};
static const float AH=.085f;
// foot of side s at world-frame w
static float stanceLen(int i){ // frames the foot stays down
  if(ST[i].t==120)return 23.5f;float dt=ST[i+1].t-ST[i].t;float r=runF(ST[i].t+1);float k=lerp(lerp(1.20f,1.06f,fastF(ST[i].t)),.64f,r);if(ST[i].t>=228&&ST[i].t<=246)k=ST[i].t<235?.98f:.72f;if(ST[i].halt||ST[i].t==120)k=1.12f;return dt*k;}
static Foot pivot(const Step&p,float pitch){ // pitch>0 heel up about ball, <0 toe up about heel
  Foot F;F.pitch=pitch;F.st=true;V off;if(pitch>=0){M3 R=rotX(pitch);off=V(0,0,.12f)+mul(R,V(0,AH,-.12f));}else{M3 R=rotX(pitch);off=V(0,0,-.06f)+mul(R,V(0,AH,.06f));}
  F.ank=V(p.x,0,p.z)+off;return F;}
static Foot footAt(int s,float w){int i=0;int n=ST.size();int a=-1;for(i=0;i<n;i++)if(ST[i].s==s&&ST[i].t<=w)a=i;if(a<0)a=ST[0].s==s?0:1;if(a+2>=n)a-=2;
  const Step&p=ST[a],&q=ST[a+2];float r=runF(p.t+1);float sl=stanceLen(a);float u=(w-p.t)/sl;
  float land=lerp(-.30f,-.06f,r)*(p.halt||p.t==120?.4f:1);float off=lerp(lerp(.80f,.98f,fastF(p.t)),1.0f,r)*(p.halt?.55f:1);
  float h0=(p.halt||p.t==120)?.84f:.52f;auto stp=[&](float u){float pt;if(u<.16f)pt=land*(1-sstep(0,.16f,u));else pt=off*powf(clampf((u-h0)/(1-h0)),1.6f);return pivot(p,pt);};
  if(u<=1)return stp(u);
  float te=p.t+sl;float v=(w-te)/(q.t-te);float r2=runF(q.t+1);float land2=lerp(-.30f,-.06f,r2)*(q.halt||q.t==120?.4f:1);
  Foot A=pivot(p,off),B=pivot(q,land2);Foot F;F.st=false;
  float z=v-sinf(2*PI*v)/(2*PI)*.75f;float R=lerp(r,r2,v);
  F.ank=lerp(A.ank,B.ank,z);float d=len(B.ank-A.ank);
  F.ank.y+=lerp(.055f,.30f,R)*sinf(PI*powf(v,.8f))*clampf(d/.5f)*(1-.25f*v);
  F.ank.y+=lerp(.0f,.0f,R);
  float mid=lerp(.55f,1.5f,R);F.pitch=v<.35f?lerp(off,mid,sstep(0,.35f,v)):lerp(mid,land2,sstep(.35f,1,v));return F;}
// ===================== pelvis tables =======================================
static const int WS=4;static const int W0=-60,W1=352;static const int NW=(W1-W0)*WS+1; // sim samples
static std::vector<float> PZ,PH,PX;
static int curStep(float w){int a=0;for(size_t i=0;i<ST.size();i++)if(ST[i].t<=w)a=i;return a;}
static void gauss(std::vector<float>&v,float sg){int R=(int)(sg*3+1);std::vector<float>o(v.size());int n=v.size();for(int i=0;i<n;i++){float s=0,ws=0;for(int j=-R;j<=R;j++){int k=std::min(n-1,std::max(0,i+j));float g=expf(-.5f*j*j/(sg*sg));s+=g*v[k];ws+=g;}o[i]=s/ws;}v=o;}
static void initPelvis(){PZ.resize(NW);PH.resize(NW);PX.resize(NW);
  std::vector<Key>k;for(auto&s:ST){float b=lerp(lerp(.46f,.40f,fastF(s.t)),.27f,runF(s.t+1));if(s.t==120)b=.25f;if(s.halt)b=.02f;k.push_back({s.t,s.z-s.L*b});}
  for(int i=0;i<NW;i++){float w=W0+i/(float)WS;PZ[i]=keys(k,w);PX[i]=laneX(PZ[i]);}
  gauss(PZ,WS*2.0f);
  for(int i=0;i<NW;i++){float w=W0+i/(float)WS;int a=curStep(w);float u=(w-ST[a].t)/(ST[a+1].t-ST[a].t);float r=runF(w);bool st=ST[a].halt||ST[a].t==120;
    float hw=.885f+(st?0:.016f*(sinf(PI*u)-.6f));float hr=.846f-.058f*(cosf(2*PI*(powf(u,.82f)-.27f)))-.045f*stum(w);PH[i]=lerp(hw,hr,r);
    for(int s=-1;s<=1;s+=2){Foot F=footAt(s,w);if(F.st){float dz=F.ank.z-PZ[i];float m=.822f*.822f-dz*dz-.0004f;float h=F.ank.y+sqrtf(std::max(.2f,m))+.015f;PH[i]=std::min(PH[i],h);}}}
  gauss(PH,WS*1.1f);}
static float tab(const std::vector<float>&t,float w){float x=clampf((w-W0)*WS,0,NW-1.01f);int i=(int)x;float u=x-i;int a=std::max(0,i-1),b=std::min(NW-1,i+2);
  float p0=t[a],p1=t[i],p2=t[i+1],p3=t[b];return p1+.5f*u*(p2-p0+u*(2*p0-5*p1+4*p2-p3+u*(3*(p1-p2)+p3-p0)));}
// ===================== skeleton ============================================
enum{PEL,SPI,CHE,NEC,HEA,THL,THR,SHL,SHR,FOL,FOR_,UAL,UAR,FAL,FAR_,HAL,HAR,NB};
struct Xf{V p;M3 R;V ap(V q)const{return p+mul(R,q);}V inv(V q)const{return mulT(R,q-p);}};
struct Pose{Xf b[NB];V bag;M3 bagR;V strapTop;};
static const float LT=.42f,LS=.41f,LU=.27f,LF=.245f;
static M3 alignY(V dn,V fwd){ // local -y along dn, z near fwd
  M3 m;m.c[1]=-norm(dn);V x=norm(cross(m.c[1],fwd));m.c[0]=x;m.c[2]=cross(x,m.c[1]);return m;}
static void ik(V a,V c,float l1,float l2,V pole,V&b,V&cc){V d=c-a;float L=len(d);float mx=(l1+l2)*.9995f;if(L>mx){c=a+d*(mx/L);L=mx;d=c-a;}V n=d/L;float x=(l1*l1-l2*l2+L*L)/(2*L);float h=sqrtf(std::max(0.f,l1*l1-x*x));V p=norm(pole-n*dot(pole,n));b=a+n*x+p*h;cc=c;}
static float headYaw(float w){float y=1.28f*sstep(121,128,w)*(1-sstep(140,149,w));
  y+=.30f*(expf(-powf((w-186)/6,2))-.9f*expf(-powf((w-214)/6,2)));y+=.05f*n1(w*.03f,4);y+=.62f*(expf(-powf((w-262)/4.5f,2))-.55f*expf(-powf((w-279)/4.0f,2)));return y;}
static float imp(float w){int a=curStep(w);float u=w-ST[a].t;return runF(w)*(u<0?0:(1-expf(-u*1.8f))*expf(-u*.62f)*2.1f);}
static float gripF(float w){return sstep(152,168,w)*(1-runF(w)*(.42f+.16f*n1(w*.16f,66)));}
static Pose poseAt(float w){Pose P;float r=runF(w),fa=fastF(w);float px=tab(PX,w),pz=tab(PZ,w),ph=tab(PH,w);
  Foot F[2]={footAt(-1,w),footAt(1,w)};
  float zd=(F[1].ank.z-F[0].ank.z); // right ahead +
  int a=curStep(w);float u=(w-ST[a].t)/(ST[a+1].t-ST[a].t);bool halt=ST[a].halt||ST[a].t==120;
  float sway=ST[a].s*sinf(PI*u)*(halt?.35f:1);
  float hy=headYaw(w);float turn=clampf(sstep(121,129,w)*(1-sstep(140,149,w)));
  float sx=px+sway*lerp(.027f,.032f,r);
  float yaw=-zd*lerp(.24f,.22f,r)+turn*.30f; // pelvis yaw: right hip forward with right foot (left handed world: -yaw moves +x fwd)
  float roll=sway*lerp(.075f,.13f,r)*(1-.6f*sstep(296,303,w)); // swing side drops
  float lean=lerp(lerp(.035f,.10f,fa),.29f,r)+.015f*n1(w*.05f,9)+r*(.045f*imp(w)+.20f*stum(w));
  Xf&pel=P.b[PEL];pel.p=V(sx,ph,pz);pel.R=mul(mul(rotY(yaw),rotZ(roll)),rotX(lean*.5f));
  float calm=1-.78f*sstep(296,303,w);float cy=zd*lerp(.22f,.46f,r)*calm+turn*.78f+.10f*stum(w);
  Xf&sp=P.b[SPI];sp.p=pel.ap(V(0,.12f,0));sp.R=mul(mul(rotY((yaw+cy)*.5f),rotZ(-roll*.35f)),rotX(lean*.85f));
  Xf&ch=P.b[CHE];ch.p=sp.ap(V(0,.17f,0));float breath=.012f*sinf(w*lerp(.26f,1.0f,r));ch.R=mul(mul(rotY(cy),rotZ(-roll*.7f)),rotX(lean*1.05f+breath));
  Xf&ne=P.b[NEC];ne.p=ch.ap(V(0,.205f,-.005f));ne.R=mul(mul(rotY(cy*.4f+hy*.45f),rotZ(-roll*.2f)),rotX(lean*.8f+.10f));
  Xf&he=P.b[HEA];he.p=ne.ap(V(0,.085f,.012f));he.R=mul(mul(rotY(hy+cy*.1f),rotZ(turn*.08f+roll*.2f)),rotX(lean*.30f+.02f+turn*.06f+r*(.07f*imp(w-.8f)-.03f)));
  for(int k=0;k<2;k++){int s=k?1:-1;V hip=pel.ap(V(s*.088f,0,0));V kn,an;V pole=mul(rotY(yaw*.4f),V(s*.06f,0,1));ik(hip,F[k].ank,LT,LS,pole,kn,an);
    V fw=norm(V(0,.1f,1));P.b[THL+k]={hip,alignY(kn-hip,V(s*.05f,0,1))};P.b[SHL+k]={kn,alignY(an-kn,V(s*.05f,0,1))};
    P.b[FOL+k]={an,mul(rotY(s*.10f),rotX(F[k].pitch))};}
  // arms
  float wl=w-1.0f;Foot f0=footAt(-1,wl),f1=footAt(1,wl);float zl=(f1.ank.z-f0.ank.z);
  for(int k=0;k<2;k++){int s=k?1:-1;V sh=ch.ap(V(s*.158f,.150f+.01f*r,-.005f));float g=k?gripF(w):0;
    float sw=-s*zl; // arm forward when opposite foot forward
    float th=lerp(sw*.52f+.04f,sw*.86f*calm+(-.10f)*calm+.09f*n1(w*.11f,60+k)*calm+(k?-.2f:.75f)*stum(w),r); // forward angle
    float el=lerp(.22f+.28f*clampf(sw+.3f),1.48f+.38f*sw-(k?0:.55f)*stum(w),r);el=lerp(el,std::max(el,.55f),fa*(1-r));
    float ab=lerp(k?.24f:.13f,(.32f+.10f*n1(w*.13f,64+k))*(.55f+.45f*calm)+(k?0:.55f)*stum(w),r);
    V du=mul(ch.R,mul(rotZ(s*ab),V(0,-cosf(th),sinf(th))));V elb=sh+du*LU;
    float t2=th+el;V df=mul(ch.R,mul(rotZ(s*ab*lerp(.6f,-.5f,r)),V(0,-cosf(t2),sinf(t2))));V wr=elb+df*LF;
    if(g>0){V tgt=ch.ap(V(s*.135f,.035f+.01f*sinf(w*.6f),.150f));V e2,w2;ik(sh,tgt,LU,LF,mul(ch.R,V(s*.75f,-.7f,-.45f)),e2,w2);elb=lerp(elb,e2,g);elb=sh+norm(elb-sh)*LU;wr=lerp(wr,w2,g);wr=elb+norm(wr-elb)*LF;}
    V fwd=mul(ch.R,V(0,.0f,1));V d1=elb-sh,d2=wr-elb;V ref=norm(fwd+V(0,.25f,0));
    P.b[UAL+k]={sh,alignY(d1,ref)};P.b[FAL+k]={elb,alignY(d2,fabsf(dot(norm(d2),ref))>.93f?V(0,1,0):ref)};
    P.b[HAL+k]={wr,mul(P.b[FAL+k].R,rotX(lerp(-.15f,-.9f*(k?g:0)-.2f,std::max(r,g))))};}
  P.strapTop=ch.ap(V(.118f,.188f,0));
  return P;}
// rest pose (A pose, facing +z, feet at y=0)
static Pose restPose(){Pose P;for(int i=0;i<NB;i++)P.b[i].R=I3();float h=LT+LS+AH-.003f;P.b[PEL].p=V(0,h,0);P.b[SPI].p=V(0,h+.12f,0);P.b[CHE].p=V(0,h+.29f,0);P.b[NEC].p=V(0,h+.495f,-.005f);P.b[HEA].p=V(0,h+.58f,.007f);
  for(int k=0;k<2;k++){int s=k?1:-1;P.b[THL+k].p=V(s*.088f,h,0);P.b[SHL+k].p=V(s*.088f,h-LT,0);P.b[FOL+k].p=V(s*.088f,AH,0);
    V sh(s*.158f,h+.44f,-.005f);V d=norm(V(s*.45f,-1,0));M3 R=alignY(d,V(0,0,1));P.b[UAL+k]={sh,R};P.b[FAL+k]={sh+d*LU,R};P.b[HAL+k]={sh+d*(LU+LF),R};}
  return P;}
// ===================== body mesh from implicit surface =====================
static float smin(float a,float b,float k){float h=std::max(k-fabsf(a-b),0.f)/k;return std::min(a,b)-h*h*k*.25f;}
static float caps(V p,V a,V b,float r1,float r2){V d=b-a;float t=clampf(dot(p-a,d)/dot(d,d));return len(p-a-d*t)-lerp(r1,r2,t);}
static float ell(V p,V r){float k0=len(V(p.x/r.x,p.y/r.y,p.z/r.z)),k1=len(V(p.x/(r.x*r.x),p.y/(r.y*r.y),p.z/(r.z*r.z)));return k1>1e-6f?k0*(k0-1)/k1:-std::min(r.x,std::min(r.y,r.z));}
struct BodySDF{Pose R;int grp;
  float torso(V p){float h=R.b[PEL].p.y;float y=p.y-h;static const std::vector<Key>ax={{-.16f,.170f},{-.05f,.176f},{.05f,.150f},{.14f,.128f},{.26f,.146f},{.38f,.158f},{.45f,.140f},{.50f,.075f},{.54f,.052f}};
    static const std::vector<Key>az={{-.16f,.128f},{-.05f,.130f},{.05f,.108f},{.14f,.096f},{.26f,.112f},{.34f,.112f},{.45f,.078f},{.50f,.058f},{.54f,.050f}};
    float a=keys(ax,y),b=keys(az,y);float zc=.012f*sinf(y*7);float x=p.x/a,z=(p.z-zc+(y<.05f?.02f:0)*0)/b;float q=sqrtf(x*x+z*z);float d=(q-1)*std::min(a,b);d=std::max(d,std::max(y-.50f,-.15f-y));return d;}
  float eval(V p){float best=1e9;grp=0;auto cons=[&](float d,int g){if(d<best){best=d;grp=g;}return d;};
    float t=cons(torso(p),0);float hd=ell(p-(R.b[HEA].p+V(0,.055f,.0f)),V(.073f,.108f,.092f));hd=smin(hd,ell(p-(R.b[HEA].p+V(0,.0f,.035f)),V(.05f,.055f,.052f)),.04f);
    float nk=caps(p,R.b[NEC].p-V(0,.03f,0),R.b[HEA].p+V(0,.03f,0),.050f,.045f);hd=smin(hd,nk,.03f);cons(hd,1);t=smin(t,hd,.03f);
    for(int k=0;k<2;k++){int s=k?1:-1;V hip=R.b[THL+k].p,kn=R.b[SHL+k].p,an=R.b[FOL+k].p;
      float l=caps(p,hip-V(0,.02f,0),kn,.082f,.055f);l=smin(l,caps(p,kn,an+V(0,.035f,.0f),.055f,.046f),.03f);l=smin(l,ell(p-(kn+V(0,-.12f,-.018f)),V(.05f,.12f,.052f)),.03f);l=std::max(l,.052f-p.y+0*s);
      cons(l,2+k);t=std::min(t,l);
      V q=p-an;V fq=q;float sole=ell(fq-V(0,-.052f,.055f),V(.043f,.036f,.135f));float ft=smin(sole,caps(fq,V(0,-.03f,-.03f),V(0,.01f,-.005f),.036f,.032f),.03f);ft=smin(ft,caps(fq,V(0,-.03f,.0f),V(0,-.05f,.10f),.033f,.026f),.03f);ft=std::max(ft,-.083f-fq.y);cons(ft,4+k);t=std::min(t,ft);
      V sh=R.b[UAL+k].p,el=R.b[FAL+k].p,wr=R.b[HAL+k].p;V dn=norm(wr-el);
      float ua=caps(p,sh+V(-s*.02f,0,0),el,.054f,.046f);V cuff=el+dn*.215f;float fa=caps(p,el,cuff,.046f,.036f);fa=std::max(fa,dot(p-cuff,dn)-.0f);float sl=smin(ua,fa,.02f);
      float sk=caps(p,el,wr,.034f,.023f);float ha=ell(V(dot(p-(wr+dn*.045f),R.b[HAL+k].R.c[0]),dot(p-(wr+dn*.045f),R.b[HAL+k].R.c[1]),dot(p-(wr+dn*.045f),R.b[HAL+k].R.c[2])),V(.017f,.052f,.038f));
      for(int j=0;j<4;j++){V o=R.b[HAL+k].R.c[2]*((j-1.5f)*.017f);ha=smin(ha,caps(p,wr+dn*.075f+o,wr+dn*(.150f-.008f*fabsf(j-1.3f))+o*.9f+R.b[HAL+k].R.c[0]*(-s*.012f),.0085f,.0065f),.010f);}
      V to=R.b[HAL+k].R.c[2];ha=smin(ha,caps(p,wr+dn*.03f+to*.03f,wr+dn*.085f+to*.055f,.011f,.008f),.012f);
      sk=smin(sk,ha,.02f);cons(sk,8+k);cons(sl,6+k);t=smin(t,sl,.045f);t=std::min(t,sk);}
    return t;}};
struct Mesh{std::vector<V>v,n;std::vector<int>t;std::vector<int>m;std::vector<V>uv;};
template<class F>static void marchTet(F sdf,V lo,V hi,float h,Mesh&M,bool nrm=true){
  int nx=(int)((hi.x-lo.x)/h)+2,ny=(int)((hi.y-lo.y)/h)+2,nz=(int)((hi.z-lo.z)/h)+2;std::vector<float>g((size_t)nx*ny*nz);
  auto id=[&](int x,int y,int z){return((size_t)z*ny+y)*nx+x;};auto P=[&](int x,int y,int z){return lo+V(x,y,z)*h;};
  for(int z=0;z<nz;z++)for(int y=0;y<ny;y++)for(int x=0;x<nx;x++)g[id(x,y,z)]=sdf(P(x,y,z));
  std::vector<std::pair<uint64_t,int>>tmp;struct H{std::vector<uint64_t>k;std::vector<int>v;size_t m;H(size_t n){m=1;while(m<n)m<<=1;k.assign(m,~0ull);v.resize(m);m--;}int*get(uint64_t q,bool&nw){size_t i=(q*0x9E3779B97F4A7C15ull>>20)&m;while(k[i]!=~0ull&&k[i]!=q)i=(i+1)&m;nw=k[i]==~0ull;k[i]=q;return&v[i];}}ht((size_t)(nx*ny+ny*nz+nx*nz)*24);
  static const int T[6][4]={{0,5,1,6},{0,1,2,6},{0,2,3,6},{0,3,7,6},{0,7,4,6},{0,4,5,6}};static const int C[8][3]={{0,0,0},{1,0,0},{1,1,0},{0,1,0},{0,0,1},{1,0,1},{1,1,1},{0,1,1}};
  for(int z=0;z+1<nz;z++)for(int y=0;y+1<ny;y++)for(int x=0;x+1<nx;x++){size_t I[8];float d[8];V p[8];int s=0;for(int c=0;c<8;c++){I[c]=id(x+C[c][0],y+C[c][1],z+C[c][2]);d[c]=g[I[c]];s+=d[c]<0;}if(s==0||s==8)continue;for(int c=0;c<8;c++)p[c]=P(x+C[c][0],y+C[c][1],z+C[c][2]);
    auto ed=[&](int a,int b){if(I[a]>I[b])std::swap(a,b);bool nw;int*q=ht.get(((uint64_t)I[a]<<32)|I[b],nw);if(nw){*q=M.v.size();M.v.push_back(lerp(p[a],p[b],clampf(d[a]/(d[a]-d[b]),.02f,.98f)));}return*q;};
    for(auto&t:T){int in[4],ou[4],ni=0,no=0;for(int k=0;k<4;k++)if(d[t[k]]<0)in[ni++]=t[k];else ou[no++]=t[k];
      if(ni==1){M.t.insert(M.t.end(),{ed(in[0],ou[0]),ed(in[0],ou[1]),ed(in[0],ou[2])});}else if(ni==3){M.t.insert(M.t.end(),{ed(ou[0],in[0]),ed(ou[0],in[1]),ed(ou[0],in[2])});}
      else if(ni==2){int a=ed(in[0],ou[0]),b=ed(in[0],ou[1]),c=ed(in[1],ou[1]),e=ed(in[1],ou[0]);M.t.insert(M.t.end(),{a,b,c,a,c,e});}}}
  if(nrm){M.n.resize(M.v.size());float e=h*.5f;for(size_t i=0;i<M.v.size();i++){V p=M.v[i];M.n[i]=norm(V(sdf(p+V(e,0,0))-sdf(p-V(e,0,0)),sdf(p+V(0,e,0))-sdf(p-V(0,e,0)),sdf(p+V(0,0,e))-sdf(p-V(0,0,e))));}}}
static Mesh BODY;static std::vector<std::array<int,4>>BI;static std::vector<std::array<float,4>>BWt;static std::vector<int>BMAT;
static float segd(V p,V a,V b){V d=b-a;float t=clampf(dot(p-a,d)/dot(d,d));return len(p-a-d*t);}
static void initBody(){BodySDF S;S.R=restPose();marchTet([&](V p){return S.eval(p);},V(-.45f,-.02f,-.2f),V(.45f,1.70f,.26f),.0095f,BODY);
  Pose&R=S.R;int n=BODY.v.size();BI.resize(n);BWt.resize(n);BMAT.resize(n);
  for(int i=0;i<n;i++){V p=BODY.v[i];S.eval(p);int g=S.grp;std::vector<std::pair<float,int>>w;
    auto by=[&](std::vector<std::pair<int,float>>c){for(auto&q:c)w.push_back({q.second,q.first});};
    float h=R.b[PEL].p.y;float y=p.y-h;
    if(g==0||g==6||g==7||g==1){float s0=1-sstep(.02f,.16f,y),s2=sstep(.16f,.32f,y),s1=clampf(1-s0-s2);float nk=sstep(.47f,.53f,y),hd=sstep(.54f,.60f,y);float c=(1-nk);
      by({{PEL,s0*c},{SPI,s1*c},{CHE,s2*c},{NEC,nk*(1-hd)},{HEA,hd}});
      if(g!=1)for(int k=0;k<2;k++){int s=k?1:-1;V sh=R.b[UAL+k].p,el=R.b[FAL+k].p;V d=norm(el-sh);float t=dot(p-sh,d);float a=(g==6+k)?sstep(-.05f,.07f,t):sstep(.03f,.12f,t)*(segd(p,sh,el)<.07f?.7f:0);if(a>0){for(auto&q:w)q.first*=1-a;float f=sstep(LU-.04f,LU+.04f,t);w.push_back({a*(1-f),UAL+k});w.push_back({a*f,FAL+k});}}
    }else if(g==2||g==3){int k=g-2;float t=R.b[SHL+k].p.y-p.y;float f=sstep(-.05f,.05f,t);float ft=sstep(LS-.05f,LS+.01f,t);by({{THL+k,1-f},{SHL+k,f*(1-ft)},{FOL+k,f*ft}});}
    else if(g==4||g==5){int k=g-4;by({{FOL+k,1.f}});}
    else{int k=g-8;V sh=R.b[UAL+k].p,el=R.b[FAL+k].p;V d=norm(el-sh);float t=dot(p-sh,d);float f=sstep(LU-.04f,LU+.04f,t),ha=sstep(LU+LF-.02f,LU+LF+.02f,t);by({{UAL+k,1-f},{FAL+k,f*(1-ha)},{HAL+k,f*ha}});}
    std::sort(w.begin(),w.end(),[](auto&a,auto&b){return a.first>b.first;});while(w.size()<4)w.push_back({0,0});float s=0;for(int j=0;j<4;j++)s+=w[j].first;for(int j=0;j<4;j++){BI[i][j]=w[j].second;BWt[i][j]=w[j].first/s;}
    int m=0;{float hw=0,nk=0;for(int q=0;q<4;q++){if(BI[i][q]==HAL||BI[i][q]==HAR)hw+=BWt[i][q];}if((g>=8&&hw>.35f)||(g==1&&fabsf(p.x)<.08f)||(g==0&&y>.485f&&fabsf(p.x)<.062f))m=1;(void)nk;}if(m==1){}else if(g==2||g==3)m=2;else if(g==4||g==5)m=3;BMAT[i]=m;}}
static void skin(const Pose&P,std::vector<V>&v,std::vector<V>&n){static Pose R=restPose();int N=BODY.v.size();v.resize(N);n.resize(N);
  for(int i=0;i<N;i++){V p(0),q(0);for(int j=0;j<4;j++){float w=BWt[i][j];if(w<=0)continue;int b=BI[i][j];p+=P.b[b].ap(R.b[b].inv(BODY.v[i]))*w;q+=mul(P.b[b].R,mulT(R.b[b].R,BODY.n[i]))*w;}v[i]=p;n[i]=norm(q);}}
// ===================== cloth (kurta skirt), bag, hair sim ==================
static const int CU=64,CR=26;static const int NG=460,GN=22;
struct Sim{std::vector<V>c,h;V bagP;float bagA,bagB;};
static std::vector<V> CL,HG;static std::vector<V>BAGA; // tables: NW * (...)
static std::vector<V> groot,gdir;static std::vector<float>glen;
static bool scalpOK(V d){ // d: unit dir on head ellipsoid, z=face
  if(d.y<-.35f)return false;if(d.z>.30f&&d.y<.62f)return false;if(d.z>.0f&&d.y<-.05f)return false;return true;}
static V headC(){return V(0,.055f,-.004f);}static V headR(){return V(.079f,.114f,.098f);}
static V combDir(V d){ // initial flow from a centre parting
  float sd=d.x>=0?1:-1;V t=V(sd*(.55f+.5f*clampf(d.z)),-.55f,-.35f-.5f*clampf(d.z)*0);if(d.z<-.2f)t=V(d.x*.6f,-1,-.35f);t=norm(t);V n=d;t=norm(t-n*dot(t,n)+n*.22f);return t;}
static bool collide(V&p,const Pose&P,float m,bool hair){bool hit=false;
  auto el=[&](const Xf&X,V c,V r){V q=X.inv(p)-c;V rr=r+V(m);V s(q.x/rr.x,q.y/rr.y,q.z/rr.z);float l=len(s);if(l<1){if(l<1e-4f)l=1e-4f;s=s/l;p=X.ap(c+s*rr);hit=true;}};
  auto cp=[&](V a,V b,float r){V d=b-a;float t=clampf(dot(p-a,d)/dot(d,d));V c=a+d*t;V q=p-c;float l=len(q);if(l<r+m){p=c+(l>1e-5f?q/l:V(0,0,-1))*(r+m);hit=true;}};
  if(hair){el(P.b[HEA],headC(),V(.076f,.111f,.095f));cp(P.b[NEC].p-V(0,.02f,0),P.b[HEA].p,.050f);
    el(P.b[CHE],V(0,.05f,0),V(.160f,.17f,.112f));el(P.b[SPI],V(0,.05f,0),V(.145f,.2f,.108f));cp(P.b[CHE].ap(V(-.15f,.150f,0)),P.b[CHE].ap(V(.15f,.150f,0)),.056f);
    for(int k=0;k<2;k++)cp(P.b[UAL+k].p,P.b[FAL+k].p,.052f);}
  else{el(P.b[PEL],V(0,-.04f,0),V(.172f,.14f,.128f));for(int k=0;k<2;k++){cp(P.b[THL+k].p,P.b[SHL+k].p,.082f);cp(P.b[SHL+k].p,P.b[FOL+k].p,.060f);}}
  return hit;}
static void clothPin(const Pose&P,int u,int r,V&o){float a=2*PI*u/CU;float t=r/(float)(CR-1);float ax=lerp(.156f,.225f,powf(t,.8f)),az=lerp(.116f,.190f,powf(t,.8f));V l(ax*cosf(a),.09f-.56f*t,az*sinf(a));
  float s=sstep(.0f,.12f,l.y);V p1=P.b[PEL].ap(l),p2=P.b[SPI].ap(l-V(0,.12f,0));o=lerp(p1,p2,s*.7f);}
static bool slit(int u,int r){return r>9&&(u==0||u==CU/2);} // seam between u and u+1
static void simulate(){
  int NC=CU*CR;std::vector<V>x(NC),px(NC),rest(NC);Pose P=poseAt(W0);for(int r=0;r<CR;r++)for(int u=0;u<CU;u++){clothPin(P,u,r,x[r*CU+u]);px[r*CU+u]=x[r*CU+u];}
  Pose RP=restPose();for(int r=0;r<CR;r++)for(int u=0;u<CU;u++)clothPin(RP,u,r,rest[r*CU+u]);
  struct Con{int a,b;float l,k;};std::vector<Con>C;auto add=[&](int a,int b,float k){C.push_back({a,b,len(rest[a]-rest[b]),k});};
  for(int r=0;r<CR;r++)for(int u=0;u<CU;u++){int i=r*CU+u,j=r*CU+(u+1)%CU;if(!slit(u,r))add(i,j,.9f);if(r+1<CR){add(i,i+CU,1);if(!slit(u,r+1)&&!slit(u,r)){add(i,j+CU,.35f);add(j,i+CU,.35f);}}if(r+2<CR)add(i,i+2*CU,.34f);if(!slit(u,r)&&!slit((u+1)%CU,r))add(i,r*CU+(u+2)%CU,.28f);}
  // hair guides
  Rng R(5);int cnt=0;for(int i=0;cnt<NG;i++){float k=i+.5f;int M=NG*2-60;float y=1-2*fractf(k/M);float ph=PI*(1+sqrtf(5.f))*k;float q=sqrtf(1-y*y);V d(q*cosf(ph),y,q*sinf(ph));if(i>=M*3){printf("guides %d\n",cnt);break;}if(i>=M)d=norm(d+V(R.g(),R.g(),R.g())*.08f);if(!scalpOK(d))continue;groot.push_back(headC()+d*headR());gdir.push_back(d);glen.push_back(.57f+.06f*R.f()-.03f*d.y);cnt++;}
  int NH=NG*GN;std::vector<V>h(NH),ph(NH),vh(NH);std::vector<float>sl(NG);
  for(int g=0;g<NG;g++){sl[g]=glen[g]/(GN-1);V p=P.b[HEA].ap(groot[g]);V d=mul(P.b[HEA].R,combDir(gdir[g]));for(int j=0;j<GN;j++){h[g*GN+j]=p+d*(sl[g]*j);d=norm(d*.8f+V(0,-1,-.1f)*.25f);}}
  ph=h;CL.resize((size_t)NW*NC);HG.resize((size_t)NW*NH);BAGA.resize(NW);
  float ba=0,bva=0,bb=0,bvb=0;V lastS=P.strapTop,lastSv(0);
  const int SUB=5;float dt=1.f/(24*WS*SUB);std::vector<V>gv(48*48*48);std::vector<float>gm(48*48*48);
  Pose prev=P;
  for(int i=0;i<NW;i++){
    for(int s=1;s<=SUB;s++){float w=W0+(i-1+s/(float)SUB)/WS;if(i==0)w=W0;Pose Q=poseAt(w);float tm=w/24.f;
      // cloth
      for(int k=0;k<NC;k++){V v=(x[k]-px[k])/dt;px[k]=x[k];{V pv=(Q.b[PEL].p-prev.b[PEL].p)/dt;v=lerp(v,pv,i>0?.022f+.03f*runF(w):0);}float r=runF(w);V wind(.25f*n1(tm*1.1f+k%CU*.05f,1),0,-.2f+.3f*n1(tm*1.7f+k*.003f,2));V rel=wind-v;V acc=V(0,-9.8f,0)+rel*(.7f+.10f*len(rel));x[k]+=(v+acc*dt)*dt;}
      for(int it=0;it<12;it++){for(int u=0;u<CU;u++)for(int r=0;r<2;r++){clothPin(Q,u,r,x[r*CU+u]);}
        for(auto&c:C){V d=x[c.b]-x[c.a];float l=len(d);if(l<1e-6f)continue;float e=(l-c.l)*c.k/l;if(l<c.l&&c.k<.2f)e*=.5f;float wa=c.a<2*CU?0:1,wb=c.b<2*CU?0:1;if(wa+wb==0)continue;V m=d*(e/(wa+wb));x[c.a]+=m*wa;x[c.b]-=m*wb;}
        for(int k=2*CU;k<NC;k++){float t=(k/CU)/(float)(CR-1);float ym=Q.b[PEL].p.y+.09f-.56f*t*(.80f-.12f*runF(w));{V c=Q.b[PEL].p;float hx=x[k].x-c.x,hz=x[k].z-c.z,hr=sqrtf(hx*hx+hz*hz),mxr=.185f+.27f*t;if(hr>mxr){float q=1-(1-mxr/hr)*.5f;x[k].x=c.x+hx*q;x[k].z=c.z+hz*q;}}{V l=mulT(rotY(atan2f(Q.b[PEL].R.c[2].x,Q.b[PEL].R.c[2].z)),x[k]-Q.b[PEL].p);float mx=.178f+.085f*t;if(fabsf(l.x)>mx){V ax=mul(rotY(atan2f(Q.b[PEL].R.c[2].x,Q.b[PEL].R.c[2].z)),V(1,0,0));x[k]-=ax*((l.x-(l.x>0?mx:-mx))*.6f);}}if(x[k].y>ym){float e=x[k].y-ym;x[k].y-=e*.5f;px[k].y-=e*.35f;}}
        if(it%2==0||it==11)for(int k=2*CU;k<NC;k++)if(collide(x[k],Q,.008f,false)){V v=x[k]-px[k];px[k]+=v*.04f;}}
      // hair
      V hc=Q.b[HEA].p;V hv=(Q.b[HEA].p-prev.b[HEA].p)/dt;if(i==0)hv=V(0);
      std::fill(gv.begin(),gv.end(),V(0));std::fill(gm.begin(),gm.end(),0.f);float cs=.025f;auto cell=[&](V p,int*o){V q=(p-hc)/cs+V(24,34,24);o[0]=(int)q.x;o[1]=(int)q.y;o[2]=(int)q.z;return q.x>1&&q.y>1&&q.z>1&&q.x<46&&q.y<46&&q.z<46;};
      if(i>0)for(int k=0;k<NH;k++){vh[k]=(h[k]-ph[k])/dt;}
      for(int k=0;k<NH;k++){int o[3];if(k%GN&&cell(h[k],o)){int q=(o[2]*48+o[1])*48+o[0];gv[q]+=vh[k];gm[q]+=1;}}
      #pragma omp parallel for schedule(static)
      for(int g=0;g<NG;g++){V*q=&h[g*GN],*pq=&ph[g*GN],*v=&vh[g*GN];V rt=Q.b[HEA].ap(groot[g]);
        for(int j=1;j<GN;j++){int o[3];V vv=v[j];{float up=vv.y-hv.y;vv=lerp(vv,V(lerp(vv.x,hv.x,.5f),hv.y,lerp(vv.z,hv.z,.3f)),.006f+(up>0?.030f:0));}V push(0);if(cell(q[j],o)){int c=(o[2]*48+o[1])*48+o[0];if(gm[c]>0)vv=lerp(vv,gv[c]/gm[c],.055f);push=V(gm[c-1]-gm[c+1],gm[c-48]-gm[c+48],gm[c-2304]-gm[c+2304]);float pl=len(push);push=pl>0?push*(std::min(pl,14.f)/pl*.42f):push;}
          float tj=j/(float)(GN-1);V wind(.5f*n1(tm*1.3f+q[j].y*2.2f+g*.0007f,5),.3f*n1(tm*1.9f+q[j].x*4,6),-.25f+.5f*n1(tm*1.5f+q[j].y*3,7));float gu=sstep(310,317,w);wind+=V(.35f+3.2f*n1(tm*3.2f+g*.37f,8)+1.8f*n1(q[j].y*9+tm*3,12),.9f+3.0f*n1(tm*3+g*.53f+j*.12f,9),-.6f+2.6f*n1(tm*3+g*.71f,10))*gu*(.62f)*(.35f+.65f*tj);V rel=wind-vv;float L=len(rel);
          V acc=V(0,-9.8f,0)+rel*(1.1f+(.55f+.35f*tj)*L)+push;pq[j]=q[j];q[j]=q[j]+(vv+acc*dt)*dt;}
        pq[0]=q[0];q[0]=rt;V cd=mul(Q.b[HEA].R,combDir(gdir[g]));
        q[1]=rt+cd*sl[g];V sh2=q[1]+norm(cd*.75f+V(0,-.5f,0))*sl[g];q[2]=lerp(q[2],sh2,.10f);
        for(int it=0;it<3;it++){for(int j=2;j<GN;j++){V d=q[j]-q[j-1];float l=len(d);V nw=q[j-1]+d*(sl[g]/std::max(l,1e-6f));V cor=nw-q[j];q[j]=nw;if(j>2){q[j-1]-=cor*.0f;}}
          for(int j=2;j<GN-1;j++){V m=(q[j-1]+q[j+1])*.5f-q[j];float k=.05f*(1-j/(float)GN)+.012f;q[j]+=m*k;}
          for(int j=2;j<GN;j++)if(collide(q[j],Q,.006f+.004f*fractf(g*.618f),true)){pq[j]+=(q[j]-pq[j])*.05f;}}
        // damping of stretch-induced energy
        for(int j=1;j<GN;j++){V nv=(q[j]-pq[j])/dt;float l=len(nv-hv);if(l>9){pq[j]=q[j]-(hv+(nv-hv)*(9/l))*dt;}}}
      // bag swing
      V sv=(Q.strapTop-lastS)/dt;V ac=(sv-lastSv)/dt;lastS=Q.strapTop;lastSv=sv;if(i<4)ac=V(0);ac.z=clampf(ac.z,-25,25);ac.x=clampf(ac.x,-25,25);
      float gr=gripF(w);float L=.62f,K=9.8f/L+30*gr*(1-.92f*runF(w)),D=2.2f+5*gr*(1-.85f*runF(w));bva+=(-K*ba-D*bva+ac.z/L*(.5f-.25f*gr))*dt;ba+=bva*dt;bvb+=(-K*bb-D*bvb-ac.x/L*.4f)*dt;bb+=bvb*dt;
      prev=Q;}
    std::copy(x.begin(),x.end(),CL.begin()+(size_t)i*NC);std::copy(h.begin(),h.end(),HG.begin()+(size_t)i*NH);BAGA[i]=V(ba,bb,0);}
}
static void initHuman(bool force=false){initWT();initSteps();initPelvis();initBody();
  FILE*f=force?0:fopen("sim.bin","rb");
  if(f){int n[4];if(fread(n,4,4,f)==4&&n[0]==NW&&n[1]==CU*CR&&n[2]==NG*GN){CL.resize((size_t)NW*CU*CR);HG.resize((size_t)NW*NG*GN);BAGA.resize(NW);groot.resize(NG);gdir.resize(NG);glen.resize(NG);
     size_t q=0;q+=fread(CL.data(),12,CL.size(),f);q+=fread(HG.data(),12,HG.size(),f);q+=fread(BAGA.data(),12,NW,f);q+=fread(groot.data(),12,NG,f);q+=fread(gdir.data(),12,NG,f);q+=fread(glen.data(),4,NG,f);fclose(f);return;}fclose(f);}
  simulate();f=fopen("sim.bin","wb");int n[4]={NW,CU*CR,NG*GN,0};fwrite(n,4,4,f);fwrite(CL.data(),12,CL.size(),f);fwrite(HG.data(),12,HG.size(),f);fwrite(BAGA.data(),12,NW,f);fwrite(groot.data(),12,NG,f);fwrite(gdir.data(),12,NG,f);fwrite(glen.data(),4,NG,f);fclose(f);}
static void lerpTab(const std::vector<V>&T,int N,float w,std::vector<V>&o){float x=clampf((w-W0)*WS,0,NW-1.01f);int i=(int)x;float u=x-i;int i0=std::max(0,i-1),i3=std::min(NW-1,i+2);const V*a=&T[(size_t)i0*N],*b=&T[(size_t)i*N],*c=&T[(size_t)(i+1)*N],*d=&T[(size_t)i3*N];o.resize(N);
  float u2=u*u,u3=u2*u;float k0=-.5f*u+u2-.5f*u3,k1=1-2.5f*u2+1.5f*u3,k2=.5f*u+2*u2-1.5f*u3,k3=-.5f*u2+.5f*u3;for(int k=0;k<N;k++)o[k]=a[k]*k0+b[k]*k1+c[k]*k2+d[k]*k3;}
static V herPos(float w){return V(tab(PX,w),0,tab(PZ,w));}
