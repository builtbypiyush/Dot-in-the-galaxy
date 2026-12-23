#pragma once
#include "rt.h"
#include "lane.h"
#include "camA.h"
#include "micro.h"
static const V SOD(1.f,.415f,.120f);static const V AMB(.0046f,.0066f,.0078f);
static bool GREY=false;
static V ORG(0);static float SC=1; // shot 5 is re-centred and scaled up so micron-wide hair stays precise
static inline Hit traceA(RTCScene s,V o,V d,float t0,float t1,float tm,unsigned m=~0u){Hit h=trace(s,o*SC,d,t0*SC,t1*SC,tm,m);h.t/=SC;return h;}
static inline bool occlA(RTCScene s,V o,V d,float t0,float t1,float tm,unsigned m=~0u){return occl(s,o*SC,d,t0*SC,t1*SC,tm,m);}
static RTCScene STAT;static std::vector<int>WRid;static std::vector<unsigned>WRs;static std::vector<F4>WRv;
enum{G_DROP=10,G_LENS=9,G_STAT=0,G_BODY,G_CLOTH,G_HAIR,G_MICRO,G_BAG,G_STRAP};
static const int NCL=1300;
struct Strand{int cl;float ck;V d,root,off;int g[3];float w[3];float len,ph,fr;};
static const int NS=30000;static std::vector<Strand>SS;
static void initStrands(){Rng R(99);while((int)SS.size()<NS){V d=norm(V(R.g(),R.g(),R.g()));if(!scalpOK(d))continue;Strand s;s.d=d;s.root=headC()+d*headR()*1.0f;int b[3]={-1,-1,-1};float bd[3]={9,9,9};
    for(int g=0;g<NG;g++){if(gdir[g].x*d.x<0&&fabsf(gdir[g].x-d.x)>.06f&&d.y>.3f)continue;float q=len(gdir[g]-d);for(int k=0;k<3;k++)if(q<bd[k]){for(int j=2;j>k;j--){bd[j]=bd[j-1];b[j]=b[j-1];}bd[k]=q;b[k]=g;break;}}
    float wsum=0;for(int k=0;k<3;k++){if(b[k]<0)b[k]=b[0];s.g[k]=b[k];s.w[k]=1/(bd[k]*bd[k]+.0008f);wsum+=s.w[k];}for(int k=0;k<3;k++)s.w[k]/=wsum;
    s.off=V(R.g(),R.g()*.5f,R.g());s.len=R.f()<.12f?R.r(.45f,.85f):R.r(.84f,1.0f);s.ph=R.f()*100;s.fr=R.f()<.05f?R.r(1.6f,3.2f):R.r(.5f,1.1f);s.cl=-1;s.ck=R.f()<.12f?.1f:R.r(.55f,.9f);SS.push_back(s);}
  for(int i=0;i<NS;i++){if(i<NCL){SS[i].cl=i;continue;}float b=9;for(int k=0;k<NCL;k++){V e=SS[k].d-SS[i].d;float q=dot(e,e);if(q<b){b=q;SS[i].cl=k;}}}}
static void initA(){initLane();initStrands();
  for(int i=0;i<NL;i++){float s=LAMPS[i].side,z=LAMPS[i].z;size_t m0=SM.m.size();SM.box(V(s*1.35f-.22f,6.085f,z-.07f),V(s*1.35f+.22f,6.128f,z+.07f),BULB,V(i));(void)m0;}
  STAT=rtcNewScene(DEV);rtcSetSceneBuildQuality(STAT,RTC_BUILD_QUALITY_HIGH);attach(STAT,triGeom({SM.v},SM.t),0);
  for(size_t w=0;w<WR.size();w++){auto&q=WR[w];for(size_t j=0;j<q.p.size();j++){float r=q.r;if(q.m==BARK)r*=1-.4f*j/(float)q.p.size();if(j+1<q.p.size()){WRs.push_back(WRv.size());WRid.push_back(w);}WRv.push_back({q.p[j].x,q.p[j].y,q.p[j].z,r});}}
  attach(STAT,curveGeom({WRv},WRs,1),1);rtcCommitScene(STAT);fprintf(stderr,"lane tris %zu wires %zu\n",SM.t.size()/3,WR.size());}
static float puddle(V P);
struct FrameA{std::vector<float>den;V dlo;std::vector<unsigned>hseg;RTCScene s;float f;Tgt T;float d;std::vector<V>bn[3],cn[3];std::vector<V>cv[3];std::vector<unsigned>ci;std::vector<V>bgn[3];std::vector<unsigned>bi;std::vector<std::vector<F4>>hv,mv,mv1,lv;std::vector<unsigned>li;int SN;V her;float cone,hwarm;Cam cam0,cam1;};
static float SHUT=.5f;
static void bagGeom(const Pose&P,V sw,std::vector<V>&v,std::vector<V>&n,std::vector<unsigned>*idx,V top[4]){const int N=18;M3 R=mul(rotY(atan2f(P.b[CHE].R.c[2].x,P.b[CHE].R.c[2].z)*.6f+.62f),mul(rotZ(sw.y+.05f),rotX(-sw.x)));V o=P.strapTop+V(.105f,-.0f,.0f);v.clear();n.clear();
  auto pt=[&](int side,float u,float t){float bul=(1-powf(fabsf(u*2-1),3))*(1-powf(fabsf(t*2-1),4));float th=.012f+.040f*bul*(.7f+.5f*t)+.006f*sinf(u*9+t*5+side);float w=.18f*(1-.05f*t);V l(side*th,-.34f-.37f*t-.012f*sinf(u*PI)*(1-t),(u*2-1)*w);return o+mul(R,l);};
  for(int s=0;s<2;s++)for(int j=0;j<=N;j++)for(int i=0;i<=N;i++){float u=i/(float)N,t=j/(float)N;V p=pt(s?1:-1,u,t);V a=pt(s?1:-1,u+.02f,t)-p,b=pt(s?1:-1,u,t+.02f)-p;v.push_back(p);n.push_back(norm(cross(a,b)));}
  if(idx){idx->clear();for(int s=0;s<2;s++)for(int j=0;j<N;j++)for(int i=0;i<N;i++){unsigned a=s*(N+1)*(N+1)+j*(N+1)+i;for(unsigned q:{a,a+1,a+N+2,a,a+N+2,a+N+1})idx->push_back(q);}
    for(int i=0;i<N;i++){auto E=[&](int s,int j,int i2){return(unsigned)(s*(N+1)*(N+1)+j*(N+1)+i2);};for(unsigned q:{E(0,N,i),E(0,N,i+1),E(1,N,i+1),E(0,N,i),E(1,N,i+1),E(1,N,i),E(0,i,0),E(0,i+1,0),E(1,i+1,0),E(0,i,0),E(1,i+1,0),E(1,i,0),E(0,i,N),E(0,i+1,N),E(1,i+1,N),E(0,i,N),E(1,i+1,N),E(1,i,N)})idx->push_back(q);}}
  top[0]=pt(-1,.25f,.05f);top[1]=pt(-1,.75f,.05f);top[2]=pt(1,.25f,.05f);top[3]=pt(1,.75f,.05f);}
static void buildA(FrameA&F,float f){F.f=f;F.s=rtcNewScene(DEV);RTCGeometry in=rtcNewGeometry(DEV,RTC_GEOMETRY_TYPE_INSTANCE);rtcSetGeometryInstancedScene(in,STAT);ORG=f>=330?hairTarget(f).p:V(0);SC=f>=330?200:1;float id[12]={SC,0,0,0,SC,0,0,0,SC,-ORG.x*SC,-ORG.y*SC,-ORG.z*SC};rtcSetGeometryTransform(in,0,RTC_FORMAT_FLOAT3X4_COLUMN_MAJOR,id);rtcSetGeometryMask(in,~0u);rtcCommitGeometry(in);attach(F.s,in,G_STAT);
  F.T=hairTarget(f);F.d=d5(f);F.her=herPos(W(f));std::vector<std::vector<V>>bv(3),cv(3),gv(3);std::vector<std::vector<F4>>stv(3);std::vector<unsigned>sti;
  bool mic=f>338;bool cull=f>=324;(void)cull;int KT=f>=318?1:3;F.hv.assign(3,{});F.mv.assign(3,{});std::vector<unsigned>hi;int sub=f>=332?4:f>300?2:1;F.SN=(GN-1)*sub+1;
  for(int k=0;k<3;k++){float ft=f+SHUT*k/2.f;float w=W(ft);Pose P=poseAt(w);skin(P,bv[k],F.bn[k]);lerpTab(CL,CU*CR,w,cv[k]);
    auto&c=cv[k];F.cn[k].assign(c.size(),V(0));for(int r=0;r<CR;r++)for(int u=0;u<CU;u++){int l=r*CU+(u+CU-1)%CU,ri=r*CU+(u+1)%CU,up=std::max(0,r-1)*CU+u,dn=std::min(CR-1,r+1)*CU+u;if(slit(u,r))ri=r*CU+u;if(slit((u+CU-1)%CU,r))l=r*CU+u;F.cn[k][r*CU+u]=norm(cross(c[dn]-c[up],c[ri]-c[l]));}
    V sw;std::vector<V>tmp;lerpTab(BAGA,1,w,tmp);sw=tmp[0];V top[4];bagGeom(P,sw,gv[k],F.bgn[k],k==0?&F.bi:nullptr,top);
    // straps over the shoulder
    for(int q=0;q<2;q++){V a=top[q*2],b=top[q*2+1];V sh=P.strapTop+mul(P.b[CHE].R,V(-.012f+q*.022f,.022f,0));int N=16;for(int j=0;j<=N;j++){float t=j/(float)N;V p;if(t<.5f){float s=t*2;p=lerp(a,sh,s)+V(.0f,0,.0f)+mul(P.b[CHE].R,V(.03f*s*(1-s)*4,0,-.075f*s*s*(1-s)*4));}else{float s=2-t*2;p=lerp(b,sh,s)+mul(P.b[CHE].R,V(.03f*s*(1-s)*4,0,.075f*s*s*(1-s)*4));}if(k==0&&j<N)sti.push_back(stv[0].size());stv[k].push_back({p.x,p.y,p.z,.0085f});}}
    // hair strands
    std::vector<V>h;lerpTab(HG,NG*GN,w,h);Tgt T=hairTarget(ft);float part=sstep(332,352,ft);auto&o=F.hv[k];o.resize((size_t)NS*F.SN);const Xf&H=P.b[HEA];
    static std::vector<V>CP;CP.resize(NCL*GN);float fl=1+.9f*sstep(308,326,f);
    auto base=[&](const Strand&S,V*pt){V rt=H.ap(S.root);for(int j=0;j<GN;j++){float x=j*S.len;int a=std::min(GN-2,(int)x);float u=x-a;V p(0);for(int q=0;q<3;q++){const V*g=&h[S.g[q]*GN];p+=(lerp(g[a],g[a+1],u)-g[0])*S.w[q];}pt[j]=rt+p;}};
    #pragma omp parallel for schedule(static)
    for(int s=0;s<NCL;s++){const Strand&S=SS[s];V pt[GN];base(S,pt);for(int j=0;j<GN;j++){float t=j/(float)(GN-1);CP[s*GN+j]=pt[j]+(S.off*.008f*t+V(n1(S.ph+t*3.5f,1),n1(S.ph+t*3.5f,2)*.4f,n1(S.ph+t*3.5f,3))*(.020f*t))*fl;}}
    #pragma omp parallel for schedule(static)
    for(int s=0;s<NS;s++){const Strand&S=SS[s];V pt[GN];base(S,pt);for(int j=0;j<GN;j++){float t=j/(float)(GN-1);pt[j]=lerp(pt[j],CP[S.cl*GN+j],S.ck*sstep(.12f,.95f,t));
        V of=S.off*((.0016f+.0042f*t)*sstep(0,.12f,t)*S.fr*fl);of+=V(n1(S.ph+t*5,1),n1(S.ph+t*5,2)*.5f,n1(S.ph+t*5,3))*(.0050f*t*S.fr*fl);of+=V(sinf(S.ph+t*17),0,cosf(S.ph+t*17))*(.0014f*sstep(.05f,.3f,t));pt[j]=pt[j]+of;}
      float sgn=1;if(part>0){float best=1e9;for(int j=0;j<GN;j++){V q=pt[j]-T.p;float a=dot(q,T.e2);if(a<-.001f)continue;float x=dot(q,T.e1),y=dot(q,T.tau);float r=x*x+y*y;if(r<best){best=r;sgn=x>=0?1:-1;}}}
      for(int j=0;j<F.SN;j++){V p;if(sub==1)p=pt[j];else{int a=std::min(GN-2,j/sub);float u=j/(float)sub-a;V p0=pt[std::max(0,a-1)],p1=pt[a],p2=pt[a+1],p3=pt[std::min(GN-1,a+2)];p=p1+(p2-p0+(p0*2-p1*5+p2*4-p3+((p1-p2)*3+p3-p0)*u)*u)*(.5f*u);}
        if(part>0){V q=p-T.p;float a=dot(q,T.e2);if(a>-.0006f){float x=dot(q,T.e1),y=dot(q,T.tau);float cl=.12f*(a+.0006f)*part*expf(-powf(y/(1.3f*a+.004f),2));float xs=x*sgn;p=p+T.e1*(sgn*.5f*(xs+sqrtf(xs*xs+4*cl*cl))-x)*sstep(0.f,.02f,cl/(a+.0006f));}}
        float t=j/(float)(F.SN-1);float rad=lerp(.000115f,.00015f,sstep(312,330,f))*(1-.55f*t*t);if(ft>350){V q=p-T.p;float a=dot(q,T.e2);float r=len(q-T.e2*a);float fo=350+13*h1(s,41);(void)r;rad*=1-sstep(fo,fo+4,ft);if(rad<2e-7f)rad=2e-7f;}o[(size_t)s*F.SN+j]={p.x,p.y,p.z,rad};}}
    if(mic){const Micro&M=micro();float gr=sstep(338,352,f);for(size_t i=0;i<M.p.size();i++){V l=M.p[i]*.001f;V p=(f>=366?V(0):T.p-ORG)+T.e1*l.x+T.tau*l.y+T.e2*l.z;F.mv[k].push_back({p.x*SC,p.y*SC,p.z*SC,(M.r[i]*.001f*gr)*SC});}}}
  {const int G=72;F.den.assign(G*G*G,0);F.dlo=poseAt(W(f+.25f)).b[HEA].p-V(.54f,.80f,.54f);const auto&o=F.hv[1];for(size_t i=0;i<o.size();i++){V q=(V(o[i].x,o[i].y,o[i].z)-F.dlo)/.015f-V(.5f);int x=(int)floorf(q.x),y=(int)floorf(q.y),z=(int)floorf(q.z);if(x<0||y<0||z<0||x>=G-1||y>=G-1||z>=G-1)continue;float u=q.x-x,v=q.y-y,w=q.z-z;for(int c=0;c<8;c++)F.den[((z+(c>>2))*G+y+(c>>1&1))*G+x+(c&1)]+=((c&1)?u:1-u)*((c>>1&1)?v:1-v)*((c>>2)?w:1-w)/sub;}}
  for(int s=0;s<NS;s++){for(int j=0;j+1<F.SN;j++){const F4&q=F.hv[0][s*F.SN+j];V e=V(q.x,q.y,q.z)-F.T.p;if(cull){float a=dot(e,F.T.e2);if(a>F.d+.012f||len(e-F.T.e2*a)>.05f+.62f*std::max(0.f,F.d-a))continue;}hi.push_back(s*F.SN+j);}}F.hseg=hi;
  std::vector<unsigned>bi(BODY.t.begin(),BODY.t.end());for(int r=0;r+1<CR;r++)for(int u=0;u<CU;u++){if(slit(u,r)||slit(u,r+1))continue;unsigned a=r*CU+u,b=r*CU+(u+1)%CU;for(unsigned q:{a,b,b+CU,a,b+CU,a+CU})F.ci.push_back(q);}
  auto Q=RTC_BUILD_QUALITY_MEDIUM;
  if(ORG.z!=0){for(auto*L:{&bv,&cv,&gv})for(auto&v:*L)for(auto&q:v)q=(q-ORG)*SC;for(auto*L:{&stv,&F.hv})for(auto&v:*L)for(auto&q:v){q.x=(q.x-ORG.x)*SC;q.y=(q.y-ORG.y)*SC;q.z=(q.z-ORG.z)*SC;q.r*=SC;}}
  attach(F.s,triGeom(bv,bi,1,Q),G_BODY);attach(F.s,triGeom(cv,F.ci,1,Q),G_CLOTH);{auto HV=F.hv,MV=F.mv;if(KT==1){HV={F.hv[1]};MV={F.mv[1]};}attach(F.s,curveGeom(HV,hi,2,Q),G_HAIR);if(mic)F.mv1=MV;};attach(F.s,triGeom(gv,F.bi,1,Q),G_BAG);attach(F.s,curveGeom(stv,sti,1,Q),G_STRAP);
  if(KT==1){}if(mic){std::vector<unsigned>mi;for(int k=0;k<MN;k++)for(int j=0;j+1<MP;j++)mi.push_back(k*MP+j);attach(F.s,curveGeom(F.mv1,mi,2,Q),G_MICRO);}
  if(f>=240&&f<322){std::vector<F4>dv[2];for(auto&st:ST){if(st.t<238||st.t>322)continue;Rng R((int)(st.t*10));float wet=.35f+.65f*puddle(V(st.x,0,st.z));int n=(int)(70*wet);for(int q=0;q<n;q++){float a=R.f()*2*PI,sp=R.r(.5f,2.1f),up=R.r(.7f,2.5f),rr=R.r(.0016f,.0050f);V v0(cosf(a)*sp,up,sinf(a)*sp+1.1f);for(int k=0;k<2;k++){float t=(W(f+SHUT*k)-st.t)/24;V p(0,-9,0);if(t>=0&&t<.55f){p=V(st.x,.01f,st.z+.05f)+v0*t+V(0,-4.9f*t*t,0);}float rad=p.y>.002f?rr:1e-6f;if(p.y<=.002f)p.y=-9;dv[k].push_back({p.x,p.y,p.z,rad});}}}
    if(!dv[0].empty()){RTCGeometry g=rtcNewGeometry(DEV,RTC_GEOMETRY_TYPE_SPHERE_POINT);rtcSetGeometryTimeStepCount(g,2);for(int k=0;k<2;k++)memcpy(rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_VERTEX,k,RTC_FORMAT_FLOAT4,16,dv[k].size()),dv[k].data(),16*dv[k].size());rtcSetGeometryMask(g,4);rtcCommitGeometry(g);attach(F.s,g,G_DROP);}}
  if(f>=320&&f<384){ // loose strands that drag across the lens itself
    F.lv.assign(3,{});for(int k=0;k<3;k++){float ft=f+SHUT*k/2.f;Cam c=camA(ft);float D=d5(ft);for(int g=0;g<11;g++){float t0=321.5f+g*4.4f;float dur=lerp(8.5f,6.f,g/12.f);float u=(ft-t0)/dur;if(u<-.15f||u>1.15f){u=u<0?-.15f:1.15f;}Rng R(g*91+7);int side=(g*7%3==0)?-1:1;float ang=R.r(-.75f,.75f);int ns=2+R.next()%3;for(int s=0;s<ns;s++){float off=R.g()*.10f,zz=R.r(.15f,.33f),ph=R.f()*9,bw=R.r(.10f,.34f),rr=R.r(.7f,1.25f);float hw=18.f/c.mm;float us=u+off*.35f;float drag=us<.5f?1-powf(1-2*clampf(us,0,.5f),2.2f)*1.f:1+powf(2*clampf(us-.5f,0,.65f),1.8f);float cx=side*(drag-1)*1.75f; // slows as it sticks to the glass, then lets go
        for(int j=0;j<26;j++){float v=j/25.f*2-1;float bow=side*bw*(1-v*v)*(us<.5f?-1.f:1.f)*(-1.f);float X=cx+off+bow+.05f*sinf(v*5+ph+us*3),Y=v*1.9f;float x2=X*cosf(ang)-Y*sinf(ang),y2=X*sinf(ang)+Y*cosf(ang);float z=D*(zz+.05f*sinf(v*3+ph));V p=c.p+c.f*z+c.r*(x2*hw*z)+c.u*(y2*hw*z);p=(p-ORG)*SC;F.lv[k].push_back({p.x,p.y,p.z,(std::min(.00015f,D*.0019f*45/std::max(35.f,c.mm))*rr)*SC});if(k==0&&j<25)F.li.push_back(F.lv[0].size()-1);}}}}
    if(KT==1)F.lv={F.lv[0]};attach(F.s,curveGeom(F.lv,F.li,2,Q),G_LENS);}
  rtcCommitScene(F.s);}
struct Surf{V N,al,em;float rough,f0;float refl;int hair;V tan;float trans;float rim=0;};
static inline float interpT(float tm,int&a){float x=tm*2;a=x<1?0:1;return x-a;}
static float puddle(V P){float a=fbm(V(P.x*.55f,P.z*.38f,4.4f),4);float edge=.03f*vnoise(P.x*9,P.z*9);return sstep(.545f,.60f,a+edge-.02f+.05f*sstep(1.6f,2.6f,fabsf(P.x)));}
static Surf surfA(const FrameA&F,const Hit&h,V P,V d,float tm,float px){Surf S;S.em=V(0);float nearf=sstep(.22f,.75f,h.t/std::max(1e-4f,F.d));S.rough=.8f;S.f0=.03f;S.refl=0;S.hair=0;S.trans=0;S.N=normS(h.ng);S.al=V(.2f);int a;float u=interpT(tm,a);
  auto ip=[&](const std::vector<V>&n,const std::vector<unsigned>&t){unsigned i=t[h.p*3],j=t[h.p*3+1],k=t[h.p*3+2];return n[i]*(1-h.u-h.v)+n[j]*h.u+n[k]*h.v;};
  if(h.inst!=RTC_INVALID_GEOMETRY_ID){ // static
    if(h.g==1){auto&w=WR[WRid[h.p]];S.al=w.c;if(w.m==BARK){float n=fbm(V(P.x*14,P.y*3.5f,P.z*14),4);S.al=S.al*(.5f+n);S.N=norm(S.N+V(n-.5f)*.8f);}else{S.rough=.45f;S.f0=.05f;}}
    else{int m=SM.m[h.p];V c=SM.c[h.p];S.N=norm(ip(SM.n,SM.t));if(dot(S.N,h.ng)<0&&m!=LEAF)S.N=S.N;S.al=c;float det=clampf(1.5f-px*60);
     if(m==ROAD){float n=fbm(V(P.x*1.3f,P.z*1.1f,1),4),g=vnoise(P.x*85,P.z*85)*.6f+vnoise(P.x*170,P.z*170)*.4f;float br=sstep(.56f,.60f,fbm(V(P.x*.9f+9,P.z*.6f,7),4)); // broken patches of gravel
        float patch=sstep(.54f,.70f,vnoise(P.x*.45f+3,P.z*.23f+8));float ck=fabsf(fbm(V(P.x*1.7f,P.z*1.7f,3),4)-.5f);float crack=(1-sstep(.0f,.010f,ck))*(1-patch);
        S.al=V(.052f,.050f,.047f)*(.65f+.7f*n)*(.7f+.6f*g*det+.3f*(1-det));S.al=lerp(S.al,V(.085f,.070f,.052f)*(.6f+.8f*g),br*.8f);S.al=S.al*lerp(1,.62f,patch)*(1-.7f*crack);float dust=sstep(1.9f,2.7f,fabsf(P.x)+.3f*n);S.al=lerp(S.al,V(.10f,.08f,.058f),dust*.6f);
        float wet=puddle(P)*(1-.5f*br);float damp=sstep(.40f,.60f,fbm(V(P.x*.55f,P.z*.38f,4.4f),4));S.al=S.al*(1-.45f*damp-.35f*wet);
        float b=(.10f+.22f*br)*(1-wet)*det;V gr(vnoise(P.x*60+.3f,P.z*60)-vnoise(P.x*60-.3f,P.z*60),0,vnoise(P.x*60,P.z*60+.3f)-vnoise(P.x*60,P.z*60-.3f));V lg(fbm(V(P.x*3+.1f,P.z*3,2),2)-fbm(V(P.x*3-.1f,P.z*3,2),2),0,fbm(V(P.x*3,P.z*3+.1f,2),2)-fbm(V(P.x*3,P.z*3-.1f,2),2));
        S.N=norm(V(0,1,0)-gr*(b*4)-lg*(1.1f*(1-wet)));S.rough=lerp(lerp(.75f,.42f,damp),.06f,wet);S.f0=.035f;S.refl=lerp(.35f*damp,1,wet);if(wet>.5f)S.N=norm(V(0,1,0)+V(n1(P.x*5,3),0,n1(P.z*5,4))*.006f);}
     else if(m==PLAST){float n=fbm(P*V(.9f,.5f,.9f),4),st=fbm(V(P.x*2.2f+P.z*2.2f,P.y*.28f,5),4),g=fbm(P*7.f,3);float low=1-sstep(0,.8f,P.y+.35f*n);S.al=S.al*(.55f+.6f*n)*lerp(1,.45f,sstep(.48f,.70f,st))*(1-.55f*low)*(.86f+.28f*g);S.N=norm(S.N+(V(vnoise(P*22.f),vnoise(P*22.f+V(7)),vnoise(P*22.f+V(19)))-V(.5f))*.16f*det);}
     else if(m==CONC){float n=fbm(P*3.f,4);S.al=S.al*(.45f+.9f*n);S.N=norm(S.N+(V(vnoise(P*30.f),vnoise(P*30.f+V(7)),vnoise(P*30.f+V(19)))-V(.5f))*.25f*det);}
     else if(m==PAINTM){float n=fbm(P*9.f,3);S.al=lerp(S.al,V(.10f,.035f,.015f),sstep(.52f,.68f,n)*.8f);S.rough=.42f;S.f0=.05f;}
     else if(m==GLASS){S.rough=.08f;S.f0=.05f;S.refl=.6f;}
     else if(m==WINLIT){float cu=.55f+.45f*sinf(P.z*31+3*sinf(P.y*2));S.em=c*(.10f+.14f*cu)*(.6f+.4f*vnoise(P.y*2,P.z*2));S.al=V(.02f);}
     else if(m==LEAF){S.trans=.55f;S.rough=.45f;S.f0=.04f;}
     else if(m==BODYP){S.rough=.22f;S.f0=.05f;S.refl=.8f;float n=fbm(P*5.f,3);S.al=S.al*(.7f+.5f*n);S.rough=.18f+.25f*n;}
     else if(m==CHROME){S.rough=.25f;S.f0=.45f;S.refl=.7f;S.al=V(.08f);}
     else if(m==RUBBER||m==SEAT||m==TANK){S.rough=.5f;S.f0=.04f;}
     else if(m==TAILL){S.rough=.12f;S.f0=.05f;S.refl=.7f;}
     else if(m==BULB){S.em=SOD*V(1,1.25f,2.2f)*(c.x<-1.5f?8*sstep(226,250,F.f)*(1-sstep(292,300,F.f)):c.x<0?16.f:70*lampOn((int)c.x,F.f));S.al=V(0);}}
  }else if(h.g==G_BODY){static std::vector<unsigned>bi(BODY.t.begin(),BODY.t.end());S.N=norm(lerp(ip(F.bn[a],bi),ip(F.bn[a+1],bi),u));int m=BMAT[bi[h.p*3]];S.al=m==0?V(.030f,.022f,.017f):m==1?lerp(V(.19f,.095f,.055f),V(.045f,.026f,.017f),sstep(279,286,F.f)*(1-sstep(298,304,F.f))):m==2?V(.016f,.021f,.038f):V(.03f,.022f,.017f);S.rough=m==1?.5f:.85f;S.rim=1;}
  else if(h.g==G_CLOTH){S.N=norm(lerp(ip(F.cn[a],F.ci),ip(F.cn[a+1],F.ci),u));S.al=V(.030f,.022f,.017f);S.rough=.88f;S.trans=.12f;S.rim=1;}
  else if(h.g==G_BAG){S.N=norm(lerp(ip(F.bgn[a],F.bi),ip(F.bgn[a+1],F.bi),u));S.al=V(.085f,.068f,.050f);S.rough=.9f;S.trans=.1f;S.rim=.6f;}
  else if(h.g==G_STRAP){S.al=V(.07f,.055f,.04f);}
  else if(h.g==G_DROP){S.al=V(.03f);S.rough=.25f;S.f0=.30f;S.refl=1;}
  else if(h.g==G_LENS){S.hair=3;S.rough=.3f;S.f0=.05f;unsigned i=F.li[h.p];F4 p=F.lv[0][i],q=F.lv[0][i+1];S.tan=norm(V(q.x-p.x,q.y-p.y,q.z-p.z));S.al=V(.010f,.0075f,.0065f);S.trans=0;S.al=V(.004f,.0032f,.003f);float rm=1-fabsf(dot(S.N,d));S.em=SOD*(lerp(.55f,1.f,sstep(.012f,.11f,F.d))*(.002f+.34f*powf(rm,3.6f))*(.45f+.9f*vnoise((i%26)*.35f+i/26*7.7f,.5f)));}
  else if(h.g==G_HAIR||h.g==G_MICRO){S.hair=1;const auto&hv=h.g==G_HAIR?F.hv:F.mv;unsigned i;if(h.g==G_HAIR)i=F.hseg[h.p];else i=h.p/(MP-1)*MP+h.p%(MP-1);F4 p=hv[0][i],q=hv[0][i+1];S.tan=norm(V(q.x-p.x,q.y-p.y,q.z-p.z));S.al=V(.010f,.0075f,.0065f);S.trans=h.g==G_HAIR?lerp(.5f+.7f*h1(i/F.SN,77),.25f+1.9f*powf(h1(i/F.SN,77),2),sstep(300,322,F.f)):1;
    if(h.g==G_HAIR&&F.d<.14f){int st=i/F.SN;float t=(i%F.SN+h.u)/(F.SN-1)*.5f;float g=sstep(.14f,.03f,F.d);float x=fractf(t/lerp(.16f,.05f,g)+h1(st,1)*7-(F.f-340)*.05f);float pu=expf(-powf((x-.5f)/.10f,2));S.em=SOD*(g*pu*(h1(st,5)<.35f?.9f:.05f)*nearf*(1-sstep(387,389.8f,F.f)));}
    if(h.g==G_MICRO){S.hair=2;S.al=V(.004f,.0032f,.003f);S.rough=.42f;S.f0=.05f;S.trans=0;int k=h.p/(MP-1),j=h.p%(MP-1);const Micro&M=micro();float s=lerp(M.s[k*MP+j],M.s[k*MP+j+1],h.u);float g=sstep(.045f,.008f,F.d);float lam=lerp(5.f,2.2f,h1(k,3));float x=s/lam+h1(k,1)*7-(F.f-340)*.055f*(h1(k,2)>.5f?1:-1);x=fractf(x);float pu=expf(-powf((x-.5f)/.13f,2));float bl=(1-sstep(387,389.8f,F.f))*nearf;
      float rim=powf(1-fabsf(dot(S.N,d)),1.5f);float cut=.6f+.4f*vnoise(s*18,k*3.1f);S.em=SOD*(g*bl*pu*(.05f+2.3f*rim*rim)*cut*(h1(k,5)<.62f?1.f:.12f));}}
  if(GREY&&!S.hair&&dot(S.em,V(1))<=0){S.al=V(.22f);S.rough=.9f;S.refl=0;}
  if(S.hair!=1&&dot(S.N,d)>0)S.N=-S.N;return S;}
static inline float lampK(int i,float f){if(i==1)return lerp(1.f,.46f,sstep(150,176,f));if(i<2)return 1;if(i==2)return lerp(.45f,.62f,sstep(150,190,f));if(i==3)return lerp(.40f,.72f,sstep(215,260,f));if(i==4)return lerp(.30f,.85f,sstep(240,290,f));return .30f;}
static const V GL(3.02f,2.05f,47.2f);static const float GI=46; // a lit gate lamp: the home she is trying to reach
static const V GL2(-3.02f,1.70f,34.2f);
static inline float xl(int i,float f){return i==NL?GI:15*sstep(226,250,f)*(1-sstep(292,300,f));}
static inline V xp(int i){return i==NL?GL:GL2;}
static inline float lampCone(float c){return c<=0?0:sstep(.76f,.95f,c)*1.0f+.018f*c+.006f;}
static const float LI=330;
static float hairT(const FrameA&F,V P,V l,float jit){const int G=72;float od=0;float st=.016f;for(int k=0;k<11;k++){float t=.010f+(k+jit)*st;st*=1.06f;V q=(P+l*t-F.dlo)/.015f;int x=(int)q.x,y=(int)q.y,z=(int)q.z;if(x<0||y<0||z<0||x>=G||y>=G||z>=G)break;od+=F.den[(z*G+y)*G+x]*st;}return expf(-od*2.3f*lerp(.10f,1.f,sstep(.12f,.85f,F.d)));}
static V hairLobe(V tan,V l,V Vw,float k){float ct=dot(tan,l),cv=dot(tan,Vw);float sl=sqrtf(std::max(0.f,1-ct*ct)),sv=sqrtf(std::max(0.f,1-cv*cv));V lp2=norm(l-tan*ct),vp=norm(Vw-tan*cv);float cp=dot(lp2,vp);auto ga=[](float x,float s){return expf(-x*x/(2*s*s))/(s*2.5f);};float th=asinf(clampf(ct,-1,1))+asinf(clampf(cv,-1,1));
  float R_=.050f*ga(th+.10f,.12f)*sqrtf(std::max(0.f,(1+cp)*.5f));float TT=ga(th-.05f,.14f)*expf(5.f*(-cp-1));float TRT=ga(th-.18f,.24f)*powf(.5f+.5f*cp,1.5f);
  return (V(R_)*1.5f+V(.50f,.24f,.10f)*(TT*.40f)+V(.20f,.09f,.035f)*(TRT*.14f)+V(.010f,.0075f,.0065f)*(sl*.32f))*(sv*k);}
static V directA(const FrameA&F,V P,V Vw,const Surf&S,float tm,Rng&R,bool shadow,float tn=.002f){V L(0);V sel(0),sl0(0);float sw=0,sd=0;
  for(int i=0;i<=NL+1;i++){float on=i<NL?lampOn(i,F.f):1;if(on<.004f)continue;V lp=(i<NL?lampPos(i):xp(i))+(shadow?V(R.f()-.5f,0,(R.f()-.5f)*.4f)*.34f:V(0));V l=lp-P;float d2=dot(l,l);if(d2>1200)continue;float dd=sqrtf(d2);l=l/dd;float I=i<NL?LI*on*lampK(i,F.f)*(i==1?sstep(.42f,.90f,l.y)*.9f+.02f:lampCone(l.y))/d2:xl(i,F.f)/(d2+.3f);if(I<.004f)continue;V fr(0);float k=0;
    if(S.hair==1){fr=hairLobe(S.tan,l,Vw,.34f*S.trans);k=1;}
    else{float nl=dot(S.N,l);if(nl>0){V hf=norm(l+Vw);float a=std::max(.045f,S.rough*S.rough);float nh=std::max(0.f,dot(S.N,hf)),nv=std::max(.03f,dot(S.N,Vw)),vh=std::max(0.f,dot(Vw,hf));float q=nh*nh*(a*a-1)+1;float D=a*a/(PI*q*q);float G=.5f/lerp(2*nl*nv,nl+nv,a);float Fr=S.f0+(1-S.f0)*powf(1-vh,5);fr=S.al*(1/PI)+V(std::min(D*G*Fr,2.6f));k=nl;}else if(S.trans>0){fr=S.al*V(1.1f,1,.7f)*(S.trans/PI);k=-nl;}}
    if(k<=0)continue;V c=SOD*fr*(I*k);float wc=dot(c,V(1));if(wc<.0004f)continue;if(!shadow){L+=c;continue;}sw+=wc;if(R.f()*sw<=wc){sel=c/wc;sl0=l;sd=dd;}}
  if(shadow&&sw>0){float tmax=sd-.18f;bool blk=occlA(F.s,P-ORG,sl0,tn,tmax,tm,1);float tr=1;if(!blk&&S.hair)tr=S.hair==2?1:hairT(F,P,sl0,R.f());else if(!blk)blk=occlA(F.s,P-ORG,sl0,tn,tmax,tm,2);
    if(!blk)L+=sel*(std::min(sw,S.hair?3.2f:40.f)*tr);}
  if(S.rim>0&&shadow){float g=S.rim*(.35f*sstep(108,126,F.f)+.65f*sstep(238,256,F.f))*(1-sstep(330,345,F.f));float e=powf(1-clampf(dot(S.N,Vw)),2.6f);const V K0=norm(V(1,.55f,.50f)),K1=norm(V(-1,.42f,.85f));L+=SOD*(S.al*2.f+V(.030f))*(g*e*(1.5f*std::max(0.f,dot(S.N,K0))+1.2f*std::max(0.f,dot(S.N,K1))));}
  // rim lights that ride with her (cheated like any night exterior), only on hair
  if(S.hair&&S.hair<3&&shadow){float g=.20f+.22f*sstep(236,262,F.f)+.58f*sstep(282,316,F.f);static const V K[3]={norm(V(1,.55f,.50f)),norm(V(-1,.42f,.85f)),norm(V(.25f,.75f,-1))};static const float KI[3]={5.6f,4.2f,1.1f};for(int q=0;q<3;q++){V l=K[q];float I=KI[q]*g;if(S.hair==1){L+=SOD*hairLobe(S.tan,l,Vw,S.trans)*(I*hairT(F,P,l,R.f()));}
      else{float nl=dot(S.N,l);if(nl<=0)continue;V hf=norm(l+Vw);float nh=std::max(0.f,dot(S.N,hf));float a=.055f,qq=nh*nh*(a*a-1)+1;float D=a*a/(PI*qq*qq);float vh=std::max(0.f,dot(Vw,hf));float Fr=.05f+.95f*powf(1-vh,5);L+=SOD*V(1,.95f,.8f)*(I*nl*(std::min(D,34.f)*Fr*.13f+.0010f));}}}
  if(!S.hair&&P.z<7&&F.f<112){V lp(-2.45f+(R.f()-.5f)*.1f,2.55f,5.1f+(R.f()-.5f)*1.1f);V l=lp-P;float d2=dot(l,l),dd=sqrtf(d2);l=l/dd;float nl=dot(S.N,l);if(nl>0){V hf=norm(l+Vw);float a=std::max(.10f,S.rough*S.rough);float nh=std::max(0.f,dot(S.N,hf));float q=nh*nh*(a*a-1)+1;float D=a*a/(PI*q*q);float Fr=S.f0+(1-S.f0)*powf(1-std::max(0.f,dot(Vw,hf)),5);if(!shadow||!occlA(F.s,P-ORG,l,tn,dd-.1f,tm))L+=V(.62f,.74f,.80f)*(S.al*(1/PI)+V(std::min(8.f,D*Fr*.25f/std::max(.15f,nl+dot(S.N,Vw)))))*(9.f*nl/(d2+.2f));}} // a tube light on a porch: puts an edge on the parked scooter
  // light bounced up from the pool under each lamp
  if(!S.hair)for(int i=0;i<NL;i++){float on=lampOn(i,F.f);if(on<.01f)continue;V l=V(LAMPS[i].side*.9f,.15f,LAMPS[i].z)-P;float d2=dot(l,l)+1.2f;if(d2>400)continue;l=norm(l);float nl=std::max(0.f,dot(S.N,l)*.8f+.2f)*std::max(0.f,-l.y*.8f+.2f);L+=SOD*S.al*(on*LI*.008f*nl/d2);}
  return L;}
static float AMBK=1;
static V ambient(const Surf&S){float h=.5f+.5f*S.N.y;return (AMB*((1.7f+1.5f*h)*AMBK));}
static V skyA(V d){float h=clampf(d.y);return AMB*(.62f*(1-.6f*h))+V(.004f,.0021f,.0008f)*powf(1-h,7);}
static const float SIG=.0105f;
static V volumeA(const FrameA&F,V o,V d,float T,float tm,Rng&R,bool shadow){V L(0),sP(0),sl(0);float sw=0,sd=0;T=std::min(T,85.f);
  for(int i=0;i<=NL+1;i++){float on=i<NL?lampOn(i,F.f):1;if(on<.004f)continue;V lp=i<NL?lampPos(i):xp(i);V q=lp-o;float tc=dot(q,d);V pc=o+d*tc-lp;float D=std::max(.05f,len(pc));if(tc>95||tc<-20)continue;float ta=atanf(-tc/D),tb=atanf((T-tc)/D);int N=shadow?1:1;for(int s=0;s<N;s++){float th=lerp(ta,tb,R.f());float t=tc+D*tanf(th);if(t<.02f||t>T)continue;V P=o+d*t;V l=lp-P;float d2=dot(l,l);float dd=sqrtf(d2);l=l/dd;float I=i<NL?lampCone(l.y):xl(i,F.f)/LI;if(I<=0)continue;float g=.45f,c=-dot(l,d);c=-c;float ph=(1-g*g)/(4*PI*powf(1+g*g-2*g*c,1.5f));
      float het=.75f+.5f*vnoise(P.x*.5f,P.y*.6f-F.f*.006f,P.z*.5f+F.f*.004f);float w=LI*on*(i<NL?lampK(i,F.f):1.f)*I*SIG*het*ph*expf(-SIG*(t+dd)*.55f)*(tb-ta)/D/N;if(w<.0003f)continue;w=std::min(w,6.f);sw+=w;if(R.f()*sw<=w){sP=P;sl=l;sd=dd;}}}
  if(sw>0&&(!shadow||!occlA(F.s,sP-ORG,sl,.01f,sd-.2f,tm)))L=SOD*(sw*lerp(1.f,.62f,sstep(150,180,F.f)));
  return L;}
static inline V fogA(float t){return AMB*(1.35f*(1-expf(-SIG*.9f*t)));}
static const uint64_t PASSK=getenv("PASS")?0x51ED270B9F3Dull*(uint64_t)atoi(getenv("PASS")):0; // PASS=1 gives an independent set of samples
static void renderA(float f,int W_,int H_,int spp,Img&I){SHUT=lerp(.5f,.045f,sstep(312,330,f));AMBK=1.5f+1.5f*(1-sstep(84,120,f))+1.1f*sstep(238,248,f)*(1-sstep(268,285,f));FrameA F;buildA(F,f);Img vol(W_,H_);const bool DN=f<330;std::vector<V>fa,fn;std::vector<float>fv,fh;if(DN){fa.resize(vol.c.size());fn.resize(vol.c.size());fv.resize(vol.c.size());fh.resize(vol.c.size());}std::vector<float>vn(vol.c.size());float asp=H_/(float)W_;Cam C[5];for(int k=0;k<5;k++){float fk=f+SHUT*k/4.f;C[k]=camA(fk);if(ORG.z!=0){Tgt T=hairTarget(fk);C[k].p=(f>=366?V(0):T.p-ORG)+T.e2*d5(fk);}}
  #pragma omp parallel for schedule(dynamic,4)
  for(int y=0;y<H_;y++)for(int x=0;x<W_;x++){V L(0),Vo(0);float dep=0;int nv=0;V A_(0),N_(0);float l2=0,hr=0;Rng R(((uint64_t)(int)(f*8)*73856093ull)^((uint64_t)y*19349663ull)^((uint64_t)x*83492791ull)^PASSK);
    for(int s=0;s<spp;s++){float tm=(s+R.f())/spp;float q=tm*4;int k=std::min(3,(int)q);float u=q-k;Cam c;c.p=lerp(C[k].p,C[k+1].p,u);c.f=norm(lerp(C[k].f,C[k+1].f,u));c.r=norm(lerp(C[k].r,C[k+1].r,u));c.u=norm(lerp(C[k].u,C[k+1].u,u));c.mm=lerp(C[k].mm,C[k+1].mm,u);c.focus=lerp(C[k].focus,C[k+1].focus,u);c.ap=lerp(C[k].ap,C[k+1].ap,u);
      float jx=fractf((s+.5f)*.7548777f+R.f()/spp),jy=fractf((s+.5f)*.5698403f+R.f()/spp);float sx=((x+jx)/W_-.5f)*36/c.mm,sy=-((y+jy)/H_-.5f)*36*asp/c.mm;V d=norm(c.f+c.r*sx+c.u*sy);V fp=c.p+d*(c.focus/std::max(.2f,dot(d,c.f)));float ra=c.ap*sqrtf(R.f()),aa=2*PI*R.f();V o=c.p+c.r*(ra*cosf(aa))+c.u*(ra*sinf(aa));d=norm(fp-o);
      float tn=std::min(.03f,F.d*.02f);if(f<310)tn=.03f;Hit h=traceA(F.s,o,d,tn,1e4,tm);float T=h.ok?h.t:200;V c0;
      if(!h.ok)c0=skyA(d);else{V P=o+ORG+d*T;float px=T*36/c.mm/W_;Surf S=surfA(F,h,P,d,tm,px);if(!S.hair)P+=S.N*.0008f;c0=S.em;if(S.hair)hr+=1;A_+=S.hair?V(.05f):S.al;N_+=S.hair?V(0,0,-1):S.N;float eps=S.hair?(S.hair>=2||F.d<.02f?.0006f:.0035f):.002f;
        c0+=directA(F,P,-d,S,tm,R,true,eps);
        V am=ambient(S);if(S.hair){c0+=(S.al*.6f+V(.004f))*am;}else{V ad=cosHemi(S.N,R);bool oc=occlA(F.s,P-ORG,ad,.003f,2.6f,tm);c0+=S.al*am*(oc?.22f:1.f);}
        if(S.refl>0){float cv=std::max(0.f,-dot(S.N,d));float Fr=S.f0+(1-S.f0)*powf(1-cv,5);float k=Fr*S.refl;if(k>.01f){V N=norm(S.N+V(R.g(),R.g(),R.g())*(S.rough*S.rough*.5f));V r=d-N*(2*dot(N,d));if(r.y<.001f&&S.N.y>.9f)r.y=.001f;r=norm(r);Hit g=traceA(F.s,P-ORG,r,.004f,200,tm);V rc;if(!g.ok)rc=skyA(r);else{V Q=P+r*g.t;Surf S2=surfA(F,g,Q,r,tm,.02f);rc=S2.em*.6f+directA(F,Q,-r,S2,tm,R,false)+S2.al*ambient(S2)*.6f;rc=rc*expf(-SIG*g.t)+fogA(g.t);}rc+=volumeA(F,P,r,g.ok?g.t:80,tm,R,false);float mx=std::max(rc.x,std::max(rc.y,rc.z));float lim=S.rough<.2f?12.f:.9f;if(mx>lim)rc=rc*(lim/mx);c0+=rc*k;}}}
      if(h.ok)c0=c0*expf(-SIG*T);c0+=fogA(std::min(T,120.f));float mx=std::max(c0.x,std::max(c0.y,c0.z));if(mx>40)c0=c0*(40/mx);L+=c0;{float lm=c0.x*.4f+c0.y*.5f+c0.z*.1f;l2+=lm*lm;}if((s&3)==(((x&1)+2*(y&1)+s/4)&3)){Vo+=volumeA(F,o+ORG,d,T,tm,R,true);nv++;}dep+=logf(std::max(T,1e-4f));}
    I.c[y*W_+x]=L/spp;vol.c[y*W_+x]=nv?Vo/nv:V(0);vn[y*W_+x]=nv;vol.d[y*W_+x]=dep/spp;if(DN){int q=y*W_+x;fa[q]=A_/spp+V(.004f);fn[q]=N_/spp;V m=L/spp;float lm=m.x*.4f+m.y*.5f+m.z*.1f;fv[q]=std::max(0.f,l2/spp-lm*lm)/spp;fh[q]=hr/spp;}}
  if(getenv("PROF"))fprintf(stderr,"  rays done %.1f\n",omp_get_wtime());
  if(DN){ // edge-stopping a-trous wavelet: removes sampling noise, keeps albedo texture, silhouettes and hair
    size_t n=I.c.size();std::vector<V>cur(n),nx(n);std::vector<float>vr(n),vn2(n);std::vector<V>orig=I.c;
    #pragma omp parallel for
    for(size_t q=0;q<n;q++){V a=fa[q];cur[q]=V(I.c[q].x/a.x,I.c[q].y/a.y,I.c[q].z/a.z);float al=a.x*.4f+a.y*.5f+a.z*.1f;vr[q]=fv[q]/(al*al);}
    const float kr[3]={.375f,.25f,.0625f};int IT=W_>1200?5:4;for(int it=0;it<IT;it++){int st=1<<it;
      #pragma omp parallel for schedule(dynamic,8)
      for(int y=0;y<H_;y++)for(int x=0;x<W_;x++){int q=y*W_+x;if(fh[q]>.45f){nx[q]=cur[q];vn2[q]=vr[q];continue;}float l0=cur[q].x*.4f+cur[q].y*.5f+cur[q].z*.1f;float vs=0,vw=0;for(int j=-1;j<=1;j++)for(int i=-1;i<=1;i++){int X=std::min(W_-1,std::max(0,x+i)),Y=std::min(H_-1,std::max(0,y+j));float w=(i?1:2)*(j?1:2);vs+=vr[Y*W_+X]*w;vw+=w;}float sl=1/(3.2f*sqrtf(vs/vw)+1e-4f+.02f*l0);V s(0);float w=0,v=0;V n0=fn[q];float d0=vol.d[q];
        for(int j=-2;j<=2;j++)for(int i=-2;i<=2;i++){int X=x+i*st,Y=y+j*st;if(X<0||Y<0||X>=W_||Y>=H_)continue;int p=Y*W_+X;if(fh[p]>.45f)continue;float dd=vol.d[p]-d0;V dn=fn[p]-n0;V da=fa[p]-fa[q];float l=cur[p].x*.4f+cur[p].y*.5f+cur[p].z*.1f;float g=kr[abs(i)]*kr[abs(j)]*expf(-dd*dd*220.f/(1+it)-dot(dn,dn)*7.f-dot(da,da)*60.f-fabsf(l-l0)*sl);s+=cur[p]*g;w+=g;v+=vr[p]*g*g;}
        nx[q]=w>1e-6f?s/w:cur[q];vn2[q]=w>1e-6f?v/(w*w):vr[q];}
      cur.swap(nx);vr.swap(vn2);}
    #pragma omp parallel for
    for(size_t q=0;q<n;q++){V d=cur[q]*fa[q];float k=sstep(.10f,.45f,fh[q]);I.c[q]=lerp(d,orig[q],k);}}
  // depth-aware blur of the haze only
  int rad=std::max(1,(int)lrintf(16*W_/1920.f));std::vector<V>tmp(vol.c.size());for(int pass=0;pass<2;pass++){const std::vector<V>&src=pass?tmp:vol.c;std::vector<V>dst(src.size());
    #pragma omp parallel for schedule(static)
    for(int y=0;y<H_;y++)for(int x=0;x<W_;x++){V s(0);float w=0;float d0=vol.d[y*W_+x];for(int j=-rad;j<=rad;j++){int xx=x+(pass?0:j),yy=y+(pass?j:0);if(xx<0||yy<0||xx>=W_||yy>=H_)continue;float dd=std::min(vol.d[yy*W_+xx],3.0f)-std::min(d0,3.0f);float g=expf(-2.f*j*j/(rad*rad)-dd*dd*30)*(pass?1.f:vn[yy*W_+xx]+1e-4f);s+=src[yy*W_+xx]*g;w+=g;}dst[y*W_+x]=s/w;}
    tmp=dst;}
  for(size_t i=0;i<I.c.size();i++)I.c[i]+=tmp[i];
  // breath-tight exposure: blackout on the last beat of bar 10
  float ex=lerp(1,1.25f,sstep(345,375,f));ex*=1-sstep(382,390.5f,f);for(auto&c:I.c)c=c*ex;
  rtcReleaseScene(F.s);}
