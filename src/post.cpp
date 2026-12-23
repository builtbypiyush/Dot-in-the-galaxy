// HDR half frames -> bloom, lens distortion, filmic grade, grain -> raw bgr24 on stdout
#include "common.h"
#include <immintrin.h>
#include <omp.h>
// smooth sampling noise along edges, never across them (structure tensor + line integral)
static void alongEdges(std::vector<V>&im,int W,int H,float amt){size_t N=(size_t)W*H;std::vector<V>q(N);std::vector<float>L(N);
 #pragma omp parallel for
 for(size_t i=0;i<N;i++){V c=im[i];float m=std::max(c.x,std::max(c.y,c.z));q[i]=c*(1/(m+.12f));L[i]=m/(m+.12f);}
 std::vector<V>T(N,V(0)),U(N);
 #pragma omp parallel for
 for(int y=1;y<H-1;y++)for(int x=1;x<W-1;x++){size_t i=(size_t)y*W+x;auto l=[&](int a,int b){return L[i+a+(long)b*W];};float gx=(l(1,-1)+2*l(1,0)+l(1,1)-l(-1,-1)-2*l(-1,0)-l(-1,1))*.125f,gy=(l(-1,1)+2*l(0,1)+l(1,1)-l(-1,-1)-2*l(0,-1)-l(1,-1))*.125f;T[i]=V(gx*gx,gx*gy,gy*gy);}
 const int R=6;float k[R+1],ks=0;for(int j=0;j<=R;j++){k[j]=expf(-j*j/(2*2.6f*2.6f));ks+=j?2*k[j]:k[j];}
 for(int ps=0;ps<2;ps++){
 #pragma omp parallel for
 for(int y=0;y<H;y++)for(int x=0;x<W;x++){V s(0);for(int j=-R;j<=R;j++){int X=ps?x:std::min(W-1,std::max(0,x+j)),Y=ps?std::min(H-1,std::max(0,y+j)):y;s+=T[(size_t)Y*W+X]*k[abs(j)];}U[(size_t)y*W+x]=s*(1/ks);}
 T.swap(U);}
 auto bi=[&](float X,float Y){X=clampf(X,0,W-1.001f);Y=clampf(Y,0,H-1.001f);int i=X,j=Y;float u=X-i,w=Y-j;const V*p=&q[(size_t)j*W+i];return lerp(lerp(p[0],p[1],u),lerp(p[W],p[W+1],u),w);};
 std::vector<V>o(N);
 #pragma omp parallel for schedule(dynamic,16)
 for(int y=0;y<H;y++)for(int x=0;x<W;x++){size_t i=(size_t)y*W+x;V t=T[i];float d=sqrtf((t.x-t.z)*(t.x-t.z)+4*t.y*t.y),tr=t.x+t.z;float co=tr>1e-9f?d/tr:0;float w=amt*sstep(.25f,.65f,co)*sstep(2e-5f,1.5e-4f,tr);V c=q[i];if(w<.01f){o[i]=im[i];continue;}
  float th=.5f*atan2f(2*t.y,t.x-t.z)+1.5707963f,dx=cosf(th),dy=sinf(th);V s=c;float sw=1;for(int sg=-1;sg<=1;sg+=2){float X=x,Y=y,px=dx*sg,py=dy*sg;for(int j=1;j<=6;j++){X+=px;Y+=py;int a=std::min(W-1,std::max(0,(int)(X+.5f))),b=std::min(H-1,std::max(0,(int)(Y+.5f)));V tt=T[(size_t)b*W+a];float h2=.5f*atan2f(2*tt.y,tt.x-tt.z)+1.5707963f,ex=cosf(h2),ey=sinf(h2);if(ex*px+ey*py<0){ex=-ex;ey=-ey;}if(ex*px+ey*py<.8f)break;px=ex;py=ey;float g=expf(-j*j/22.f);s+=bi(X,Y)*g;sw+=g;}}
  s=lerp(c,s*(1/sw),w);float m=std::max(s.x,std::max(s.y,s.z));o[i]=s*(.12f/std::max(.004f,1-m));}
 im.swap(o);}
int main(int c,char**v){int W=atoi(v[1]),H=atoi(v[2]);const char*dir=v[3];int f0=atoi(v[4]),f1=atoi(v[5]),st=c>6?atoi(v[6]):1;size_t N=(size_t)W*H;std::vector<uint16_t>hb(N*3);std::vector<V>im(N),o(N);std::vector<uint8_t>out(N*3);
 for(int f=f0;f<f1;f+=st){char fn[512];snprintf(fn,512,"%s/f%04d.half",dir,f);FILE*F=fopen(fn,"rb");bool ok=F&&fread(hb.data(),2,N*3,F)==N*3;if(F)fclose(F);if(!ok){if(!(f>=390&&f<400)&&f<716)fprintf(stderr,"missing %d\n",f);std::fill(im.begin(),im.end(),V(0));}
  else{float*p=&im[0].x;
   #pragma omp parallel for
   for(size_t i=0;i<N*3;i++){bool bad=(hb[i]&0x7C00)==0x7C00;float q=bad?0:_cvtsh_ss(hb[i]);p[i]=bad?-1.f:q>0?q:0;}}
  // optional second, independent pass of the same frame (PASS2=folder): average them
  if(ok&&getenv("PASS2")){snprintf(fn,512,"%s/f%04d.half",getenv("PASS2"),f);FILE*F2=fopen(fn,"rb");if(F2){if(fread(hb.data(),2,N*3,F2)==N*3){float*p=&im[0].x;
   #pragma omp parallel for
   for(size_t i=0;i<N*3;i++){if((hb[i]&0x7C00)==0x7C00)continue;float q=std::max(0.f,_cvtsh_ss(hb[i]));p[i]=p[i]<0?q:.5f*(p[i]+q);}}fclose(F2);}}
  // dead pixels: fill from the good neighbours
  if(ok)for(int y=0;y<H;y++)for(int x=0;x<W;x++){V&c=im[(size_t)y*W+x];if(c.x>=0&&c.y>=0&&c.z>=0)continue;V s(0);float n=0;for(int b=-1;b<=1;b++)for(int a=-1;a<=1;a++){int X=x+a,Y=y+b;if(X<0||Y<0||X>=W||Y>=H)continue;V q=im[(size_t)Y*W+X];if(q.x>=0&&q.y>=0&&q.z>=0&&(a||b)){s+=q;n++;}}c=n?s*(1/n):V(0);}
  if(ok&&f<330&&!getenv("NOEDGE"))alongEdges(im,W,H,1-.0f*f);
  if(f>=390&&f<400||f>=716)std::fill(im.begin(),im.end(),V(0));
  bool space=f>=400;
  // bloom pyramid
  std::vector<std::vector<V>>py;std::vector<int>pw,ph;int w=W/2,h=H/2;std::vector<V>*src=&im;int sw=W;
  for(int l=0;l<6&&w>8&&h>8;l++){std::vector<V>d((size_t)w*h);
   #pragma omp parallel for
   for(int y=0;y<h;y++)for(int x=0;x<w;x++){V s=(*src)[(size_t)(2*y)*sw+2*x]+(*src)[(size_t)(2*y)*sw+2*x+1]+(*src)[(size_t)(2*y+1)*sw+2*x]+(*src)[(size_t)(2*y+1)*sw+2*x+1];if(l==0){float m=std::max(s.x,std::max(s.y,s.z))*.25f;if(m>30)s=s*(30/m);}d[(size_t)y*w+x]=s*.25f;}
   // blur 5 tap
   std::vector<V>t(d.size());const float k[3]={.375f,.25f,.0625f};
   for(int ps=0;ps<2;ps++){
   #pragma omp parallel for
   for(int y=0;y<h;y++)for(int x=0;x<w;x++){V s(0);for(int j=-2;j<=2;j++){int X=ps?x:std::min(w-1,std::max(0,x+j)),Y=ps?std::min(h-1,std::max(0,y+j)):y;s+=d[(size_t)Y*w+X]*k[abs(j)];}t[(size_t)y*w+x]=s;}
   d.swap(t);}
   py.push_back(d);pw.push_back(w);ph.push_back(h);src=&py.back();py.reserve(8);src=&py.back();sw=w;w/=2;h/=2;}
  for(int l=(int)py.size()-2;l>=0;l--){int a=pw[l],b=ph[l],A=pw[l+1],B=ph[l+1];
   #pragma omp parallel for
   for(int y=0;y<b;y++)for(int x=0;x<a;x++){float X=clampf((x+.5f)*.5f-.5f,0,A-1.001f),Y=clampf((y+.5f)*.5f-.5f,0,B-1.001f);int i=X,j=Y;float u=X-i,q=Y-j;V s=lerp(lerp(py[l+1][(size_t)j*A+i],py[l+1][(size_t)j*A+i+1],u),lerp(py[l+1][(size_t)(j+1)*A+i],py[l+1][(size_t)(j+1)*A+i+1],u),q);py[l][(size_t)y*a+x]=lerp(py[l][(size_t)y*a+x],s,.62f);}}
  float bl=space?.17f:.10f;
  float fl=(f%997)*1.0f;uint64_t seed=f*7919+13;float asp=H/(float)W;
  auto samp=[&](const std::vector<V>&I,int a,int b,float X,float Y){X=clampf(X,0,a-1.001f);Y=clampf(Y,0,b-1.001f);int i=X,j=Y;float u=X-i,q=Y-j;const V*p=&I[(size_t)j*a+i];return lerp(lerp(p[0],p[1],u),lerp(p[a],p[a+1],u),q);};
  // grain field
  static std::vector<float>gr(1<<20);Rng R(seed);for(auto&g:gr)g=R.f()+R.f()+R.f()-1.5f;
  int ox=R.next()&1023,oy=R.next()&1023;float gs=W/1920.f;
  #pragma omp parallel for
  for(int y=0;y<H;y++)for(int x=0;x<W;x++){float X=(x+.5f)/W*2-1,Y=((y+.5f)/H*2-1);float r2=(X*X+Y*Y*asp*asp);float k=1+.045f*r2-.045f*(1+asp*asp)*.96f; // slight barrel
    V col;for(int ch=0;ch<3;ch++){float kk=k*(1+(ch-1)*.0011f*r2);float sx=(X*kk+1)*.5f*W-.5f,sy=(Y*kk+1)*.5f*H-.5f;V s=samp(im,W,H,sx,sy);if(!py.empty()){V b=samp(py[0],pw[0],ph[0],sx*.5f-.25f,sy*.5f-.25f);s=lerp(s,b,bl);}(&col.x)[ch]=(&s.x)[ch];}
    float vig=1-.30f*sstep(.35f,1.5f,r2);col=col*vig*(space?1.0f:1.30f);if(space){float l=.3f*col.x+.6f*col.y+.1f*col.z+1e-6f;float w=f<640?1.f:.35f;col=col*std::min(1.5f,powf(l/.11f,.30f*w));}if(!space){float l=.3f*col.x+.6f*col.y+.1f*col.z+1e-6f;col=col*std::min(1.6f,powf(l/.16f,f<84?.22f:f<120?.22f+.0025f*(f-84):.31f));}
    // filmic curve per channel with hue-keeping blend
    auto tm=[](float x){x*=.9f;return clampf(x*(2.51f*x+.03f)/(x*(2.43f*x+.59f)+.14f));};float mx=std::max(col.x,std::max(col.y,col.z));V a(tm(col.x),tm(col.y),tm(col.z));if(mx>1e-6f){V b=col*(tm(mx)/mx);a=lerp(a,b,space?.55f:.35f);}
    float lu=.2126f*a.x+.7152f*a.y+.0722f*a.z;if(space){a=V(lu)+(a-V(lu))*1.12f;}else{V mono(lu*1.09f,lu*.985f,lu*.80f);float hi=sstep(.10f,.75f,lu);a=lerp(a,mono,lerp(.30f,.52f,hi));a+=V(.0006f,.0009f,.0011f)*(1-sstep(0,.04f,lu));}
    float g=gr[(((int)(y/gs)+oy)&1023)*1024+(((int)(x/gs)+ox)&1023)]*.7f+gr[(((int)(y/gs/2)+ox)&1023)*1024+(((int)(x/gs/2)+oy)&1023)]*.5f;
    bool blk=mx<=0&&(f>=390&&f<400||f>=716);
    for(int ch=0;ch<3;ch++){float q=std::max(0.f,(&a.x)[ch]);q=q<=.0031308f?q*12.92f:1.055f*powf(q,1/2.4f)-.055f;q+=blk?0:g*(f<390?.62f:1.f)*(.020f+.022f*(1-fabsf(q*2-1)))*(.35f+.65f*sstep(0,.12f,q));out[((size_t)y*W+x)*3+2-ch]=(uint8_t)clampf(q*255+.5f,0,255);}}
  fwrite(out.data(),1,out.size(),stdout);}}
