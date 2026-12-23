#pragma once
#include "common.h"
// strands seen at millimetre scale; shared by the hair (shot 5) and the mushroom roots (shot 6) so the match is exact.
static const int MN=520,MP=97;
struct Micro{std::vector<V>p;std::vector<float>r,s;}; // local coords: x=e1,y=tau,z=e2 (towards camera), unit = 1 mm
static const Micro&micro(){static Micro M;if(M.p.empty()){Rng R(4242);for(int k=0;k<MN;k++){float r=.30f*expf(R.f()*logf(40));float A=2*PI*R.f();float a=r*cosf(A),b=r*sinf(A);float rad=.085f*R.r(.55f,1.5f)*(k%9==0?1.7f:1);float sd=k*13.7f;float tw=R.g()*.045f;
   for(int j=0;j<MP;j++){float u=(j/(float)(MP-1))*2-1;float s=60*u*(.09f+.91f*u*u);float wa=.075f*powf(r+.4f,.8f);V p(a+tw*s+wa*n1(s*.26f/(.7f+.25f*r)+sd,1)*1.6f+.3f*n1(s*.08f+sd,3)*fabsf(s)*.2f,s,b+R.g()*0+wa*n1(s*.24f/(.7f+.25f*r)+sd,2)*1.6f+.3f*n1(s*.08f+sd,4)*fabsf(s)*.2f);
     p.x+=.55f*sinf(s*.30f+b*.05f)*sstep(.4f,3.f,fabsf(s))+1.3f*sinf(s*.085f+.4f);p.z+=.35f*sinf(s*.21f+a*.07f+1);
     float cl=.13f*std::max(0.f,p.z+.6f)*sstep(-.9f,-.2f,p.z)+.012f;{float sg=a>=0?1.f:-1.f,xs=p.x*sg;float n_=sg*.5f*(xs+sqrtf(xs*xs+4*cl*cl));p.x=lerp(p.x,n_,sstep(-1.6f,-.5f,p.z));}M.p.push_back(p);M.r.push_back(rad);M.s.push_back(s);}}}return M;}
