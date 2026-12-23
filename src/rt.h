#pragma once
#include "common.h"
#include "../ext/embree/include/embree4/rtcore.h"
#include <omp.h>
#include <immintrin.h>
static RTCDevice DEV;
struct Hit{bool ok;float t,u,v;unsigned g,p,inst,ip;V ng;};
static inline RTCRayHit mkray(V o,V d,float t0,float t1,float time,unsigned mask){RTCRayHit r;r.ray.org_x=o.x;r.ray.org_y=o.y;r.ray.org_z=o.z;r.ray.dir_x=d.x;r.ray.dir_y=d.y;r.ray.dir_z=d.z;r.ray.tnear=t0;r.ray.tfar=t1;r.ray.time=time;r.ray.mask=mask;r.ray.flags=0;r.ray.id=0;r.hit.geomID=RTC_INVALID_GEOMETRY_ID;r.hit.instID[0]=RTC_INVALID_GEOMETRY_ID;return r;}
static inline Hit trace(RTCScene s,V o,V d,float t0,float t1,float time,unsigned mask=~0u){RTCRayHit r=mkray(o,d,t0,t1,time,mask);rtcIntersect1(s,&r);Hit h;h.ok=r.hit.geomID!=RTC_INVALID_GEOMETRY_ID;h.t=r.ray.tfar;h.u=r.hit.u;h.v=r.hit.v;h.g=r.hit.geomID;h.p=r.hit.primID;h.inst=r.hit.instID[0];h.ip=r.hit.instPrimID[0];h.ng=V(r.hit.Ng_x,r.hit.Ng_y,r.hit.Ng_z);return h;}
static inline bool occl(RTCScene s,V o,V d,float t0,float t1,float time,unsigned mask=~0u){RTCRayHit r=mkray(o,d,t0,t1,time,mask);rtcOccluded1(s,&r.ray);return r.ray.tfar<0;}
static RTCGeometry triGeom(const std::vector<std::vector<V>>&ts,const std::vector<unsigned>&idx,unsigned mask=1,RTCBuildQuality q=RTC_BUILD_QUALITY_MEDIUM){RTCGeometry g=rtcNewGeometry(DEV,RTC_GEOMETRY_TYPE_TRIANGLE);rtcSetGeometryTimeStepCount(g,ts.size());
  for(size_t k=0;k<ts.size();k++){float*b=(float*)rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_VERTEX,k,RTC_FORMAT_FLOAT3,12,ts[k].size());memcpy(b,ts[k].data(),12*ts[k].size());}
  unsigned*i=(unsigned*)rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_INDEX,0,RTC_FORMAT_UINT3,12,idx.size()/3);memcpy(i,idx.data(),4*idx.size());rtcSetGeometryMask(g,mask);rtcSetGeometryBuildQuality(g,q);rtcCommitGeometry(g);return g;}
struct F4{float x,y,z,r;};
static RTCGeometry curveGeom(const std::vector<std::vector<F4>>&ts,const std::vector<unsigned>&idx,unsigned mask,RTCBuildQuality q=RTC_BUILD_QUALITY_MEDIUM){RTCGeometry g=rtcNewGeometry(DEV,RTC_GEOMETRY_TYPE_ROUND_LINEAR_CURVE);rtcSetGeometryTimeStepCount(g,ts.size());
  for(size_t k=0;k<ts.size();k++){float*b=(float*)rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_VERTEX,k,RTC_FORMAT_FLOAT4,16,ts[k].size());memcpy(b,ts[k].data(),16*ts[k].size());}
  unsigned*i=(unsigned*)rtcSetNewGeometryBuffer(g,RTC_BUFFER_TYPE_INDEX,0,RTC_FORMAT_UINT,4,idx.size());memcpy(i,idx.data(),4*idx.size());rtcSetGeometryMask(g,mask);rtcSetGeometryBuildQuality(g,q);rtcCommitGeometry(g);return g;}
static unsigned attach(RTCScene s,RTCGeometry g,unsigned id){rtcAttachGeometryByID(s,g,id);rtcReleaseGeometry(g);return id;}
static inline V cosHemi(V n,Rng&R){V t,b;basis(n,t,b);float r=sqrtf(R.f()),a=2*PI*R.f();return norm(t*(r*cosf(a))+b*(r*sinf(a))+n*sqrtf(std::max(0.f,1-r*r)));}
struct Img{int W,H;std::vector<V>c;std::vector<float>d;Img(int w,int h):W(w),H(h),c((size_t)w*h),d((size_t)w*h){}};
static void writeHalf(const char*fn,const Img&I){std::vector<uint16_t>o((size_t)I.W*I.H*3);const float*p=&I.c[0].x;size_t n=o.size();for(size_t i=0;i<n;i++)o[i]=_cvtss_sh(std::min(p[i],60000.f),0);std::string t=std::string(fn)+".tmp";FILE*f=fopen(t.c_str(),"wb");fwrite(o.data(),2,n,f);fclose(f);rename(t.c_str(),fn);}
