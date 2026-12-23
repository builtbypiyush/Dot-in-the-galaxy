#include "sceneA.h"
#ifdef SB
#include "sceneB.h"
#endif
#include <sys/stat.h>
#include <time.h>
int main(int c,char**v){ // render f0 f1 step W H spp outdir [grey]
  int f0=atoi(v[1]),f1=atoi(v[2]),st=atoi(v[3]),Wd=atoi(v[4]),Hd=atoi(v[5]),spp=atoi(v[6]);const char*dir=v[7];GREY=c>8&&atoi(v[8]);DEV=rtcNewDevice(nullptr);mkdir(dir,0755);bool a=false,b=false;(void)b;
  for(int f=f0;f<f1;f+=st){if(f>=390&&f<400||f>=716)continue;char fn[512];snprintf(fn,512,"%s/f%04d.half",dir,f);struct stat sb;if(stat(fn,&sb)==0&&sb.st_size==(long)Wd*Hd*6)continue;timespec t0,t1;clock_gettime(CLOCK_MONOTONIC,&t0);Img I(Wd,Hd);
    if(f<390){if(!a){initHuman();initA();a=true;}renderA(f,Wd,Hd,spp,I);}
#ifdef SB
    else{if(!b){initB();b=true;}renderB(f,Wd,Hd,spp,I);}
#endif
    writeHalf(fn,I);clock_gettime(CLOCK_MONOTONIC,&t1);fprintf(stderr,"f%d %.1fs\n",f,(t1.tv_sec-t0.tv_sec)+1e-9*(t1.tv_nsec-t0.tv_nsec));}}
