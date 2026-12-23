"""Full score and sound design, synthesised from nothing. 144 BPM, F# Phrygian, 18 bars, 30.000 s, 48 kHz stereo."""
import numpy as np, sys
from scipy.signal import lfilter, butter, sosfilt, fftconvolve
from numba import njit
SR=48000; BEAT=60/144; BAR=4*BEAT; S16=BEAT/4; N=int(30*SR)
rng=np.random.default_rng(144)
t_all=np.arange(N)/SR
F1=46.2493  # F#1
def semi(n,base=F1): return base*2**(n/12)
PHR=[0,1,3,5,7,8,10]          # F# G A B C# D E
def T(bar,beat=0,s16=0): return (bar-1)*BAR+beat*BEAT+s16*S16
buses={k:np.zeros((N,2)) for k in ["dry","room","lane","hall","kick","bass"]}
def add(bus,x,t,g=1.0,pan=0.0):
    i=int(round(t*SR)); x=np.asarray(x)
    if x.ndim==1:
        a=(pan+1)*np.pi/4; x=np.stack([x*np.cos(a),x*np.sin(a)],1)*1.2
    if i<0: x=x[-i:]; i=0
    n=min(len(x),N-i)
    if n>0: buses[bus][i:i+n]+=g*x[:n]
def env(n,a,d,p=1.0):
    t=np.arange(n)/SR; return np.minimum(1,t/max(a,1e-5))*np.exp(-np.maximum(0,t-a)/d)**p
def fade(x,a=.003,b=.01):
    x=x.copy(); na,nb=int(a*SR),int(b*SR)
    r=np.linspace(0,1,na); q=np.linspace(1,0,nb)
    if x.ndim==2: r=r[:,None]; q=q[:,None]
    x[:na]*=r; x[-nb:]*=q; return x
def bp(x,lo,hi,o=2): return sosfilt(butter(o,[lo,hi],'band',fs=SR,output='sos'),x,axis=0)
def lp(x,f,o=2): return sosfilt(butter(o,f,'low',fs=SR,output='sos'),x,axis=0)
def hp(x,f,o=2): return sosfilt(butter(o,f,'high',fs=SR,output='sos'),x,axis=0)
@njit(cache=True)
def svf(x,fc,q,mode):              # time-varying state-variable filter
    out=np.empty_like(x); a=0.0; b=0.0
    for i in range(len(x)):
        g=np.tan(np.pi*min(fc[i],20000.)/48000.); k=q[i]
        h=1/(1+g*(g+k)); v3=x[i]-b; v1=h*a+g*h*v3; v2=b+g*v1
        a=2*v1-a; b=2*v2-b
        out[i]=v2 if mode==0 else (v1 if mode==1 else x[i]-k*v1-v2)
    return out
@njit(cache=True)
def saw(f,ph0):                    # polyblep saw
    o=np.empty_like(f); p=ph0
    for i in range(len(f)):
        d=f[i]/48000.; p+=d
        if p>=1: p-=1
        v=2*p-1
        if p<d: u=p/d; v-=u+u-u*u-1
        elif p>1-d: u=(p-1)/d; v-=u*u+u+u+1
        o[i]=v
    return o
def smooth(a,b,t): x=np.clip((t-a)/(b-a),0,1); return x*x*(3-2*x)
def noise(n): return rng.standard_normal(n)
def ir(sec,decay,lo,hi,pre=.0,dens=1.0):
    n=int(sec*SR); t=np.arange(n)/SR; r=rng.standard_normal((n,2))*np.exp(-t/decay)[:,None]
    r=bp(r,lo,hi,1); r=np.vstack([np.zeros((int(pre*SR),2)),r]); return r/np.sqrt((r**2).sum(0)).mean()
IR_ROOM=ir(.5,.09,150,7000,.004); IR_HALL=ir(5.5,1.35,120,6500,.03)
IR_LANE=ir(1.6,.28,250,3800,.02)*.55
for d,g,p in [(.046,.8,-.7),(.083,.62,.8),(.129,.45,-.5),(.187,.33,.6),(.262,.22,-.8),(.35,.14,.5)]:   # slap between compound walls
    i=int(d*SR); IR_LANE[i,0]+=g*(1-p)/2*.5; IR_LANE[i,1]+=g*(1+p)/2*.5
flick=lambda f: np.prod([1-q[2]*np.exp(-(((f%40)-q[0])/q[1])**2) for q in [(6,1.3,.75),(10,1.0,.5),(23,2.2,.9),(28.5,1.0,.6),(31.5,.9,.45)]],axis=0)
fr=t_all*24
# ------------------------------------------------ squeeze: everything bends up in bars 9-10
bend=np.where((t_all<T(9))|(t_all>=T(11)),0,12*np.clip((t_all-T(9))/(T(10,3)-T(9)),0,1)**1.8)
rate=2**(bend/12)
def warp_phase(f): return np.cumsum(f*rate/SR)
# ---------- drone
g=smooth(0,2.5,t_all)*(.55+.45*smooth(T(5),T(9),t_all)); g=np.where(t_all<T(10,3),g,0)
L=np.zeros(N);R_=np.zeros(N)
for k,(m,a) in enumerate([(0,1),(12.06,.42),(11.93,.40),(7,.20),(-12,.55),(13.02,.10)]):
    f=semi(m)*(1+.0016*np.sin(2*np.pi*(.07+.03*k)*t_all+k)); s=np.sin(2*np.pi*warp_phase(f)+k)+.22*np.sin(4*np.pi*warp_phase(f)+k*2)
    L+=a*s*(1-.25*(k%2)); R_+=a*s*(1-.25*((k+1)%2))
dr=np.tanh(np.stack([L,R_],1)*.6)*(.8+.2*np.sin(2*np.pi*.11*t_all))[:,None]; add("dry",dr*g[:,None],0,.115)
# dissonant minor-second bowed layer (F# against G) creeping in
b2=(np.sin(2*np.pi*warp_phase(semi(36)*(1+.003*np.sin(2*np.pi*4.7*t_all))))+np.sin(2*np.pi*warp_phase(semi(37)*(1+.004*np.sin(2*np.pi*5.3*t_all)))))*(.6+.4*np.interp(t_all,np.arange(0,31,.25),rng.random(124)))
add("hall",np.stack([b2,np.roll(b2,900)],1)*(smooth(T(3,2),T(5),t_all)*np.where(t_all<T(10,3),1,0)*(1+1.8*smooth(T(8),T(10,3),t_all)))[:,None],0,.010)
# ---------- night bed: crickets, buzz, air
cr=np.zeros((N,2))
for f0,p,rt,ga in [(4150,-.8,2.05,.5),(4720,.7,2.6,.42),(3890,.2,1.7,.35),(5230,-.3,3.3,.2)]:
    ch=(np.sin(2*np.pi*rt*t_all)>.1).astype(float); ch=lp(ch,60,1)*(.5+.5*np.sin(2*np.pi*(38+4*rt)*t_all))**2
    s=np.sin(2*np.pi*f0*t_all+.4*np.sin(2*np.pi*31*t_all))*ch*(.65+.35*np.sin(2*np.pi*.13*t_all+f0)); cr+=ga*np.stack([s*(1-p)/2,s*(1+p)/2],1)
stop=1-.96*smooth(5.05,5.22,t_all)*(1-smooth(5.75,6.5,t_all))      # insects hold their breath with the camera
add("dry",cr*((1-smooth(T(5),T(8),t_all))*stop)[:,None],0,.040)
air=bp(noise(2*N).reshape(N,2),120,900,1); add("dry",air*((.7+.3*np.sin(2*np.pi*.09*t_all))*np.where(t_all<T(10,3),1,0)*(1-.6*smooth(T(7),T(8),t_all)))[:,None],0,.012)
def buzz(n0,t0):
    t=np.arange(n0)/SR; h=sum(np.sin(2*np.pi*100*k*t+k*k)*a for k,a in [(1,.5),(2,1),(3,.35),(4,.6),(6,.45),(8,.35),(11,.25),(14,.22),(19,.15),(27,.1)])
    return np.tanh(h*.9)+.30*bp(noise(n0),2500,8000,1)*(np.sin(2*np.pi*100*t)>.3)
bz=buzz(N,0); fl=flick(fr); a=np.where(t_all<4.0,fl,1)*(1-.45*smooth(3.0,4.2,t_all))*(1-smooth(4.99,5.05,t_all))
zapn=bp(noise(N),1500,9000,1)*np.where(t_all<4.0,np.clip(np.abs(np.gradient(fl))*SR/60,0,1),0)
add("dry",np.stack([bz*.8,bz],1)*a[:,None],0,.021); add("room",zapn,0,.05,.2)
# each lamp dies: relay clunk, falling whine, glass tick
for f,p,g_ in [(120,.25,.9),(210,-.35,1),(240,.35,1.15),(290,-.4,.9)]:
    n=int(.9*SR); t=np.arange(n)/SR; w=np.sin(2*np.pi*np.cumsum(2100*np.exp(-t*5)+90)/SR)*np.exp(-t*6)*.35
    c=bp(noise(n),300,2600,1)*np.exp(-t*55)*1.6+np.sin(2*np.pi*np.cumsum(140*np.exp(-t*20)+48)/SR)*np.exp(-t*11)*1.3+hp(noise(n),6000)*np.exp(-t*90)*.5
    add("lane",fade(c+w),f/24,.20*g_,p); add("dry",fade(c+w),f/24,.10*g_,p)
# ---------- distant dog
def bark(d,f0):
    n=int(d*SR); t=np.arange(n)/SR; f=f0*(1+.55*np.sin(np.pi*np.clip(t/d,0,1))**.7)*(1+.02*np.sin(2*np.pi*27*t)); s=saw(f,0.)+.5*noise(n)
    s=bp(s,480,900,1)*1.2+bp(s,1150,1700,1)*.8; return fade(s*np.sin(np.pi*np.clip(t/d,0,1))**.6)
for t0,d,f0,g_ in [(.92,.17,300,1),(1.21,.14,320,.8),(2.62,.19,285,.9),(4.02,.15,310,.7),(4.25,.13,330,.6),(4.47,.36,270,.75)]:
    b=lp(bark(d,f0),1700); add("hall",b,t0,.055*g_,-.55); add("lane",b,t0,.045*g_,-.55)
# ---------- footsteps, locked to the grid (frames)
def step(run,sd):
    r=np.random.default_rng(sd); n=int(.28*SR); t=np.arange(n)/SR; z=r.standard_normal(n)
    heel=np.sin(2*np.pi*np.cumsum(95*np.exp(-t*30)+58)/SR)*np.exp(-t*38)*1.0; click=bp(z,900,3800,1)*np.exp(-t*120)*1.1
    d=.03 if run else .085; tt=np.maximum(0,t-d); scr=bp(z,1800,6500,1)*np.exp(-tt*42)*(t>d)*.45; grit=hp(z,5000)*(r.random(n)>.985)*np.exp(-t*16)*1.1
    return fade(heel*(1.5 if run else 1)+click+scr+grit,.0005,.02)
steps=[(f,0) for f in range(0,121,15)]+[(150,0)]+[(f,1) for f in range(160,240,10)]+[(240+7.5*k,2) for k in range(0,11)]
for i,(f,m) in enumerate(steps):
    s=step(m==2,i); p=.10*(-1)**i; far=[np.interp(f,[0,80,120,150],[.40,.42,.85,.85]),1.05,1.25][m]
    if m==2:
        far*=np.interp(f,[240,290,320],[1.15,1.5,1.2]); th=np.arange(int(.22*SR))/SR; add('dry',fade(np.sin(2*np.pi*np.cumsum(70*np.exp(-th*18)+44)/SR)*np.exp(-th*19)),f/24,.30*far,p)
        if i==len(steps)-7: sc=bp(noise(int(.26*SR)),700,4200,1)*np.sin(np.pi*np.linspace(0,1,int(.26*SR)))**1.2; add('dry',fade(sc),f/24-.03,.20,p); add('lane',fade(sc),f/24-.03,.22,p)
    add("dry",s,f/24,.20*far,p); add("lane",s,f/24,.30*far,p)
# heartbeat 72 BPM, lub on beats 1 and 3
def lub(f1,g1,d=.10):
    n=int(.35*SR); t=np.arange(n)/SR; return fade(np.sin(2*np.pi*np.cumsum(f1*(1+.9*np.exp(-t*45)))/SR)*np.exp(-t/d)*g1+lp(noise(n),180)*np.exp(-t*50)*.5,.004,.03)
for bar in range(1,5):
    for b in (0,2):
        g_=np.interp(bar+b/4,[1,3,5],[.42,.72,1.0]); add("dry",lub(47,1),T(bar,b),.42*g_); add("dry",lub(56,.7,.07),T(bar,b)+.165,.32*g_)
# breath of the thing behind her (very low, in the freeze) and her own breathing
def breath(d,inh,sd,br=1):
    r=np.random.default_rng(sd); n=int(d*SR); t=np.arange(n)/SR; z=r.standard_normal(n); e=np.sin(np.pi*(t/d)**(.75 if inh else .55))**1.4
    f=np.interp(t,[0,d*.4,d],[900,1700,1300] if inh else [1500,1050,700])*br
    return fade((svf(z,f,np.full(n,.35),1)*.9+svf(z,f*2.35,np.full(n,.3),1)*.55+hp(z,5200)*.10)*e,.01,.03)
add("dry",lp(breath(1.05,False,71,.36),700),5.32,.34,-.1); add("room",lp(breath(1.05,False,71,.36),700),5.32,.20,-.1)
tb=T(5,1); k=0
while tb<T(9):
    per=np.interp(tb,[T(5),T(7),T(9)],[.83,.625,.42]); g_=np.interp(tb,[T(5),T(7),T(9)],[.06,.125,.16]); d=per*.44
    add("room",breath(d,True,k,1.15),tb,g_*.7,.06); add("dry",breath(d,True,k,1.15),tb,g_*.6,.06)
    ex=breath(d*1.05,False,k+99,1.1); nn=len(ex); tt=np.arange(nn)/SR
    ex=ex+(.10*np.interp(tb,[T(7),T(8)],[0,1]))*bp(saw(np.full(nn,330.)*(1+.05*np.sin(2*np.pi*6*tt)),0.),700,2200,1)*np.sin(np.pi*tt/tt[-1])**2
    add("room",ex,tb+per*.5,g_*.85,.06); add("dry",ex,tb+per*.5,g_*.7,.06); tb+=per; k+=1
# slow-motion breath and cloth in bars 9-10
for t0,d,i in [(T(9,.2),1.0,True),(T(9,3),1.1,False),(T(10,1.4),.62,True)]: add("hall",breath(d,i,int(t0*10),.62),t0,.13)
# ---------- kick
def kick(cut=None,hard=1.0,f_end=46.25,tail=.17):
    n=int(.36*SR); t=np.arange(n)/SR; f=f_end+175*np.exp(-t*42)*hard+850*np.exp(-t*330)*hard; s=np.sin(2*np.pi*np.cumsum(f)/SR)*np.where(t<.02,1,np.exp(-(t-.02)/tail)); s=np.tanh(s*1.9*hard)*.95
    s+=hp(noise(n),2500)*np.exp(-t*420)*.42*hard
    if cut: s=lp(s,cut)
    return fade(s,.0004,.06)
kicks=[]
for bar in range(5,11):
    for b in range(4):
        if bar==10 and b==3: continue
        x=(bar-5)+b/4; cut=float(np.interp(x,[0,2,4,5.7],[130,210,900,260])); fe=46.25*2**(float(np.interp(T(bar,b),t_all[::480],bend[::480]))/12)
        add("kick",kick(cut,.75,fe),T(bar,b),float(np.interp(x,[0,2,4,5.7],[.55,.72,.80,.55]))); kicks.append(T(bar,b))
K=kick(None,1.12)
for bar in range(11,18):
    for b in range(4): add("kick",K if not 14<=bar<=15 else kick(6500,1.0),T(bar,b),.98 if not 14<=bar<=15 else .84); kicks.append(T(bar,b))
add("kick",K,T(18),.95); add("hall",K,T(18),.5); kicks.append(T(18))
# ---------- rolling bass on 2nd, 3rd, 4th 16ths
root={5:0,6:0,7:0,8:1,9:0,10:1,11:0,12:0,13:1,14:0,15:0,16:0,17:1}
def bnote(f,cut,q,d=S16*.86,drive=2.2):
    n=int(d*SR); t=np.arange(n)/SR; ff=np.full(n,f); s=-.75*saw(ff,.0)+.35*np.sign(np.sin(2*np.pi*np.cumsum(ff)/SR))
    c=cut*(.22+.78*np.exp(-t*30)); s=svf(s,c+f,np.full(n,q),0); s=.85*np.tanh(s*drive)/np.tanh(drive)+.40*np.sin(2*np.pi*np.cumsum(ff)/SR); return fade(s*np.exp(-t*3.5),.0015,.008)
for bar in range(5,18):
    for b in range(4):
        if bar==10 and b==3: continue
        for s in (1,2,3):
            tt=T(bar,b,s); x=(bar-5)+(b+s/4)/4
            if bar<11:
                cut=float(np.interp(x,[0,2,4,6],[95,330,1900,3300])); g_=float(np.interp(x,[0,.6,2,4,6],[0,.20,.40,.50,.46])); q=.55
            elif bar<14: cut,g_,q=2300+500*np.sin(b*1.3+bar),.50,.42
            elif bar<16: cut,g_,q=520,.24,.7
            else: cut,g_,q=2900,.51,.40
            m=root[bar]+(12 if (bar in(12,16) and b==3 and s==3) else 0)
            f=semi(m)*2**(float(np.interp(tt,t_all[::480],bend[::480]))/12); add("bass",bnote(f,cut,q),tt,g_)
# bars 7-8 bass fills the full sixteenth grid lightly
for bar in (7,8):
    for b in range(4): add("bass",bnote(semi(root[bar]),1300,.5),T(bar,b,0)+.0,.16)
# ---------- acid line
patA=[0,None,12,0,1,None,0,15,12,None,1,0,13,12,None,7]; patB=[0,12,0,1,None,15,12,13,0,None,19,12,8,7,1,12]; patC=[12,0,24,12,13,None,1,12,0,20,19,12,15,13,12,1]
def acid(bars,pats,lo,hi,g_,oct_=24,qlo=.18,bus="dry"):
    t0=T(bars[0]); n=int(round((T(bars[-1]+1)-t0)*SR)); f=np.zeros(n); e=np.zeros(n); ac=np.zeros(n); last=semi(oct_)
    for bi,bar in enumerate(bars):
        P=pats[bi%len(pats)]
        for s in range(16):
            if bar==10 and s>=12: break
            i=int(round((T(bar,0,s)-t0)*SR)); j=int(round((T(bar,0,s+1)-t0)*SR)) ; m=P[s]
            if m is None: f[i:j]=last; continue
            nf=semi(oct_+m); sl=s in(3,7,10,14); tt=np.arange(j-i)/SR
            f[i:j]=nf+(last-nf)*np.exp(-tt*(28 if sl else 900)); last=nf; e[i:j]=np.minimum(1,tt/.002)*np.exp(-tt*(4 if sl else 11)); ac[i:j]=1.0 if s in(0,3,6,10,12,15) else .45
    f[f==0]=last; tt=t0+np.arange(n)/SR; f=f*2**(np.interp(tt,t_all[::240],bend[::240])/12)
    x=saw(f,0.); sweep=np.linspace(0,1,n); wob=.5+.5*np.sin(2*np.pi*tt/BAR/1.5); base=lo*(hi/lo)**(sweep if bars[0]<11 else .30+.70*wob)
    pe=np.zeros(n)
    y=svf(x,np.clip(base*(1+3.2*e*ac),60,15000),np.full(n,qlo),0); y=np.tanh(y*2.6)*.8; y=hp(y,170)*(.22+.78*np.minimum(1,e*1.6))
    dl=int(S16*3*SR); st=np.zeros((n+dl*4,2)); st[:n]+=y[:,None]
    for k_ in range(1,4): st[dl*k_:dl*k_+n,k_%2]+=y*.34*.6**(k_-1)
    if bars[-1]==10: st=st[:int((T(10,3)-t0)*SR)]; st=fade(st,.001,.004)
    add(bus,st,t0,g_)
acid([7,8,9,10],[patA,patB,patA,patC],260,5200,.105); acid([11,12,13],[patA,patC,patB],420,5200,.155); acid([16,17],[patC,patB],520,7000,.160)
# off-beat hats and a clap
def hat(d,sd): r=np.random.default_rng(sd); n=int(.2*SR); return fade(hp(r.standard_normal((n,2)),7600)*np.exp(-np.arange(n)/SR/d)[:,None],.0005,.02)
for bar in [8,9,10,11,12,13,14,15,16,17]:
    for b in range(4):
        if bar==10 and b==3: continue
        lv={8:.05,9:.07,10:.09,14:.06,15:.06}.get(bar,.15); add("dry",hat(.045,bar*4+b),T(bar,b,2),lv)
        if bar in(11,12,13,16,17):
            for s in(1,3): add("dry",hat(.014,bar*9+b*3+s),T(bar,b,s),.07)
            if b%2: n=int(.3*SR); z=bp(noise(2*n).reshape(n,2),900,5200,1)*(np.exp(-np.arange(n)/SR*24))[:,None]; add("room",fade(z,.0005,.03),T(bar,b),.17); add("dry",fade(z,.0005,.03),T(bar,b),.10)
# stereo zaps
def zap(d,a,b_,sd):
    n=int(d*SR); t=np.arange(n)/SR; f=b_+(a-b_)*np.exp(-t*(9/d)*.6); s=np.sin(2*np.pi*np.cumsum(f*(1+.35*np.sin(2*np.pi*np.cumsum(f*.51)/SR)))/SR); return fade(np.tanh(1.6*s)*np.exp(-t*(3.2/d)),.001,.02)
for bar,b,s,p,a in [(11,1,2,-1,6400),(11,3,2,1,7800),(12,0,2,1,5200),(12,2,3,-1,8800),(12,3,3,1,6100),(13,1,2,-1,9300),(13,2,2,1,7000),(13,3,0,-1,10500),(13,3,2,1,11500),(16,1,2,1,7000),(16,3,2,-1,9000),(17,0,3,1,6000),(17,2,2,-1,8500),(17,3,2,1,10800)]:
    z=zap(.26,a,110,0); add("dry",z,T(bar,b,s),.105,p*.95); add("hall",z,T(bar,b,s),.05,-p*.9)
# ---------- riser, reversed whispers
n=int((T(10,3)-T(7))*SR); u=np.arange(n)/n; z=noise(2*n).reshape(n,2); rs=np.stack([svf(z[:,c],250*(36**u),np.full(n,.30),1) for c in(0,1)],1)*(u**2.2)[:,None]
tn=saw(semi(24)*2**(u**1.5*3),0.)*.22*u**2+saw(semi(25)*2**(u**1.5*3),.4)*.22*u**2; tn=svf(tn,300*(30**u),np.full(n,.4),0)
trem=1-.45*(.5+.5*np.sign(np.sin(2*np.pi*np.cumsum(np.interp(u,[0,.5,1],[2.4,4.8,19.2]))/SR)))*smooth(.4,.6,u); trem=lp(trem,90,1)
add("dry",fade((rs+tn[:,None])*trem[:,None],.05,.004),T(7),.135)
r2=np.random.default_rng(9)
def whisper(d,sd):   # formant noise with syllable shapes that belong to no language, then reversed
    r=np.random.default_rng(sd); n=int(d*SR); t=np.arange(n)/SR; z=r.standard_normal(n); k=int(d*7); kt=np.linspace(0,d,k+1); F=[np.interp(t,kt,r.uniform(a,b,k+1)) for a,b in[(350,850),(1000,2300),(2500,3400)]]
    am=np.interp(t,np.linspace(0,d,k*3+1),r.random(k*3+1)**1.6); s=sum(svf(z,f,np.full(n,.12),1)*g_ for f,g_ in zip(F,[1,.8,.5]))+hp(z,5500)*.25*np.interp(t,np.linspace(0,d,k*2+1),r.random(k*2+1)**4)
    return fade((s*am*np.exp(-t/d*1.2))[::-1].copy(),.02,.02)
for i in range(13):
    t0=np.interp(i,[0,12],[T(7),T(10,.8)]); w=whisper(r2.uniform(.5,.95),i+40); w=w[:max(0,int((T(10,3)-t0)*SR))]; p=(-1)**i*r2.uniform(.55,1); add("dry",w,t0,.055*(1+i*.09),p); add("room",w,t0,.05,-p*.4)
# hair: dry silky whips in slow motion
for t0,p,d in [(T(9,.1),-.6,.8),(T(9,1.6),.7,.9),(T(9,3.1),-.4,.8),(T(10,.9),.5,.75),(T(10,1.9),-.7,.45)]:
    n=int(d*SR); t=np.arange(n)/SR; s=svf(noise(n),900+3800*np.sin(np.pi*t/d)**2,np.full(n,.5),1)*np.sin(np.pi*t/d)**2; add("dry",fade(s),t0,.12,p); add("hall",fade(s),t0,.05,-p)
# strands dragging over the lens: close, dry, tiny ticks
for g in range(13):
    t0=(321.5+g*4.4)/24; d=np.interp(g,[0,12],[12,8.5])/24; n=int(d*SR); t=np.arange(n)/SR; e=np.sin(np.pi*t/d)**1.2; s=hp(noise(n),3200)*.35*e+hp(noise(n),2000)*(rng.random(n)>.9965)*3.2*e; p=np.linspace(-.8,.8,n)*(-1 if g*7%3==0 else 1); add("dry",fade(np.stack([s*(1-p)/2,s*(1+p)/2],1)),t0,.15)
# electric hum running along the strands
n=int((T(10,3)-T(9,2))*SR); t=np.arange(n)/SR; e=(t/t[-1])**1.6; el=np.tanh(3*np.sin(2*np.pi*np.cumsum(100*2**(e*1.2))/SR))*(.5+.5*np.sin(2*np.pi*np.cumsum(7+16*e)/SR)); add("dry",fade(np.stack([el,np.roll(el,300)],1)*e[:,None],.02,.003),T(9,2),.060)
# ---------- the drop: impact, sub, and a noise bloom
n=int(2.4*SR); t=np.arange(n)/SR; im=np.sin(2*np.pi*np.cumsum(46.25+70*np.exp(-t*9))/SR)*np.exp(-t*2.0)*.8; add("dry",fade(im,.0004,.1),T(11),.30)
bm=np.tanh(2.6*np.sin(2*np.pi*np.cumsum(36+150*np.exp(-t*13))/SR))*np.exp(-t*1.5); add('dry',fade(bm,.0004,.2),T(11),.30); cb=bp(noise(2*n).reshape(n,2),180,3200,1)*np.exp(-t*14)[:,None]; add('dry',fade(cb,.0003,.1),T(11),.42); add('hall',fade(cb,.0003,.1),T(11),.26)
z=hp(noise(2*n).reshape(n,2),1500)*np.exp(-t*2.3)[:,None]; add("dry",fade(z,.0004,.1),T(11),.12); add("hall",fade(z,.0004,.1),T(11),.10); add("dry",fade(z,.0004,.1),T(16),.055)
# reverse suck into the bar-16 return
n=int(BEAT*2*SR); u=np.arange(n)/n; add("dry",fade(hp(noise(2*n).reshape(n,2),900)*(u**3)[:,None],.01,.004),T(16)-BEAT*2,.10)
# drop pads: two octaves of F# / G shimmer
n=int(3*BAR*SR); t=np.arange(n)/SR; pd=np.zeros((n,2))
for m,a in [(24,1),(31,.6),(36,.7),(37,.25),(39,.4)]:
    for d_ in(-.006,.005): f=np.full(n,semi(m)*(1+d_)); s=saw(f,rng.random()); pd[:,0 if d_<0 else 1]+=a*s
pd=lp(pd,1900)*(.55+.45*np.sin(2*np.pi*t/BAR/2-1.2))[:,None]; add("hall",fade(pd,.02,.3),T(11),.026)
# ---------- arctic: glass bells, wind, ice
def bell(f,d=1.8):
    n=int(d*SR); t=np.arange(n)/SR; return fade(sum(a*np.sin(2*np.pi*f*r_*t+a*5)*np.exp(-t*dd) for r_,a,dd in[(1,1,2.2),(2.756,.55,3.4),(5.404,.32,5.5),(8.93,.18,9),(1.004,.6,2.0)]),.0008,.05)
bm=[36,43,37,48,44,36,51,49,39,48,43,37,36,44,49,55]
for i in range(32):
    if i%4==3 and i%8!=7: continue
    tt=T(14)+i*S16*1.0; m=bm[(i*5)%16]
    if i%2==0 or i%8==7: b=bell(semi(m)); add("hall",b,tt,.050,.8*np.sin(i*1.9)); add("dry",b,tt,.034,.8*np.sin(i*1.9))
n=int((2*BAR+1.2)*SR); t=np.arange(n)/SR; w=np.stack([svf(noise(n),760+420*np.sin(2*np.pi*.31*t+c)+230*np.sin(2*np.pi*.83*t+2*c),np.full(n,.22),1) for c in(0,1.3)],1)*(smooth(0,.5,t)*(1-smooth(t[-1]-1.3,t[-1],t)))[:,None]; add("dry",w,T(14)-.1,.085)
for i in range(26):
    t0=T(14)+ (rng.random()**1.4)*BAR*1.75; n=int(.35*SR); t=np.arange(n)/SR; f0=rng.uniform(500,2600); s=(noise(n)*np.exp(-t*160)*1.2+np.sin(2*np.pi*np.cumsum(f0*(1+2.2*np.exp(-t*55)))/SR)*np.exp(-t*30)); p=rng.uniform(-1,1); add("dry",fade(s,.0003,.02),t0,.065*rng.uniform(.4,1.2),p); add("hall",fade(s,.0003,.02),t0,.05,p)
n=int(1.1*SR); t=np.arange(n)/SR; add("hall",fade(np.sin(2*np.pi*np.cumsum(3200*np.exp(-t*3.2)+120)/SR)*np.exp(-t*3)*.6,.001,.1),T(14),.12)   # frost front crack: long sheet-ice pew
add("hall",fade(np.sin(2*np.pi*np.cumsum(2300*np.exp(-t*3.6)+90)/SR)*np.exp(-t*3)*.6,.001,.1),T(15,1),.09,.5)
# ---------- space lead-in chord for bars 16-18
n=int(3*BAR*SR); t=np.arange(n)/SR; pd=np.zeros((n,2))
for m,a in [(12,1),(24,.8),(31,.6),(36,.6),(43,.35),(49,.18)]:
    for d_ in(-.007,.006): pd[:,0 if d_<0 else 1]+=a*saw(np.full(n,semi(m)*(1+d_)),rng.random())
pd=lp(pd,2400)*(smooth(0,.2,t)*(1-smooth(2*BAR,2.35*BAR,t)))[:,None]; add("hall",pd,T(16),.030)
# last bar: only the lamp is left
n=int((716/24-T(18))*SR); t=np.arange(n)/SR; f=(T(18)+t)*24-680; bz=buzz(n,0); a=smooth(28.75-T(18)-.05,28.75-T(18)+.25,t)*flick(f); zz=np.clip(np.abs(np.gradient(flick(f)))*SR/60,0,1)*bp(noise(n),1500,9000,1)
add("dry",fade(np.stack([bz,bz*.9],1)*a[:,None]+.8*(zz*a)[:,None],.01,.0008),T(18),.045)
# ================= mix ==================
def conv(x,h): return np.stack([fftconvolve(x[:,c],h[:,c])[:N] for c in(0,1)],1)
duck=np.ones(N)
for k_ in kicks:
    i=int(k_*SR); n=min(int(.20*SR),N-i); t=np.arange(n)/SR; dep=.75 if k_>=T(11) else .45; duck[i:i+n]=np.minimum(duck[i:i+n],1-dep*np.exp(-t*17))
wet_tail=np.where(t_all<T(18),1,1)
bass=buses["bass"].copy(); m=lp(bass.mean(1),150); bass=hp(bass,150)+m[:,None]
hall_in=buses["hall"]+.06*np.where((t_all>=T(18)-.42)[:,None],buses["dry"]+buses["kick"]*.4,0)*(t_all<T(18)+.3)[:,None]
mix=buses["dry"]*(.45+.55*duck)[:,None]+bass*duck[:,None]+buses["kick"]+conv(buses["room"],IR_ROOM)*.9+conv(buses["lane"],IR_LANE)*1.0
hall=conv(hall_in,IR_HALL)*2.6*(.5+.5*duck)[:,None]; hall*= (1-smooth(T(18,2),716/24-.35,t_all))[:,None]; mix+=hall
i0,i1=int(round(390/24*SR)),int(round(400/24*SR)); mix[i0-96:i0]*=np.linspace(1,0,96)[:,None]
pre=mix[:i0]; post=mix[i1:].copy()
# hall tail from before the silence must not leak past it: subtract by re-rendering hall from post-drop input only
h2=hall_in.copy(); h2[:i1]=0; hp_=conv(h2,IR_HALL)*2.6*(.5+.5*duck)[:,None]*(1-smooth(T(18,2),716/24-.35,t_all))[:,None]
d2=buses["room"].copy(); d2[:i1]=0; l2=buses["lane"].copy(); l2[:i1]=0
dry2=buses["dry"]*(.45+.55*duck)[:,None]+bass*duck[:,None]+buses["kick"]+conv(d2,IR_ROOM)*.9+conv(l2,IR_LANE)+hp_
mix[i0:i1]=0; mix[i1:]=dry2[i1:]
mix[int(716/24*SR):]=0
# section levels: quiet lane, loud drop
lev=np.interp(t_all,[0,T(5),T(7),T(9),T(10),T(10,3),T(11)-1e-6,T(11),T(14),T(14)+.1,T(16),T(16)+.01,30],[1.25,1.25,.76,.72,.40,.32,.32,1.12,1.0,1.05,1.05,1.0,1.0]); mix*=lev[:,None]
mix=hp(mix,24)
thin=smooth(T(9,2),T(10,2.6),t_all)*(t_all<T(10,3)); mix=mix*(1-thin)[:,None]+hp(mix,210)*thin[:,None]   # the floor drops out before the black
mix[i0:i1]=0
mix[i0-480:i0]*=np.linspace(1,0,480)[:,None]
# bus glue + soft limiter
x=mix*.92; pk=np.abs(x).max(1); w=int(.003*SR)
from scipy.ndimage import maximum_filter1d, uniform_filter1d
gr=1/np.maximum(1,maximum_filter1d(pk,2*w+1)/.93); gr=uniform_filter1d(gr,2*w+1); x=x*gr[:,None]; x=np.tanh(x*1.04)/np.tanh(1.04)*.84; x[i0:i1]=0; x[int(716/24*SR):]=0
import wave
o=(np.clip(x,-1,1)*32767+rng.uniform(-.5,.5,x.shape)*(np.abs(x)>0)).astype('<i2'); wv=wave.open(sys.argv[1],'wb'); wv.setnchannels(2); wv.setsampwidth(2); wv.setframerate(SR); wv.writeframes(o.tobytes()); wv.close()
for b in range(1,19):
    s=x[int(T(b)*SR):int(T(b+1)*SR)]; print(f"bar {b:2d} rms {20*np.log10(np.sqrt((s**2).mean())+1e-9):6.1f} dB  peak {np.abs(s).max():.2f}  lim {gr[int(T(b)*SR):int(T(b+1)*SR)].min():.2f}")
print("silent gap max",np.abs(x[i0:i1]).max(),"first drop sample >0.1 at frame",(i1+np.argmax(np.abs(x[i1:]).max(1)>.1))/SR*24)
