import cv2,sys,numpy as np
c=cv2.VideoCapture(sys.argv[1]);Y=[];P=None;D=[]
while True:
    ok,f=c.read()
    if not ok:break
    g=cv2.cvtColor(cv2.resize(f,(320,180),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2GRAY).astype(np.float32)/255
    lin=np.where(g<=.04045,g/12.92,((g+.055)/1.055)**2.4);Y.append(lin.mean());D.append(0 if P is None else np.abs(lin-P).mean());P=lin
    Y_=lin
Y=np.array(Y);D=np.array(D);print("frames",len(Y))
# flashes: pairs of opposing changes >=10% relative luminance (WCAG style) on the frame mean
ext=[Y[0]];idx=[0]
for i in range(1,len(Y)-1):
    if (Y[i]-Y[i-1])*(Y[i+1]-Y[i])<0: ext.append(Y[i]);idx.append(i)
t=[idx[i] for i in range(1,len(ext)) if abs(ext[i]-ext[i-1])>=.10 and min(ext[i],ext[i-1])<.8]
print("swings >=0.10 mean luminance at frames",t); print("max swings in any 1s:",max([sum(1 for a in t if s<=a<s+24) for s in range(len(Y))]+[0]))
print("black 390-399 max",Y[390:400].max(),"f389",Y[389].round(4),"f400",Y[400].round(4)); r=D/(np.maximum(Y,1e-3)); 
print("largest single-frame jumps:",sorted([(round(float(D[i]),3),i) for i in range(len(D))],reverse=True)[:14])
