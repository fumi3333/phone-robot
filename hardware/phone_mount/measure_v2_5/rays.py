"""解いたカメラを使い、2枚から位置を出す tri() と、1つの座標が分かっている点を1枚から出す at()。値は定規に合わせて 0.97 倍（mm）。"""
import numpy as np
from pathlib import Path
from scipy.spatial.transform import Rotation as Ro
S = 0.97
z = np.load(Path(__file__).with_name("cams_1229.npz")); f = float(z["f"]); vs = list(z["views"])
SZ = {"T1":(1908,4032),"T2":(1908,4032),"L":(4032,1908),"R":(4032,1908),"B":(4032,1908)}
def ray(v, u):
    c = z["C"][vs.index(v)]; Ri = Ro.from_rotvec(c[:3]).inv(); d = Ri.apply([(u[0]-SZ[v][0]/2)/f,(u[1]-SZ[v][1]/2)/f,1])
    return -Ri.apply(c[3:]), d/np.linalg.norm(d)
def at(v, u, ax, val):
    o, d = ray(v, u); i = "XYZ".index(ax); return np.round((o+d*(val/S-o[i])/d[i])*S, 1)
def tri(*a):
    A = np.zeros((3,3)); b = np.zeros(3); R = [ray(v,u) for v,u in a]
    for o,d in R: M = np.eye(3)-np.outer(d,d); A += M; b += M@o
    p = np.linalg.solve(A,b); return np.round(p*S,1), round(float(max(np.linalg.norm(np.cross(p-o,d)) for o,d in R))*S,1)
def px(v, X):
    c = z["C"][vs.index(v)]; q = Ro.from_rotvec(c[:3]).apply(np.atleast_2d(np.array(X,float))/S)+c[3:6]
    return np.c_[f*q[:,0]/q[:,2]+SZ[v][0]/2, f*q[:,1]/q[:,2]+SZ[v][1]/2]
