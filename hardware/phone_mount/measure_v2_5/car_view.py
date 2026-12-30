"""回せる3D（car_view.html）を作る。車体（car_detailed）＋治具 v3.8 ＋スマホの目安。外部の部品は読み込まない。"""
import json, base64; from pathlib import Path
import numpy as np
from build123d import import_step, Pos, Rot, Box, fillet, Axis, GeomType
H = Path(__file__).resolve().parent
D = json.loads((H/"car_detailed_mesh.json").read_text(encoding="utf-8"))
b64 = lambda a, t: base64.b64encode(np.array(a, t).tobytes()).decode()
def pack(n, c, s, g):
    v, t = s.tessellate(.06, .25); E = []
    for e in s.edges():
        k = 1 if e.geom_type == GeomType.LINE else 10; q = [tuple(e.position_at(j/k)) for j in range(k+1)]
        for a, b in zip(q, q[1:]): E += [a, b]
    return dict(n=n, c=c, g=g, v=b64([tuple(q) for q in v], "<f4"), i=b64(t, "<u4"), e=b64(E, "<f4"))
# 番号と色。会話で「8の右」のように場所を指せるようにする。[番号, 名前, 色, 部品名の条件, 札の位置（左右ある物は x>0 の側だけ書く）]
ZONE = [["1","前のバンパー","#6f8fa8","前のバンパー|前の張り出し板",[[0,215,4]]],["2","前のカバー","#7f9bd1","前のカバー",[[0,180,27]]],["3","操舵の箱","#9b7fc4","操舵の箱",[[8,160,36]]],
 ["4","前の四角いへこみ","#e08a9b","前の四角いへこみ",[[-19,162,3]]],["5","前のネジ台","#d9b63a","前のネジ台",[[29.7,148.6,21]]],["6","前のくぼみの床","#5fb58a","前のくぼみの床",[[40,146,0]]],
 ["7","電池ボックス","#5f86c9","前の箱",[[0,130,33]]],["8","わきの低い箱","#7cc3d6","低い箱",[[34,125,15]]],["9","中のネジ台","#c98f2e","中のネジ台",[[28.9,114.7,27]]],["10","わきの枠","#9aa68a","わきの枠",[[44,121,3]]],["11","耳","#d2553b","耳",[[51,84,14]]],
 ["12","まん中の床","#8fc27a","まん中の床",[[36,68,3]]],["13","モーターまわり","#a48f7d","モーター|銀の金具",[[0,68,37]]],["14","2つ穴の台","#8d78d6","2つ穴の台",[[0,24,55]]],["15","後ろのケース","#4f7ea8","後ろのケース",[[23,50,21.5]]],
 ["16","後ろの床","#b5a24e","後ろの床",[[36,46,5]]],["17","後ろのバンパー","#6f8fa8","後ろのバンパー",[[0,-5,6]]],["18","前輪","#4a4e54","前輪. タイヤ",[[45,187.7,27]]],["19","後輪","#4a4e54","後輪. タイヤ",[[49,29.6,27]]],["20","ESP32","#15181c","ESP32 基板",[[2,132,46]]],["21","赤い基板","#b3202e","MX1508 赤い基板",[[25,90,58]]]]
MARK = [["A","前の足",[[41.5,143.5,8]]],["B","腕",[[33,125,39]]],["C","斜めの支え",[[33,73,52]]],["D","前の板",[[24,64.6,100]]],["E","後ろの板",[[29,29.5,95]]],["F","天井",[[0,62,128]]],["G","まん中の足",[[35,63,14]]],["H","後ろの足",[[33,9,18]]],["I","ケーブルを巻く突起",[[38.5,90,57]]]]
import re
LIGHT = {"#33383f": "#7d8691", "#3b4149": "#8a939e", "#4b535e": "#a7afb9"}
def col(d): return next((z[2] for z in ZONE if re.search(z[3], d["n"])), LIGHT.get(d["c"], d["c"]))
for d in D:   # 12/29の定規入りの真上の写真に合わせて 1.02 倍
    for q in "ve": d[q] = b64(np.frombuffer(base64.b64decode(d[q]), "<f4")*1.02, "<f4")
for d in D: d["g"] = "car"; d["c"] = col(d)
D.append(pack("治具 v3.8", "#ff8a1f", import_step(str(H.parent/"rc_phone_mount_v3_8_solid.step")).solids()[0], "mount"))
import sys, math; sys.path.insert(0, str(H.parent/"Fusion360_Script/RCPhoneMount_v3_8")); import mount_v3_8_geometry as GEO
AT = Pos(0, *GEO.P0)*Rot(-math.degrees(GEO.TILT), 0, 0)   # 谷に差した向き。u=前、v=上
ph = Box(162.3, 7.9, 77.2); ph = fillet(ph.edges().filter_by(Axis.Y), 6); D.append(pack("スマホ Note 10+（ケースなし162.3×77.2×7.9）", "#79c7ff", AT*Pos(0, 4, 38.6)*ph, "phone"))
import car_detailed as CD; D.append(pack("ケーブル1mの余り（太さ4、6周の目安）", "#e9edf2", CD.cable(GEO), "phone"))
from build123d import Cylinder, Plane, Vector, Compound, extrude, Circle
def rope(P, r): return Compound(children=[extrude(Plane(Vector(*a), z_dir=Vector(*b)-Vector(*a))*Circle(r), (Vector(*b)-Vector(*a)).length) for a, b in zip(P, P[1:])])
for s in (-1, 1): D.append(pack("元のネジ（中と前。外さない）", "#e2c044", Compound(children=[Pos(s*x, y, z+2.6+.7)*Cylinder(2.2, 1.4) for x, y, z in ((28.9, 114.7, 25.9), (29.7, 148.6, 20.1))]), "mount"))
D.append(pack("背面カメラの目安（位置は未実測）", "#1b1e22", Compound(children=[AT*Pos(x, 8.2, 67)*Rot(90, 0, 0)*Cylinder(5, 1) for x in (-68, -54.5, -41)]), "phone"))   # 画面側（後ろ）から見て左上
D.append(pack("横へ抜けるのを止める輪ゴム1本", "#7a4fc0", rope([(82.2,47.8,68), (35,65.6,68), (-35,65.6,68), (-82.2,47.8,68), (-82.2,38,68), (-34,28.6,68), (34,28.6,68), (82.2,38,68), (82.2,47.8,68)], .9), "phone"))
DIM = [  # 始点, 終点, 文字, 出す向き（i=斜め t=上 s=横 b=後ろ）。座標は 1.02 倍後。「実測」は定規、それ以外の車体は写真から、治具は設計値
 [(66,-8.8,-15),(66,234,-15),"車体の全長 約243","it"], [(-57.5,-14,-14),(57.1,-14,-14),"タイヤの外から外 約115","itb"], [(66,29.6,5.6),(66,188.2,5.6),"前後の車軸 約159","s"], [(66,-8.8,-28),(66,234,-28),"車体の全長 約243","s"],
 [(60,2,-14.8),(60,2,26),"タイヤの直径 約41","s"], [(45,160,-1.5),(45,160,127.9),"治具の高さ 129","is"], [(45,6.2,136),(45,153,136),"治具の前後 147","is"], [(-41.5,160,132),(41.5,160,132),"治具の幅 83","i"], [(-41.5,157,39),(41.5,157,39),"治具の幅 83","t"],
 [(45,40.5,95),(45,53.6,95),"スマホの溝 13","s"], [(45,70,37.3),(45,70,121.9),"溝の高さ 85","s"], [(48,92,60),(48,145,60),"ケーブルを巻く間隔 53","ts"],
 [(-30.5,148.6,60),(30.5,148.6,60),"前のネジの間隔 61（実測）","t"], [(-30.5,114.7,60),(30.5,114.7,60),"中のネジの間隔 61（実測）","t"], [(-43,100,60),(43,100,60),"電池まわりの下の箱 86（実測）","t"], [(-26.5,131,60),(26.5,131,60),"電池ボックスの幅 53（実測）","t"],
 [(-28.9,66,130),(28.9,66,130),"後ろのケースの幅 約58","t"], [(-41.5,0,133),(41.5,0,133),"治具の幅 83","b"], [(-39.7,0,30),(39.7,0,30),"後輪の内側どうし 約79","b"], [(-23.6,0,62),(17.6,0,62),"2つ穴の台の幅 約41","b"], [(-64,0,0),(-64,0,57.9),"2つ穴の台の高さ 約58","b"], [(66,0,-1.5),(66,0,127.9),"治具の高さ 129","b"]]
INFO = {"後ろの床":"高さ 約2.4","まん中の床":"丸い受けと四角い穴がある","わきの枠":"車体のふち。わきの低い箱はこの内側に収まる","前のくぼみの床":"高さ 約-1.5。前のネジ台の上から約21（実測）","前の四角いへこみ":"床は前のくぼみとほぼ同じ高さ。底にネジ。低い仕切りの高さは目安","耳（穴つき）":"穴の間隔 約98。右の穴に黒い線が通っているので治具では使わない","後ろのケース":"幅55.6×奥行49、上面の高さ20.5。治具の前と後ろの板の下端が載る","モーターのカバー":"幅33×奥行22、高さ35.6。後ろ側は端から端まで1枚の斜面で、2つ穴の台の前の面と「レ」の形の谷になる（谷底の高さ 約30、斜面の上の角まで 約8、コの字の金具まで 約13）",
 "銀の金具":"コの字、幅26、上端40.5","2つ穴の台":"上面 幅40×奥行23、高さ48.8（後ろ）〜56.6（前）。前の面は垂直、天板の前のふちが約2前へ出る","端子の接着剤":"左後ろは耳のすぐ内側、上端 約20。もう1か所は箱の前","電池ボックスのわきの低い箱":"電池4本の層。幅 約86（実測）、上面の高さ約14","前の箱":"電池ボックスの奥の2本の層。幅 約53（実測）、まん中のモーター用の空き 約20×奥行56、高さ28.5〜31.7。左右対称で、後ろは左右とも同じ所まで来ている","操舵の箱":"黒いつや有りの部分、高さ35","前のカバー":"幅 約74（ネジの耳まで）、高さ26、前は斜め",
 "前のネジ台":"左右の間隔61、床から約21","中のネジ台":"左右の間隔61、上面約25.5","前の張り出し板":"幅 約93、先端は後端から約244","ESP32 基板":"28×52、高さ 約41、9度斜め。固定なし","MX1508 赤い基板":"24×27。固定なしなので動かせる",
 "治具 v3.8":"溝は厚さ13×高さ85（スマホはケース込み12まで）。電池ボックスの両わきに沿わせ、車体にはセロハンテープで止める","後ろのモーター":"幅22×高さ19の平たい形","黒い線":"いちばん高い所 約63。よけられる"}
page = r"""<!doctype html><html lang="ja"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>86の車体と治具 v3.8</title><style>
html,body{margin:0;height:100%;font:14px/1.5 "Yu Gothic UI","Yu Gothic",sans-serif;color:#20252b;background:#eef0f2;overflow:hidden}canvas{position:absolute;inset:0;width:100%;height:100%;touch-action:none}
#bar{position:absolute;left:12px;right:12px;top:10px;display:flex;flex-wrap:wrap;gap:6px}button{font:inherit;padding:5px 12px;border:1px solid #b5bcc4;border-radius:5px;background:#fff;color:#20252b;cursor:pointer}button[aria-pressed=true]{background:#20252b;color:#fff;border-color:#20252b}
#info{position:absolute;left:12px;bottom:10px;max-width:min(560px,90vw);background:#fff;padding:8px 12px;border-radius:5px;border:1px solid #cdd2d8}#num div{position:absolute;transform:translate(-50%,-50%);min-width:20px;box-sizing:border-box;text-align:center;color:#fff;border:1.5px solid #fff;padding:0 5px;border-radius:11px;font-size:13px;font-weight:700;white-space:nowrap;cursor:pointer}#key{position:absolute;right:12px;top:92px;max-height:calc(100% - 210px);overflow:auto;background:#fffffff0;border:1px solid #cdd2d8;border-radius:5px;padding:6px 8px;font-size:12px;line-height:1.55}#key div{cursor:pointer;white-space:nowrap}#key b{display:inline-block;min-width:20px;text-align:center;color:#fff;border-radius:9px;margin-right:6px;padding:0 3px}
#lab div{position:absolute;transform:translate(-50%,-50%);background:#fff;border:1px solid #c0282d;color:#a01c21;padding:0 5px;border-radius:3px;font-size:12px;white-space:nowrap;pointer-events:none}</style>
<canvas id="c"></canvas><canvas id="o" style="pointer-events:none"></canvas><div id="lab"></div><div id="num"></div><div id="key"></div><div id="bar"></div><div id="info">番号か部品を押すと、名前と寸法が出ます。ドラッグで回転、ホイールで拡大、右ドラッグで移動。単位mm、高さは車体の底が0。「実測」は定規で測った値。ほかの車体の寸法は写真から出したもので、誤差は±1〜2mmの見込み。治具は設計値。</div>
<script>
const ZONE=__ZONE__,MARK=__MARK__,D=__D__,DIM=__DIM__,INFO=__INFO__;
const c=document.getElementById('c'),o=document.getElementById('o'),x2=o.getContext('2d'),gl=c.getContext('webgl2',{antialias:true,preserveDrawingBuffer:true}),info=document.getElementById('info'),lab=document.getElementById('lab');
const bytes=s=>Uint8Array.from(atob(s),q=>q.charCodeAt(0)).buffer;
const S=(t,s)=>{const h=gl.createShader(t);gl.shaderSource(h,s);gl.compileShader(h);if(!gl.getShaderParameter(h,gl.COMPILE_STATUS))throw gl.getShaderInfoLog(h);return h};
const P=gl.createProgram();gl.attachShader(P,S(gl.VERTEX_SHADER,`#version 300 es
in vec3 p;uniform mat4 M;uniform float z;out vec3 w;void main(){w=p;gl_Position=M*vec4(p,1);gl_Position.z-=z*gl_Position.w;}`));
gl.attachShader(P,S(gl.FRAGMENT_SHADER,`#version 300 es
precision highp float;in vec3 w;uniform vec4 k;uniform vec3 e;uniform int m;out vec4 f;void main(){if(m>0){f=k;return;}vec3 n=normalize(cross(dFdx(w),dFdy(w)));vec3 v=normalize(e-w);if(dot(n,v)<0.)n=-n;
float l=.42+.42*max(dot(n,normalize(vec3(.35,-.25,.9))),0.)+.28*max(dot(n,v),0.);f=vec4(k.rgb*l*k.a,k.a);}`));gl.linkProgram(P);gl.useProgram(P);
const U=n=>gl.getUniformLocation(P,n),uM=U('M'),uk=U('k'),ue=U('e'),um=U('m'),uz=U('z'),ap=gl.getAttribLocation(P,'p');gl.enableVertexAttribArray(ap);
const buf=(t,a)=>{const b=gl.createBuffer();gl.bindBuffer(t,b);gl.bufferData(t,a,gl.STATIC_DRAW);return b};
for(const d of D){const v=new Float32Array(bytes(d.v)),i=new Uint32Array(bytes(d.i)),e=new Float32Array(bytes(d.e));d.V=v;d.I=i;d.bv=buf(gl.ARRAY_BUFFER,v);d.bi=buf(gl.ELEMENT_ARRAY_BUFFER,i);d.be=buf(gl.ARRAY_BUFFER,e);d.ne=e.length/3;d.k=[1,3,5].map(q=>parseInt(d.c.substr(q,2),16)/255);d.lo=[1e9,1e9,1e9];d.hi=[-1e9,-1e9,-1e9];for(let q=0;q<v.length;q++){const a=q%3;d.lo[a]=Math.min(d.lo[a],v[q]);d.hi[a]=Math.max(d.hi[a],v[q])}}
let yaw=.72,pit=.5,dist=430,T=[0,100,20],sel=null;const on={car:true,elec:true,mount:true,phone:true,dim:false,num:true,key:innerWidth>900};
const EL=/ESP32|MX1508|赤い線|黒い線/,show=d=>d.g!='car'?on[d.g]:on.car&&(on.elec||!EL.test(d.n));
const sub=(a,b)=>a.map((q,i)=>q-b[i]),dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],cr=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],nm=a=>{const l=Math.hypot(...a);return a.map(q=>q/l)};
let M,eye,R,Up,F,W,Hh;const tf=.36;
function cam(){F=[-Math.cos(pit)*Math.sin(yaw),-Math.cos(pit)*Math.cos(yaw),-Math.sin(pit)];const k=Math.max(.85,.95*innerHeight/innerWidth);eye=T.map((q,i)=>q-F[i]*dist*k);R=nm(cr(F,[0,0,1]));Up=cr(R,F);const a=W/Hh,n=20,f=3000,z=[(f+n)/(f-n),2*f*n/(f-n)];M=[];for(let i=0;i<3;i++)M.push(R[i]/tf/a,Up[i]/tf,F[i]*z[0],F[i]);M.push(-dot(R,eye)/tf/a,-dot(Up,eye)/tf,-dot(F,eye)*z[0]-z[1],-dot(F,eye))}
const proj=p=>{const d=sub(p,eye),w=dot(d,F);return[(dot(d,R)/w/tf/(W/Hh)+1)/2*innerWidth,(1-dot(d,Up)/w/tf)/2*innerHeight]};
function draw(){const r=Math.min(devicePixelRatio||1,2);W=innerWidth*r;Hh=innerHeight*r;for(const q of[c,o]){if(q.width!=W|0||q.height!=Hh|0){q.width=W;q.height=Hh}}cam();gl.viewport(0,0,W,Hh);gl.clearColor(.93,.94,.95,1);gl.clear(16640);gl.enable(gl.DEPTH_TEST);gl.uniformMatrix4fv(uM,false,M);gl.uniform3fv(ue,eye);
for(const pass of[0,1]){for(const d of D){if(!show(d)||(d.g=='phone')!=(pass==1))continue;const a=pass?.38:1;if(pass){gl.enable(gl.BLEND);gl.blendFunc(gl.ONE,gl.ONE_MINUS_SRC_ALPHA);gl.depthMask(false)}
gl.uniform1i(um,0);gl.uniform1f(uz,0);const k=d==sel?[1,.85,.2]:d.k;gl.uniform4f(uk,...k,a);gl.bindBuffer(gl.ARRAY_BUFFER,d.bv);gl.vertexAttribPointer(ap,3,gl.FLOAT,false,0,0);gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,d.bi);gl.drawElements(gl.TRIANGLES,d.I.length,gl.UNSIGNED_INT,0);
if(!/タイヤ|線/.test(d.n)){gl.uniform1i(um,1);gl.uniform1f(uz,.0004);gl.uniform4f(uk,.1,.12,.15,1);gl.bindBuffer(gl.ARRAY_BUFFER,d.be);gl.vertexAttribPointer(ap,3,gl.FLOAT,false,0,0);gl.drawArrays(gl.LINES,0,d.ne)}}gl.disable(gl.BLEND);gl.depthMask(true)}
x2.setTransform(r,0,0,r,0,0);x2.clearRect(0,0,innerWidth,innerHeight);lab.replaceChildren();badges();if(on.dim){x2.strokeStyle='#c0282d';x2.lineWidth=1.6;const used=[];for(const[a,b,t,vw]of DIM){const vert=a[2]!=b[2],ap=Math.abs(pit);if(!vw.includes(ap>1?'t':ap>.3?'i':Math.abs(Math.cos(yaw))>.7?'b':'s')||!on.mount&&/治具|溝|巻く/.test(t))continue;const p=proj(a),q=proj(b),u=Math.atan2(q[1]-p[1],q[0]-p[0]);x2.beginPath();x2.moveTo(...p);x2.lineTo(...q);for(const[s,g]of[[p,1],[q,-1]])for(const h of[.4,-.4]){x2.moveTo(...s);x2.lineTo(s[0]+g*8*Math.cos(u+h),s[1]+g*8*Math.sin(u+h))}x2.stroke();const e=document.createElement('div');e.textContent=t;let ex=(p[0]+q[0])/2,ey=(p[1]+q[1])/2-(vert?Math.abs(p[1]-q[1])/2+11:0);while(used.some(z=>Math.abs(z[0]-ex)<(z[2]+t.length*13)/2&&Math.abs(z[1]-ey)<19))ey-=vert?20:-20;used.push([ex,ey,t.length*13]);e.style.left=ex+'px';e.style.top=ey+'px';lab.append(e)}}}
const num=document.getElementById('num'),key=document.getElementById('key'),B=[];let tm=0;
const say=(id,n)=>{const z=ZONE.find(q=>q[0]==id);sel=z?D.find(d=>d.g=='car'&&new RegExp(z[3]).test(d.n)):null;info.textContent=id+' '+n+(sel&&INFO[sel.n]?'：'+INFO[sel.n]:'');draw()};
const badge=(id,n,col,g,ps)=>{for(const p of ps){const two=Math.abs(p[0])>10&&!['4','21','I'].includes(id);for(const s of two?[1,-1]:[1]){const e=document.createElement('div');e.textContent=id+(two?s>0?'右':'左':'');e.title=n;e.style.background=col;e.onclick=()=>say(id,n+(two?s>0?'（右）':'（左）':''));num.append(e);B.push({e,g,id,p:[p[0]*s,p[1],p[2]],h:false})}}
const r=document.createElement('div'),b=document.createElement('b');b.textContent=id;b.style.background=col;r.append(b,n);r.onclick=()=>say(id,n);key.append(r)};
for(const z of ZONE)badge(z[0],z[1],z[2],+z[0]>19?'elec':'car',z[4]);for(const m of MARK)badge(m[0],'治具の'+m[1],'#c75f00','mount',m[2]);
function badges(){num.style.display=on.num?'':'none';key.style.display=on.key?'':'none';if(!on.num)return;for(const b of B){const q=proj(b.p);b.e.style.left=q[0]+'px';b.e.style.top=q[1]+'px';b.e.style.visibility=on[b.g]&&!b.h?'visible':'hidden'}
clearTimeout(tm);tm=setTimeout(()=>{for(const b of B){const q=proj(b.p),k=Math.hypot(...sub(b.p,eye));const c=pick(...q);b.h=!!c&&c.g!='phone'&&pick.t<k-5;b.e.style.visibility=on[b.g]&&!b.h?'visible':'hidden'}},150)}
function pick(mx,my){const a=(mx/innerWidth*2-1)*tf*W/Hh,b=(1-my/innerHeight*2)*tf,r=nm(F.map((q,i)=>q+R[i]*a+Up[i]*b));let best=1e9,hit=null;pick.t=1e9;for(const d of D){if(!show(d))continue;let t0=0,t1=1e9;for(let i=0;i<3;i++){const p=(d.lo[i]-eye[i])/r[i],q=(d.hi[i]-eye[i])/r[i];t0=Math.max(t0,Math.min(p,q));t1=Math.min(t1,Math.max(p,q))}if(t0>t1||t0>best)continue;
const V=d.V,I=d.I;for(let i=0;i<I.length;i+=3){const g=j=>[V[3*I[i+j]],V[3*I[i+j]+1],V[3*I[i+j]+2]],A=g(0),e1=sub(g(1),A),e2=sub(g(2),A),h=cr(r,e2),k=dot(e1,h);if(Math.abs(k)<1e-9)continue;const s=sub(eye,A),u=dot(s,h)/k;if(u<0||u>1)continue;const q=cr(s,e1),v=dot(r,q)/k;if(v<0||u+v>1)continue;const t=dot(e2,q)/k;if(t>1&&t<best){best=t;hit=d;pick.t=t}}}return hit}
let dn=null,mv=0;const pt=new Map();c.oncontextmenu=e=>e.preventDefault();
c.onpointerdown=e=>{c.setPointerCapture(e.pointerId);pt.set(e.pointerId,[e.clientX,e.clientY]);dn=e.button;mv=0};
c.onpointermove=e=>{const p=pt.get(e.pointerId);if(!p)return;const dx=e.clientX-p[0],dy=e.clientY-p[1];mv+=Math.abs(dx)+Math.abs(dy);if(pt.size==2){const q=[...pt].find(z=>z[0]!=e.pointerId)[1],l0=Math.hypot(p[0]-q[0],p[1]-q[1]),l1=Math.hypot(e.clientX-q[0],e.clientY-q[1]);dist=Math.min(1200,Math.max(60,dist*l0/l1))}else if(dn==2||e.shiftKey){const s=dist*tf*2/innerHeight;T=T.map((q,i)=>q-R[i]*dx*s+Up[i]*dy*s)}else{yaw+=dx*.008;pit=Math.max(-1.5,Math.min(1.55,pit+dy*.008))}p[0]=e.clientX;p[1]=e.clientY;draw()};
c.onpointerup=e=>{pt.delete(e.pointerId);if(mv<5){sel=pick(e.clientX,e.clientY);if(sel){const s=sel.hi.map((q,i)=>(q-sel.lo[i]).toFixed(1));info.textContent=sel.n+'：'+(INFO[sel.n]||'')+'（外寸 幅'+s[0]+'×前後'+s[1]+'×高さ'+s[2]+'、下端'+sel.lo[2].toFixed(1)+'〜上端'+sel.hi[2].toFixed(1)+'）'}draw()}};c.onpointercancel=e=>pt.delete(e.pointerId);
c.addEventListener('wheel',e=>{e.preventDefault();dist=Math.min(1200,Math.max(60,dist*Math.exp(e.deltaY*.001)));draw()},{passive:false});
const bar=document.getElementById('bar');for(const[k,t]of[['num','番号'],['key','番号の一覧'],['dim','寸法'],['elec','基板と配線'],['mount','治具 v3.8'],['phone','スマホ']]){const b=document.createElement('button');b.textContent=t;b.setAttribute('aria-pressed',on[k]);b.onclick=()=>{on[k]=!on[k];b.setAttribute('aria-pressed',on[k]);draw()};b.id='b_'+k;bar.append(b)}
for(const[t,y,p]of[['上から（前が上）',Math.PI,1.55],['右から',Math.PI/2,0.02],['後ろから',Math.PI,.15],['斜め',.72,.5]]){const b=document.createElement('button');b.textContent=t;b.onclick=()=>{yaw=y;pit=p;dist=430;T=[0,100,20];draw()};bar.append(b)}
addEventListener('resize',draw);draw();
</script></html>"""
from build123d import import_step as _i
_m = _i(str(H.parent/"rc_phone_mount_v3_8_solid.step")).solids()[0]; _b = _m.bounding_box().size
INFO["治具 v3.8"] = f"{_b.X:.0f}×{_b.Y:.1f}×{_b.Z:.0f}、{_m.volume/1000:.1f}cm³、一体"
for k, v in (("__ZONE__", ZONE), ("__MARK__", MARK), ("__DIM__", DIM), ("__INFO__", INFO), ("__D__", D)): page = page.replace(k, json.dumps(v, ensure_ascii=False))
(H/"car_view.html").write_text(page, encoding="utf-8"); print(len(page))
# 人に渡す版：はじめから寸法を出し、番号は押した時だけ
q = page.replace("dim:false,num:true,key:innerWidth>900", "dim:true,num:false,key:false"); assert q != page
(H.parent/"AE86_3D_viewer_v3_8.html").write_text(q, encoding="utf-8")
