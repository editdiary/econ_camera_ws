#!/usr/bin/env python3
"""점군 → 브라우저에서 돌려보는 3D 뷰어(단일 HTML, 오프라인, numpy만).

모듈로 쓰면 `colors`·`save_html`(bag 한 장면 뷰어 `tools/viz_bag_sample.py`도 사용).
CLI로 쓰면 Point-LIO `map.pcd`(+`trajectory.tum`) → `map_3d.html`. `lio_map_bag.sh` 미리보기 단계가 호출한다.

  python3 mapping/pc_html.py <map.pcd> <out_dir> [--traj trajectory.tum] [--voxel 0.03] [--max-points 600000]

맵 좌표 = Point-LIO world(camera_init): 원점은 **녹화 시작 때 LiDAR 위치**, z는 중력 반대(위).
바닥은 z=0이 아니다 — 정보창에 하위 1% z로 추정한 바닥 높이를 함께 적는다.
"""
import argparse
import base64
import json
import os

import numpy as np

MAX_HTML_POINTS = 600_000
TRAJ_MAX_VERTS = 5000


def turbo(t):
    t = np.clip(t, 0, 1)
    r = np.clip(1.5 - abs(4 * t - 3), 0, 1)
    g = np.clip(1.5 - abs(4 * t - 2), 0, 1)
    b = np.clip(1.5 - abs(4 * t - 1), 0, 1)
    return (np.stack([r, g, b], -1) * 255).astype(np.uint8)


def colors(xyz, inten):
    """(높이 색 uint8[N,3], 반사강도 회색 uint8[N,3] 또는 None)."""
    z = xyz[:, 2]
    lo, hi = np.percentile(z, [2, 98])
    ch = turbo((z - lo) / ((hi - lo) or 1))
    if inten is None:
        return ch, None
    lo, hi = np.percentile(inten, [2, 98])
    v = np.clip((inten - lo) / ((hi - lo) or 1), 0, 1)
    ci = (np.stack([v, v, v], -1) * 230 + 25).astype(np.uint8)
    return ch, ci


def read_pcd(path):
    """binary PCD → (xyz float32[N,3], intensity float32[N] 또는 None)."""
    with open(path, "rb") as f:
        raw = f.read()
    tag = b"DATA binary\n"
    end = raw.find(tag)
    if end < 0:
        raise ValueError(f"binary PCD가 아니다: {path}")
    h = {}
    for line in raw[:end].decode("ascii", "replace").splitlines():
        p = line.split()
        if p and not p[0].startswith("#"):
            h[p[0]] = p[1:]
    names, sizes, types = h["FIELDS"], list(map(int, h["SIZE"])), h["TYPE"]
    counts = list(map(int, h.get("COUNT", ["1"] * len(names))))
    n = int(h["POINTS"][0])
    dt = np.dtype([(nm, {"F": "f", "U": "u", "I": "i"}[t] + str(s), (c,) if c > 1 else ())
                   for nm, s, t, c in zip(names, sizes, types, counts)])
    a = np.frombuffer(raw, dt, count=n, offset=end + len(tag))
    xyz = np.stack([a["x"], a["y"], a["z"]], -1).astype(np.float32)
    ok = np.isfinite(xyz).all(1)
    inten = a["intensity"].astype(np.float32)[ok] if "intensity" in names else None
    return xyz[ok], inten


def voxel_downsample(xyz, voxel, *extra):
    """voxel 칸마다 첫 점 하나만 남긴다. extra 배열(None 허용)도 같은 인덱스로 자른다."""
    if voxel <= 0:
        return (xyz,) + extra
    key = np.floor(xyz / voxel).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    idx.sort()
    return (xyz[idx],) + tuple(e[idx] if e is not None else None for e in extra)


def read_tum(path):
    """TUM 궤적 → (시각 float64[N], 위치 float32[N,3])."""
    d = np.loadtxt(path, ndmin=2)
    return d[:, 0], d[:, 1:4].astype(np.float32)


def path_length(t, p, dt=0.5):
    """dt초 간격으로 솎은 위치의 누적 이동 거리(m). LIO 고주파 떨림이 거리로 쌓이지 않게 솎는다."""
    if len(p) < 2:
        return 0.0
    keep = np.unique(np.floor((t - t[0]) / dt), return_index=True)[1]
    q = np.vstack([p[keep], p[-1:]])
    return float(np.linalg.norm(np.diff(q, axis=0), axis=1).sum())


def floor_z(z, pct=1.0):
    """하위 pct% z = 바닥 높이 추정(슬래브 라벨과 같은 방식)."""
    return float(np.percentile(z, pct))


HTML = r"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>3D — __TITLE__</title>
<style>html,body{margin:0;height:100%;background:#111;overflow:hidden;font:13px sans-serif;color:#ddd}
canvas{width:100%;height:100%;display:block}#i{position:absolute;left:10px;top:8px;background:#000a;padding:8px 10px;border-radius:6px;line-height:1.5}</style>
</head><body><canvas id="c"></canvas><div id="i"><b>__TITLE__</b><br>__INFO__<br>
드래그: 회전 · 휠: 확대/축소 · 우클릭(또는 Shift)+드래그: 이동<br>
[C] 색상: <span id="cm">높이</span> · [+/-] 점 크기 · [R] 시점 초기화<span id="tk"></span><br>축: <span style="color:#f55">x</span> <span style="color:#5f5">y</span> <span style="color:#58f">z</span> (1m, 원점 = __ORIGIN__)</div>
<script>
const D=__DATA__;
function dec(b,T){const s=atob(b),u=new Uint8Array(s.length);for(let i=0;i<s.length;i++)u[i]=s.charCodeAt(i);return new T(u.buffer);}
const P=dec(D.p,Float32Array),CH=dec(D.ch,Uint8Array),CI=D.ci?dec(D.ci,Uint8Array):null,N=P.length/3;
const TR=D.traj?dec(D.traj,Float32Array):null,NT=TR?TR.length/3:0;
const cv=document.getElementById('c'),gl=cv.getContext('webgl',{antialias:true});
function sh(t,s){const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);return o;}
const pr=gl.createProgram();
gl.attachShader(pr,sh(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec3 c;uniform mat4 m;uniform float s;varying vec3 v;void main(){gl_Position=m*vec4(p,1.);gl_PointSize=s;v=c/255.;}'));
gl.attachShader(pr,sh(gl.FRAGMENT_SHADER,'precision mediump float;varying vec3 v;void main(){gl_FragColor=vec4(v,1.);}'));
gl.linkProgram(pr);gl.useProgram(pr);
const aP=gl.getAttribLocation(pr,'p'),aC=gl.getAttribLocation(pr,'c'),uM=gl.getUniformLocation(pr,'m'),uS=gl.getUniformLocation(pr,'s');
function buf(a){const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,a,gl.STATIC_DRAW);return b;}
const bP=buf(P),bCH=buf(CH),bCI=CI?buf(CI):null;
const AX=new Float32Array([0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,0,0,1]),AC=new Uint8Array([255,80,80,255,80,80,80,255,80,80,255,80,80,140,255,80,140,255]);
const bAX=buf(AX),bAC=buf(AC);
let bTR=null,bTC=null,showT=true;
if(TR){bTR=buf(TR);const c=new Uint8Array(NT*3);for(let i=0;i<NT;i++){c[i*3]=255;c[i*3+1]=60;c[i*3+2]=255;}bTC=buf(c);
document.getElementById('tk').innerHTML=' · [T] 궤적(<span style="color:#f3f">분홍</span>) 켜기/끄기';}
let useI=false,ps=2;const C0=D.center;let tgt=C0.slice(),yaw=-2.3,pit=0.5,dist=D.radius*2.2;
function reset(){tgt=C0.slice();yaw=-2.3;pit=0.5;dist=D.radius*2.2;}
function mul(a,b){const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;for(let k=0;k<4;k++)s+=a[k*4+j]*b[i*4+k];o[i*4+j]=s;}return o;}
function persp(f,a,n,fr){const t=1/Math.tan(f/2);return new Float32Array([t/a,0,0,0,0,t,0,0,0,0,(fr+n)/(n-fr),-1,0,0,2*fr*n/(n-fr),0]);}
function sub(a,b){return[a[0]-b[0],a[1]-b[1],a[2]-b[2]];}function cr(a,b){return[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];}
function nz(a){const l=Math.hypot(...a)||1;return[a[0]/l,a[1]/l,a[2]/l];}function dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
function eye(){return[tgt[0]+dist*Math.cos(pit)*Math.cos(yaw),tgt[1]+dist*Math.cos(pit)*Math.sin(yaw),tgt[2]+dist*Math.sin(pit)];}
function look(e){const f=nz(sub(tgt,e)),s=nz(cr(f,[0,0,1])),u=cr(s,f);return new Float32Array([s[0],u[0],-f[0],0,s[1],u[1],-f[1],0,s[2],u[2],-f[2],0,-dot(s,e),-dot(u,e),dot(f,e),1]);}
function draw(){const w=cv.clientWidth*devicePixelRatio,h=cv.clientHeight*devicePixelRatio;if(cv.width!=w||cv.height!=h){cv.width=w;cv.height=h;}
gl.viewport(0,0,w,h);gl.clearColor(.07,.07,.08,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.enable(gl.DEPTH_TEST);
const m=mul(persp(0.9,w/h,0.05,dist*20+D.radius*4),look(eye()));gl.uniformMatrix4fv(uM,false,m);
function bind(bp,bc){gl.bindBuffer(gl.ARRAY_BUFFER,bp);gl.enableVertexAttribArray(aP);gl.vertexAttribPointer(aP,3,gl.FLOAT,false,0,0);gl.bindBuffer(gl.ARRAY_BUFFER,bc);gl.enableVertexAttribArray(aC);gl.vertexAttribPointer(aC,3,gl.UNSIGNED_BYTE,false,0,0);}
bind(bP,useI&&bCI?bCI:bCH);gl.uniform1f(uS,ps*devicePixelRatio);gl.drawArrays(gl.POINTS,0,N);
if(bTR&&showT){bind(bTR,bTC);gl.drawArrays(gl.LINE_STRIP,0,NT);gl.uniform1f(uS,9*devicePixelRatio);gl.drawArrays(gl.POINTS,0,1);}
bind(bAX,bAC);gl.drawArrays(gl.LINES,0,6);}
let drag=null;cv.oncontextmenu=e=>e.preventDefault();
cv.onmousedown=e=>{drag={x:e.clientX,y:e.clientY,pan:e.button==2||e.shiftKey};};onmouseup=()=>drag=null;
onmousemove=e=>{if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;
if(drag.pan){const e3=eye(),f=nz(sub(tgt,e3)),s=nz(cr(f,[0,0,1])),u=cr(s,f),k=dist*0.0015;for(let i=0;i<3;i++)tgt[i]+=(-dx*s[i]+dy*u[i])*k;}
else{yaw-=dx*0.006;pit=Math.max(-1.55,Math.min(1.55,pit+dy*0.006));}draw();};
cv.onwheel=e=>{e.preventDefault();dist*=Math.exp(e.deltaY*0.001);draw();};
onkeydown=e=>{const k=e.key.toLowerCase();if(k=='c'&&CI){useI=!useI;document.getElementById('cm').textContent=useI?'반사강도':'높이';}
else if(k=='t')showT=!showT;
else if(k=='+'||k=='=')ps=Math.min(8,ps+0.5);else if(k=='-')ps=Math.max(0.5,ps-0.5);else if(k=='r')reset();draw();};
onresize=draw;draw();
</script></body></html>"""


def save_html(xyz, ch, ci, path, title, info, traj=None, origin="LiDAR",
              max_points=MAX_HTML_POINTS):
    """뷰어 HTML을 쓰고 실제로 담은 점 수를 돌려준다. traj = 위치[N,3](분홍 선, 시작점 큰 점)."""
    if len(xyz) > max_points:
        idx = np.random.default_rng(0).permutation(len(xyz))[:max_points]
        xyz, ch, ci = xyz[idx], ch[idx], (ci[idx] if ci is not None else None)
    center = np.median(xyz, 0)
    radius = float(np.percentile(np.linalg.norm(xyz - center, axis=1), 90))
    b64 = lambda a: base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()  # noqa: E731
    if traj is not None and len(traj) > TRAJ_MAX_VERTS:
        traj = traj[np.linspace(0, len(traj) - 1, TRAJ_MAX_VERTS).astype(int)]
    data = {"p": b64(xyz.astype(np.float32)), "ch": b64(ch), "ci": b64(ci) if ci is not None else None,
            "traj": b64(traj.astype(np.float32)) if traj is not None and len(traj) else None,
            "center": [float(v) for v in center], "radius": max(radius, 1.0)}
    html = (HTML.replace("__TITLE__", title).replace("__INFO__", info).replace("__ORIGIN__", origin)
            .replace("__DATA__", json.dumps(data)))
    with open(path, "w", encoding="utf-8") as f:
        f.write(html)
    return len(xyz)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pcd", help="map.pcd (binary)")
    ap.add_argument("out_dir", nargs="?", help="출력 폴더(기본: pcd 옆 preview/)")
    ap.add_argument("--traj", help="trajectory.tum (기본: pcd 옆에 있으면 자동)")
    ap.add_argument("--voxel", type=float, default=0.03, help="표시용 다운샘플 칸 크기 m(0=끔), 기본 0.03")
    ap.add_argument("--max-points", type=int, default=MAX_HTML_POINTS, help=f"HTML에 담을 최대 점 수, 기본 {MAX_HTML_POINTS}")
    ap.add_argument("--name", default="map_3d.html", help="출력 파일 이름")
    a = ap.parse_args()

    src = os.path.dirname(os.path.abspath(a.pcd))
    out = a.out_dir or os.path.join(src, "preview")
    os.makedirs(out, exist_ok=True)
    traj_path = a.traj or os.path.join(src, "trajectory.tum")
    tt, traj = read_tum(traj_path) if os.path.isfile(traj_path) else (None, None)

    xyz, inten = read_pcd(a.pcd)
    n_all = len(xyz)
    fz = floor_z(xyz[:, 2])
    xyz, inten = voxel_downsample(xyz, a.voxel, inten)
    ch, ci = colors(xyz, inten)
    run = os.path.basename(src)
    info = (f"{n_all:,}점 → 표시 {min(len(xyz), a.max_points):,}점(voxel {a.voxel:g} m) · "
            f"z 범위 {xyz[:, 2].min():+.2f}~{xyz[:, 2].max():+.2f} m · "
            f"바닥 추정 z≈{fz:+.2f} m(하위 1%) → LiDAR 높이 약 {-fz:.2f} m")
    if traj is not None:
        info += (f"<br>궤적 {len(traj):,} pose · {tt[-1] - tt[0]:.1f} s · 이동 거리 {path_length(tt, traj):.1f} m"
                 f" · 시작↔끝 {float(np.linalg.norm(traj[-1] - traj[0])):.2f} m")
    path = os.path.join(out, a.name)
    n = save_html(xyz, ch, ci, path, f"{run} — map.pcd", info, traj=traj,
                  origin="녹화 시작 때 LiDAR", max_points=a.max_points)
    mb = os.path.getsize(path) / 1e6
    print(f"{a.name}  {n:,}점  {mb:.1f} MB  바닥 z≈{fz:+.2f} m" + ("  +궤적" if traj is not None else ""))


if __name__ == "__main__":
    main()
