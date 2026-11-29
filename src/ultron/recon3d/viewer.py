"""Self-contained interactive HTML viewer (three.js, orbit/zoom/pan) for a reconstructed mesh."""
import sys, base64
from pathlib import Path
import numpy as np, open3d as o3d

HTML = """<!doctype html><html><head><meta charset="utf-8"><title>ULTRON 3D Room</title>
<style>html,body{margin:0;height:100%;background:#0e0f12;overflow:hidden;font-family:system-ui,sans-serif}
#hud{position:fixed;left:14px;top:12px;color:#e8e8e8;font-size:14px;line-height:1.5;background:rgba(0,0,0,.45);padding:8px 12px;border-radius:8px}
#hud b{color:#ffb347}</style></head><body><div id="hud"><b>ULTRON 3D room reconstruction</b> — __NAME__<br>
drag: orbit · right-drag: pan · wheel: zoom · <b>T</b> toggle trajectory · <b>R</b> reset view</div>
<script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
<script>
function b64(s,T){const b=atob(s),u=new Uint8Array(b.length);for(let i=0;i<b.length;i++)u[i]=b.charCodeAt(i);return new T(u.buffer)}
const pos=b64("__POS__",Float32Array),col=b64("__COL__",Uint8Array),idx=b64("__IDX__",Uint32Array),tr=b64("__TRJ__",Float32Array);
const scene=new THREE.Scene();scene.background=new THREE.Color(0x0e0f12);
const cam=new THREE.PerspectiveCamera(55,innerWidth/innerHeight,0.05,500);cam.up.set(0,0,1);
const ren=new THREE.WebGLRenderer({antialias:true});ren.setPixelRatio(devicePixelRatio);ren.setSize(innerWidth,innerHeight);document.body.appendChild(ren.domElement);
const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.BufferAttribute(pos,3));
g.setAttribute('color',new THREE.BufferAttribute(col,3,true));g.setIndex(new THREE.BufferAttribute(idx,1));g.computeVertexNormals();
const mesh=new THREE.Mesh(g,new THREE.MeshStandardMaterial({vertexColors:true,roughness:.95,metalness:0,side:THREE.DoubleSide}));scene.add(mesh);
scene.add(new THREE.HemisphereLight(0xffffff,0x444444,1.0));const d=new THREE.DirectionalLight(0xffffff,.35);d.position.set(5,3,10);scene.add(d);
const tg=new THREE.BufferGeometry();tg.setAttribute('position',new THREE.BufferAttribute(tr,3));
const line=new THREE.Line(tg,new THREE.LineBasicMaterial({color:0xff9a30}));scene.add(line);
g.computeBoundingBox();const bb=g.boundingBox,c=new THREE.Vector3();bb.getCenter(c);const s=bb.getSize(new THREE.Vector3()).length();
const ctl=new THREE.OrbitControls(cam,ren.domElement);ctl.enableDamping=true;
function reset(){ctl.target.copy(c);cam.position.set(c.x+s*.45,c.y-s*.35,c.z+s*.45);ctl.update()}reset();
addEventListener('keydown',e=>{if(e.key=='t'||e.key=='T')line.visible=!line.visible;if(e.key=='r'||e.key=='R')reset()});
addEventListener('resize',()=>{cam.aspect=innerWidth/innerHeight;cam.updateProjectionMatrix();ren.setSize(innerWidth,innerHeight)});
(function loop(){requestAnimationFrame(loop);ctl.update();ren.render(scene,cam)})();
</script></body></html>"""

def build(od, target_tris=450_000):
    od = Path(od); m = o3d.io.read_triangle_mesh(str(od / "room_tsdf_mesh.ply"))
    tc, cnt, _ = m.cluster_connected_triangles(); tc, cnt = np.asarray(tc), np.asarray(cnt)
    m.remove_triangles_by_mask(cnt[tc] < 200); m.remove_unreferenced_vertices()
    if len(m.triangles) > target_tris: m = m.simplify_quadric_decimation(target_tris)
    V = np.asarray(m.vertices, np.float32); C = (np.clip(np.asarray(m.vertex_colors), 0, 1) * 255).astype(np.uint8)
    T = np.asarray(m.triangles, np.uint32); tr = np.load(od / "poses_kiss.npy")[::5, :3, 3].astype(np.float32)
    e = lambda a: base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
    html = HTML.replace("__NAME__", od.name).replace("__POS__", e(V)).replace("__COL__", e(C)).replace("__IDX__", e(T)).replace("__TRJ__", e(tr))
    out = od / "room_viewer.html"; out.write_text(html); return out, len(T)

if __name__ == "__main__":
    for d in sys.argv[1:]: print(build(d))
