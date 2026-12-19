"""Static CAD display review. Uses display meshes, never manufacturing meshes."""
from pathlib import Path
import base64
import gzip
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Patch
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

OUT = Path(__file__).resolve().parents[1] / 'easy-assembly'
font_manager.fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
plt.rcParams['axes.unicode_minus'] = False
COLORS = {'PRINT': '#738da3', 'HARDWARE_REF': '#555a60', 'OTHER': '#d4aa6b'}


def main():
    data = json.loads(gzip.decompress((OUT / 'compact-display-data.json.gz').read_bytes()))
    geos = []
    for g in data['geometries']:
        v = np.frombuffer(base64.b64decode(g['v']), dtype='<i2').reshape(-1, 3)*data['scale_mm']
        f = np.frombuffer(base64.b64decode(g['f']), dtype='<u2').reshape(-1, 3)
        geos.append(v[f])
    fig = plt.figure(figsize=(16, 10), facecolor='white', layout='constrained')
    for j, (mod, rows) in enumerate(data['modules'].items()):
        for i, spread in enumerate([0, .65]):
            ax = fig.add_subplot(2, 3, i*3+j+1, projection='3d')
            all_points = []
            all_faces, all_colors = [], []
            for p in rows:
                tri = geos[p['g']] + np.array(p['center']) + np.array(p['offset'])*spread
                all_points.append(tri.reshape(-1, 3))
                rgb = np.array(matplotlib.colors.to_rgb(COLORS.get(p['kind'], COLORS['OTHER'])))
                normals = np.cross(tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0])
                normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
                lighting = .55 + .45*np.maximum(0, normals @ np.array([-.3, -.4, .866]))
                all_faces.append(tri)
                all_colors.append(rgb[None, :]*lighting[:, None])
            ax.add_collection3d(Poly3DCollection(np.concatenate(all_faces), facecolors=np.concatenate(all_colors), linewidths=0, rasterized=True))
            points = np.concatenate(all_points)
            lo, hi = points.min(axis=0), points.max(axis=0)
            center = (lo+hi)/2
            extent = (hi-lo)*1.05
            ax.set_xlim(center[0]-extent[0]/2, center[0]+extent[0]/2)
            ax.set_ylim(center[1]-extent[1]/2, center[1]+extent[1]/2)
            ax.set_zlim(center[2]-extent[2]/2, center[2]+extent[2]/2)
            ax.set_box_aspect(extent)
            ax.set_proj_type('ortho')
            ax.view_init(elev=28, azim=-135)
            ax.set_axis_off()
            ax.set_title(f'{mod[0]} · {"조립 위치" if i == 0 else "분해 위치"}', fontsize=14)
    fig.suptitle('H · C · A 조립성 개선 후보 — 실제 CAD에서 추출한 표시 형상', fontsize=17)
    fig.legend(handles=[Patch(color=COLORS['PRINT'], label='출력물'), Patch(color=COLORS['OTHER'], label='구매품 참조 외형'), Patch(color=COLORS['HARDWARE_REF'], label='체결품')], loc='lower center', ncol=3, frameon=False)
    fig.text(.02, .014, '분해 이동은 설명용 · 실물 치수/강도/구동 미검증 · Pi 5 표시를 실제 보드 배정으로 해석하지 않음', fontsize=10)
    fig.savefig(OUT / 'assembly-overview.png', dpi=145)
    plt.close(fig)


if __name__ == '__main__': main()
