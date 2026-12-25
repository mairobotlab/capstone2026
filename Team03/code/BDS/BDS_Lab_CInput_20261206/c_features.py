"""C-format inputs from all-frame observations, without access to labels or source titles."""
from pathlib import Path
import html,json,math,sys
import numpy as np
from PIL import Image,ImageDraw
from common import HERE,read,rows,sha,write,identity
from measurements import measure,connected
from phase_core import analyse,new_measurements,blocks
from stage_selector import select,candidate_groups
sys.path.insert(0,str(HERE/'cv'))
from cv_worker import get_frames,crop

FEATURE_VERSION='C_phase3.2_graph_tile_v1'

def code_hash():
    return identity({n:sha(HERE/n) for n in ['c_features.py','phase_core.py','stage_selector.py','measurements.py']})

def tile_window(observations,measured,phase):
    # No frames from different cameras, pitcher tracks or disconnected frame indices are stitched together.
    groups=candidate_groups(observations,measured,phase)
    choices=[(g['center'],'post-join low-motion boundary') for g in groups if g['usable'] and g['kind']=='post_low_motion_boundary']
    choices += [(g['center'],'main-action candidate') for g in groups if g['usable'] and g['kind']=='main_action_candidate']
    regions=blocks(observations,measured)
    for center,why in choices:
        block=next((b for b in regions if b[0]<=center<=b[-1] and len(b)>=16),None)
        if block:
            start=max(block[0],min(center-8,block[-1]-15))
            return list(range(start,start+16)),why,center
    if not regions:raise ValueError('No continuous pitcher observations')
    block=max(regions,key=len);center=block[len(block)//2]
    if len(block)<16:raise ValueError('No 16 contiguous pitcher frames; inspect ROI/detections. No fake repeated frames.')
    start=max(block[0],min(center-8,block[-1]-15))
    return list(range(start,start+16)),'longest continuous observation block; phase boundary unavailable',center

def graph_image(observations,measured,phase,path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    seconds=measured['time_unit']=='encoded_second'
    x=np.array([r['timestamp_s'] if seconds else r['source_frame_index_zero_based'] for r in observations])
    fig,ax=plt.subplots(figsize=(9,3),dpi=100)
    for group,color in [('torso','#212121'),('arms','#b84929'),('legs','#7562a5')]:
        y=np.array([f['group_speed'].get(group) if f['group_speed'].get(group) is not None else np.nan for f in measured['features']])
        for i in range(1,len(y)):
            if not connected(observations[i-1],observations[i],seconds,measured['config']):y[i]=np.nan
        ax.plot(x,y,lw=1,color=color,label=group)
    threshold=measured['config']['low_motion_per_second' if seconds else 'low_motion_per_source_frame']
    ax.axhline(threshold,color='#2268aa',ls='--',lw=1,label='experimental low-motion threshold')
    for k,r in enumerate(phase['gated_low_motion_runs']):
        ax.axvspan(x[r['start']],x[r['end']],color='#2268aa',alpha=.16,label='qualified low-motion candidate' if k==0 else None)
    for i,e in enumerate(phase['episodes'][:4]):
        ready=e['readiness']['first_ready']
        if ready is not None:ax.axvline(x[ready],color='#2b845d',alpha=.65,lw=1,label='preparation candidate' if i==0 else None)
    ax.set_xlabel('encoded seconds (real-time speed unverified)' if seconds else 'source frame (FPS unknown)')
    ax.set_ylabel('body heights / second' if seconds else 'body heights / frame')
    ax.set_title('Observed joint motion — missing values are gaps, not zero',fontsize=10)
    ax.set_ylim(bottom=0);ax.legend(loc='upper right',fontsize=6,ncol=2);fig.tight_layout();fig.savefig(path);plt.close(fig)

def build_packet(row,root,obs_path,output,cfg):
    # The caller provides only id, visual and provided_annotations. Labels never reach this function.
    if set(row)-{'id','visual','provided_annotations'}:raise ValueError('Unexpected label/context field passed to visual processing')
    import cv2
    output=Path(output);sid=row['id'];folder=output/sid;folder.mkdir(parents=True,exist_ok=True)
    packet_path=folder/'packet.json';receipt_path=folder/'C_complete.json'
    key=dict(source_signature=cfg['assets'][sid],observations_sha256=sha(obs_path),feature_code_hash=code_hash(),
        measurement_config=cfg['measurements'],version=FEATURE_VERSION)
    if receipt_path.exists():
        receipt=read(receipt_path)
        if receipt['key']!=key:raise ValueError('C input configuration changed; use a new work folder')
        for rel,h in receipt['outputs'].items():
            if sha(output/rel)!=h:raise ValueError('Corrupt C packet: '+rel)
        return read(packet_path)
    observations=rows(obs_path);measured=measure(observations,cfg['measurements']);phase=analyse(observations,measured)
    anchors,selection=select(observations,measured,phase,10)
    indices,why,center=tile_window(observations,measured,phase)
    foot_i=next((i for i,reason in anchors if 'candidate' in reason),anchors[0][0])
    wanted=sorted({i for i,_ in anchors}|set(indices)|{foot_i})
    frames=get_frames(row,root,wanted,observations,cv2);images=[]
    for n,(i,reason) in enumerate(anchors):
        im,box=crop(frames[i],observations[i]['pitcher']['bbox'])
        path=folder/f'anchor_{n:02d}.jpg'
        if not cv2.imwrite(str(path),im,[cv2.IMWRITE_JPEG_QUALITY,92]):raise IOError(path)
        images.append(dict(path=path.relative_to(output).as_posix(),frame=observations[i]['source_frame_index_zero_based'],time_s=observations[i].get('timestamp_s'),view='pitcher_crop',selection_reason=reason))
    im,_=crop(frames[foot_i],observations[foot_i]['pitcher']['bbox'],foot=True)
    if not cv2.imwrite(str(folder/'feet.jpg'),im):raise IOError('Feet image write failed')
    images.append(dict(path=f'{sid}/feet.jpg',frame=observations[foot_i]['source_frame_index_zero_based'],time_s=observations[foot_i].get('timestamp_s'),view='feet_crop'))
    graph_image(observations,measured,phase,folder/'motion_graph.png')
    images.append(dict(path=f'{sid}/motion_graph.png',frame=None,time_s=None,view='motion_graph',caption='All-frame joint-motion measurements. Shaded intervals are qualified low-motion candidates, not confirmed legal stops.'))
    # 16 consecutive SOURCE frames, NOT 16 existing sparse anchors.
    sheet=Image.new('RGB',(800,1040),'white');draw=ImageDraw.Draw(sheet)
    tile_frames=[]
    for n,i in enumerate(indices):
        im,_=crop(frames[i],observations[i]['pitcher']['bbox'])
        pil=Image.fromarray(cv2.cvtColor(im,cv2.COLOR_BGR2RGB));pil.thumbnail((196,230))
        x=(n%4)*200;y=(n//4)*260;sheet.paste(pil,(x+(200-pil.width)//2,y+25))
        f=observations[i]['source_frame_index_zero_based'];t=observations[i].get('timestamp_s');tile_frames.append(f)
        draw.text((x+4,y+4),f'f{f}'+(f' / {t:.3f}s' if t is not None else ''),fill='black')
    sheet.save(folder/'consecutive_tile.jpg',quality=94)
    images.append(dict(path=f'{sid}/consecutive_tile.jpg',frame=None,time_s=None,view='consecutive_tile',
        caption=f'16 consecutive source frames {tile_frames[0]}..{tile_frames[-1]}; {why}. Read left-to-right, top-to-bottom.',source_frames=tile_frames))
    numbers=new_measurements(observations,measured,phase,anchors)
    # Keep runner presence UNKNOWN for every source in the main classifier, as in the previous experiment.
    # Source-record runner context stays in the manifest, never selectively injected only for new negatives.
    packet=dict(id=sid,source_signature=cfg['assets'][sid],images=images,measurements=numbers,
        format=FEATURE_VERSION,selection_uses_ground_truth_class=False,
        metadata=dict(all_frames=len(observations),pose_frames=sum(bool(r.get('pitcher')) for r in observations),
            tile_selection_reason=why,tile_center_source_frame=observations[center]['source_frame_index_zero_based'],
            tile_is_contiguous=True,tile_is_sparse_anchor_montage=False,audio_used=False,video_tensor_used=False),
        observation_hash=sha(obs_path))
    write(folder/'phase_analysis.json',phase);write(folder/'selection_audit.json',selection);write(folder/'measurements_full.json',measured)
    write(packet_path,packet)
    write(receipt_path,dict(key=key,outputs={p.relative_to(output).as_posix():sha(p) for p in folder.iterdir() if p.is_file() and p.name!='C_complete.json'}))
    return packet

def preview(output,packets):
    output=Path(output);parts=['<!doctype html><meta charset="utf-8"><title>BDS C 입력 확인</title><style>body{font:15px sans-serif;background:#eef2f7;margin:24px;color:#182d4a}section{background:white;padding:20px;margin:20px 0}img{max-width:230px;max-height:300px}figure{display:inline-block;margin:4px}pre{white-space:pre-wrap} .extra img{max-width:850px;max-height:1000px}</style><h1>C 입력: 프레임·측정값·그래프·연속 타일</h1>']
    for p in packets:
        parts.append('<section><h2>'+html.escape(p['id'])+'</h2>')
        for im in p['images']:
            parts.append(f'<figure class="{"extra" if im["view"] in {"motion_graph","consecutive_tile"} else ""}"><figcaption>{html.escape(im["view"])} / f{im["frame"]}</figcaption><img loading="lazy" src="{html.escape(im["path"])}"></figure>')
        parts.append('<details><summary>측정값</summary><pre>'+html.escape(json.dumps(p['measurements'],ensure_ascii=False,indent=2))+'</pre></details></section>')
    (output/'index.html').write_text(''.join(parts),encoding='utf-8')
