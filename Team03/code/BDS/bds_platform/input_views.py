"""Model-specific input contract; skip tile construction as well as encoding."""
import copy
import hashlib
import inspect
from pathlib import Path
from temporal_evidence import VIEW as SEQUENCE_VIEW, MAX_IMAGES as SEQUENCE_MAX, PIXEL_BUDGET

COUNT={'pitcher_crop':10,'feet_crop':1,'motion_graph':1,'consecutive_tile':1}
KEY10=['pitcher_crop','feet_crop','motion_graph']
VERSION='key10_no_tile_v1'


def records(packet,views):
    if not views:return packet['images']
    if len(views)!=len(set(views)) or set(views)-(COUNT.keys() | {SEQUENCE_VIEW}):raise ValueError('Invalid image views')
    selected=[r for r in packet['images'] if r['view'] in views]
    for view in views:
        if view == SEQUENCE_VIEW:
            count=sum(r['view']==view for r in selected)
            expected=packet.get('metadata',{}).get('additional_images')
            if expected is None or count!=expected or not 0<=count<=SEQUENCE_MAX:raise ValueError('Wrong temporal image count')
            if 'motion_sequence_context' not in packet['measurements']:raise ValueError('Missing temporal context')
            continue
        if sum(r['view']==view for r in selected)!=COUNT[view]:raise ValueError('Wrong image count for '+view)
    return selected


def subset_collator(Q,views):
    class SubsetCollator(Q.ClipCollator):
        def encode(self,row,training=False):
            import torch
            from PIL import Image
            p=self.packets[row['id']];selected=records(p,views);images=[]
            if len(selected)>self.max_images:raise ValueError('Image count exceeds configured budget')
            try:
                content=[dict(type='text',text=Q.prompt_text(p))]
                for r in selected:
                    with Image.open(self.cache/r['path']) as im:
                        rgb=im.convert('RGB');images.append(Q.fit_image(rgb,PIXEL_BUDGET if r['view']==SEQUENCE_VIEW else Q.IMAGE_BUDGETS[r['view']]));rgb.close()
                    caption=r.get('caption') or f'Frame {r["frame"]}; view={r["view"]}; encoded_time={r.get("time_s")}. '
                    content.extend([dict(type='text',text=caption),dict(type='image',image=images[-1])])
                messages=[dict(role='user',content=content)]
                prefix=self.processor.apply_chat_template(messages,tokenize=False,add_generation_prompt=True)
                encoded=self.processor(text=[prefix],images=images,padding=False,return_tensors='pt')
                encoded.pop('token_type_ids',None)
                if training:
                    full_messages=messages+[dict(role='assistant',content=[dict(type='text',text=Q.target_text(row))])]
                    full_text=self.processor.apply_chat_template(full_messages,tokenize=False,add_generation_prompt=False)
                    full=self.processor(text=[full_text],images=images,padding=False,return_tensors='pt')
                    full.pop('token_type_ids',None)
                    labels=Q.completion_mask(encoded['input_ids'][0].tolist(),full['input_ids'][0].tolist())
                    full['labels']=torch.tensor([labels],dtype=torch.long);encoded=full
                if encoded['input_ids'].shape[1]>self.max_tokens:raise ValueError('Token limit exceeded')
                grid=encoded.get('image_grid_thw')
                if grid is None or len(grid)!=len(images):raise ValueError('Image encoding count mismatch')
                self.last_input_audit=dict(id=row['id'],image_count=len(images),views=[r['view'] for r in selected],input_tokens=int(encoded['input_ids'].shape[1]))
                return encoded
            finally:
                for im in images:im.close()
    return SubsetCollator


def install_packet_builder(F,views):
    if not views:return
    if list(views)!=KEY10:raise ValueError('Packet builder supports C3 key10 or original full input')
    # Isolated function copy; the shared training source file is never modified.
    src=inspect.getsource(F.build_packet)
    replacements=[
        ('    indices,why,center=tile_window(observations,measured,phase)', '    indices,why,center=[],None,None'),
        ('version=FEATURE_VERSION)', "version=FEATURE_VERSION, input_views='key10_no_tile_v1')"),
        ('tile_center_source_frame=observations[center][\'source_frame_index_zero_based\']', 'tile_center_source_frame=None'),
        ('tile_is_contiguous=True', 'tile_is_contiguous=False'),
    ]
    for old,new in replacements:
        if src.count(old)!=1:raise ValueError('Unsupported c_features.build_packet: '+old[:70])
        src=src.replace(old,new)
    a=src.index('    # 16 consecutive SOURCE frames');b=src.index('    numbers=new_measurements',a)
    src=src[:a]+"    # Tile intentionally omitted for C3_key10.\n"+src[b:]
    scope=dict(F.__dict__)
    exec(compile(src,'key10_packet_builder','exec'),scope)
    F.build_packet=scope['build_packet']


def install_bridge(F,P,seconds=.2):
    """Merge only brief hand occlusion. Never fill raw pose, speed or stop gaps."""
    original=P.hand_episodes;old_hash=F.code_hash
    def bridged(rows,measured,cfg):
        eps=original(rows,measured,cfg)
        if measured['time_unit']!='encoded_second':return eps
        merged=[]
        for current in eps:
            e=copy.deepcopy(current)
            if merged:
                prev=merged[-1];a=prev['close_end']+1;b=e['join']
                if prev['block']==e['block'] and prev['end_reason']=='wrists_missing' and 0<a<b:
                    gap=range(a,b)
                    dt=rows[b]['timestamp_s']-rows[a]['timestamp_s']
                    # A visible separation / ambiguous-but-visible wrist never bridges.
                    missing=all(measured['features'][i]['hand_join']['state'] in ('UNKNOWN','HOLD') and measured['features'][i]['hand_gap'] is None for i in gap)
                    if missing and dt<=seconds+1e-9:
                        prev.setdefault('bridged_gaps',[]).append(dict(start=a,end=b-1,seconds=dt))
                        for key in ('close_end','end_reason','separation','episode_end'):prev[key]=e[key]
                        continue
            merged.append(e)
        return merged
    P.hand_episodes=bridged
    F.code_hash=lambda:hashlib.sha256((old_hash()+VERSION+str(seconds)+hashlib.sha256(Path(__file__).read_bytes()).hexdigest()).encode()).hexdigest()
