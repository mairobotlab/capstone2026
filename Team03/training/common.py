from pathlib import Path, PurePosixPath
import hashlib,json,os,stat,tempfile,zipfile

HERE=Path(__file__).resolve().parent
def read(p):return json.loads(Path(p).read_text(encoding='utf-8'))
def rows(p):return [json.loads(s) for s in Path(p).read_text(encoding='utf-8').splitlines() if s.strip()]
def sha(p):
    with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def identity(obj):return hashlib.sha256(json.dumps(obj,sort_keys=True,ensure_ascii=False).encode()).hexdigest()
def write(p,obj):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
    tmp=p.with_suffix(p.suffix+'.partial');tmp.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8');tmp.replace(p)
def lines(p,data):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
    tmp=p.with_suffix(p.suffix+'.partial');tmp.write_text(''.join(json.dumps(r,ensure_ascii=False,allow_nan=False)+'\n' for r in data),encoding='utf-8');tmp.replace(p)
def safe(root,rel):
    q=PurePosixPath(rel)
    if not q.parts or q.is_absolute() or '..' in q.parts or '\\' in rel or ':' in rel:raise ValueError('Unsafe path: '+rel)
    p=(Path(root)/rel).resolve()
    if not p.is_relative_to(Path(root).resolve()):raise ValueError('Path outside root')
    return p
def verify_split(train,val,guard):
    if len(train)!=168 or len(val)!=41:raise ValueError('Expected train168 / val41')
    for key in ['id','group_id','source_sha256','event_key']:
        a=[r.get(key) for r in train if r.get(key)];b=[r.get(key) for r in val if r.get(key)];g={r.get(key) for r in guard if r.get(key)}
        if (key!='group_id' and (len(set(a))!=len(a) or len(set(b))!=len(b))) or set(a)&set(b) or (set(a)|set(b))&g:raise ValueError('Duplicate/leakage: '+key)
    if not all(r['split']=='train' and r['supervised_eligible'] for r in train):raise ValueError('Invalid training row')
    if not all(r['split']=='val' for r in val):raise ValueError('Validation split changed')
def verify_data(root,full=True):
    root=Path(root);checks=read(root/'checksums.json')
    for name,h in checks.items():
        p=safe(root,name)
        if not p.is_file() or (full and sha(p)!=h):raise ValueError('Data checksum failure: '+name)
    tr=rows(root/'metadata/train.jsonl');va=rows(root/'metadata/val.jsonl');cfg=read(root/'metadata/config.json')
    old=read(root/'metadata/frozen_previous_dataset.json')
    if va[:21]!=old['old_val'] or tr[:79]!=old['old_train']:raise ValueError('Frozen original labels/splits changed')
    verify_split(tr,va,old['reserved_guard'])
    if len([r for r in tr if r['label_source']=='user_declared_normal_20261206'])!=80 or len([r for r in va if r['label_source']=='user_declared_normal_20261206'])!=20:raise ValueError('Expected new normals: train80 / val20')
    return tr,va,cfg
def unpack(archive,work):
    work=Path(work);work.mkdir(parents=True,exist_ok=True);dest=work/'data';h=sha(archive)
    if dest.exists():
        if read(work/'data_identity.json')['archive_sha256']!=h:raise ValueError('Different dataset; use new --work')
        verify_data(dest);return dest
    with tempfile.TemporaryDirectory(prefix='unpack_',dir=work) as tmp,zipfile.ZipFile(archive) as z:
        names=set()
        for item in z.infolist():
            safe(tmp,item.filename)
            if item.filename.casefold() in names or stat.S_ISLNK(item.external_attr>>16) or item.flag_bits&1:raise ValueError('Unsafe ZIP')
            names.add(item.filename.casefold())
        if sum(i.file_size for i in z.infolist())>12*2**30:raise ValueError('Unexpected ZIP size')
        z.extractall(tmp);roots=list(Path(tmp).glob('*/checksums.json'))
        if len(roots)!=1:raise ValueError('Expected one dataset root')
        root=roots[0].parent;verify_data(root);root.rename(dest)
    write(work/'data_identity.json',dict(archive_sha256=h));return dest

