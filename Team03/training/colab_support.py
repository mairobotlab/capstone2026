"""Colab I/O, verified persistent checkpoints, and subprocess helpers. No GPU imports."""
from pathlib import Path
from zipfile import ZipFile,ZIP_DEFLATED
from datetime import datetime,timezone
import hashlib,json,os,shutil,stat,subprocess,sys,tempfile,uuid


def digest(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()


def read(path):return json.loads(Path(path).read_text(encoding='utf-8'))


def atomic(path,obj):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_name(path.name+'.partial-'+uuid.uuid4().hex)
    tmp.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    tmp.replace(path)


def safe(root,relative):
    from pathlib import PurePosixPath
    q=PurePosixPath(relative)
    if not q.parts or q.is_absolute() or '..' in q.parts or '\\' in relative or ':' in relative:raise ValueError('Unsafe ZIP path')
    p=(Path(root)/relative).resolve()
    if not p.is_relative_to(Path(root).resolve()):raise ValueError('Outside archive root')
    return p


def stage_file(source,target):
    source=Path(source);target=Path(target)
    if not source.is_file():raise FileNotFoundError(f'Google Drive에 파일이 없습니다: {source}')
    expected=digest(source);target.parent.mkdir(parents=True,exist_ok=True)
    if not target.exists() or digest(target)!=expected:
        temp=target.with_suffix('.partial')
        shutil.copyfile(source,temp)
        if digest(temp)!=expected:raise IOError('Local copy checksum mismatch')
        temp.replace(target)
    return expected






def bind_persistent(work,save_dir):
    work=Path(work);save_dir=Path(save_dir);work.mkdir(parents=True,exist_ok=True);save_dir.mkdir(parents=True,exist_ok=True)
    mapping={'new_cv_cache':'cv_cache','new_cv':'cv_reports','cv_models':'cv_models','runs':'runs'}
    for local,remote in mapping.items():
        src=work/local;dest=(save_dir/remote).resolve();dest.mkdir(parents=True,exist_ok=True)
        if src.is_symlink():
            if src.resolve()!=dest:raise ValueError('Persistent workspace changed; use a new runtime/local workspace')
        elif src.exists():raise FileExistsError('Local folder already exists where persistent link is expected: '+str(src))
        else:src.symlink_to(dest,target_is_directory=True)


def claim_workspace(save_dir,identity):
    path=Path(save_dir)/'input_identity.json'
    if path.exists() and read(path)!=identity:raise ValueError('저장 폴더의 입력/코드가 다릅니다. SAVE_DIR를 새 폴더로 지정하세요.')
    atomic(path,identity)


def run_stream(args,log_file,env=None,cwd=None):
    log_file=Path(log_file);log_file.parent.mkdir(parents=True,exist_ok=True)
    with log_file.open('a',encoding='utf-8') as out:
        out.write('\n=== '+datetime.now(timezone.utc).isoformat()+' ===\n');out.flush()
        proc=subprocess.Popen([str(a) for a in args],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                              text=True,encoding='utf-8',errors='replace',bufsize=1,env=env,cwd=cwd,start_new_session=True)
        try:
            for line in proc.stdout:
                print(line,end='',flush=True);out.write(line);out.flush()
            rc=proc.wait()
        except BaseException:
            # Stop only the child process group started by this helper.
            import signal
            try:os.killpg(proc.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:os.killpg(proc.pid,signal.SIGKILL)
                except ProcessLookupError:pass
                proc.wait()
            raise
        finally:
            proc.stdout.close()
        if rc:raise subprocess.CalledProcessError(rc,args)


def committed_files(folder,marker,files):
    folder=Path(folder)
    atomic(folder/marker,{'files':{p.relative_to(folder).as_posix():digest(p) for p in files}})


def check_commit(folder,marker):
    folder=Path(folder)
    if not (folder/marker).is_file():return False
    for name,expected in read(folder/marker)['files'].items():
        path=safe(folder,name)
        if not path.is_file() or digest(path)!=expected:raise ValueError('Saved output corrupted: '+str(path))
    return True


def mark_checkpoint(folder):
    folder=Path(folder)
    required=['adapter_config.json','adapter_model.safetensors','trainer_state.json','optimizer.pt','scheduler.pt']
    if any(not (folder/n).is_file() for n in required):raise ValueError('Incomplete Trainer checkpoint')
    files=[p for p in folder.rglob('*') if p.is_file() and p.name!='checkpoint_complete.json']
    committed_files(folder,'checkpoint_complete.json',files)


def latest_checkpoint(training):
    items=[]
    for path in (Path(training)/'checkpoints').glob('checkpoint-*'):
        try:step=int(path.name.split('-')[-1])
        except ValueError:continue
        if check_commit(path,'checkpoint_complete.json'):
            state=read(path/'trainer_state.json')
            if state['global_step']!=step:raise ValueError('Checkpoint step mismatch')
            items.append((step,path))
    return max(items,key=lambda t:t[0])[1] if items else None


def completed_adapter(training):
    return check_commit(Path(training),'adapter_complete.json')


def mark_adapter(training):
    training=Path(training)
    required=['adapter/adapter_model.safetensors','adapter/adapter_config.json','training_report.json','training_log.json','training_protocol.json']
    if any(not (training/r).is_file() for r in required):raise ValueError('Incomplete saved adapter')
    files=[p for p in (training/'adapter').rglob('*') if p.is_file()]
    files += [training/r for r in required if not r.startswith('adapter/')]
    committed_files(training,'adapter_complete.json',files)


def prepare_resume(training):
    training=Path(training)
    if completed_adapter(training):return None
    # A disconnect may leave an incomplete checkpoint or adapter. Preserve it,
    # and resume only a checksum-verified checkpoint produced after on_save.
    candidates=list((training/'checkpoints').glob('checkpoint-*'))
    for p in candidates:
        if p.is_dir() and not (p/'checkpoint_complete.json').exists():
            dest=training/'incomplete_saves'/f'{p.name}-{uuid.uuid4().hex[:8]}'
            dest.parent.mkdir(parents=True,exist_ok=True);p.rename(dest)
            print('미완료 저장본 보존:',dest,flush=True)
    if (training/'adapter').exists():
        dest=training/'incomplete_saves'/f'adapter-{uuid.uuid4().hex[:8]}'
        dest.parent.mkdir(parents=True,exist_ok=True);(training/'adapter').rename(dest)
        print('미완료 어댑터 보존:',dest,flush=True)
    return latest_checkpoint(training)


def export_results(run_dir,destination):
    run_dir=Path(run_dir);destination=Path(destination)
    if not (run_dir/'complete.json').is_file():raise ValueError('아직 최종 평가가 완료되지 않았습니다.')
    allowed=['before','after','adapter_reload_check','training/adapter']
    files=[p for p in run_dir.iterdir() if p.is_file() and p.suffix in {'.json','.csv'}]
    for relative in allowed:files.extend(p for p in (run_dir/relative).rglob('*') if p.is_file())
    files.extend(run_dir/'training'/n for n in ['training_report.json','training_log.json','training_protocol.json','adapter_complete.json'])
    checks={p.relative_to(run_dir).as_posix():digest(p) for p in files}
    if destination.exists():
        with ZipFile(destination) as z:
            if read_zip_json(z,'checksums.json')!=checks:raise FileExistsError('다른 결과 ZIP이 있습니다. 새 파일명을 사용하세요.')
        return destination
    temp=destination.with_suffix('.partial.zip')
    with ZipFile(temp,'w',compression=ZIP_DEFLATED) as z:
        for path in files:z.write(path,path.relative_to(run_dir).as_posix())
        z.writestr('checksums.json',json.dumps(checks,indent=2))
    with ZipFile(temp) as z:
        for name,expected in checks.items():
            with z.open(name) as f:
                if hashlib.file_digest(f,'sha256').hexdigest()!=expected:raise ValueError('Export checksum mismatch')
    temp.replace(destination);return destination


def read_zip_json(z,name):return json.loads(z.read(name))
