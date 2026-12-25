"""Use an isolated CUDA12.8 CV process while retaining the original Qwen environment."""
import argparse
import importlib.metadata as metadata
import json
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent


def snapshot():
    return dict(prefix=sys.prefix, executable=sys.executable,
                packages={d.metadata['Name'].lower().replace('_', '-'): d.version for d in metadata.distributions()})


def save(path, obj):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.partial.json')
    temporary.write_text(json.dumps(obj, ensure_ascii=False, indent=2), encoding='utf-8')
    temporary.replace(path)


def worker_python(root=HERE, environ=None, fallback=None):
    env = os.environ if environ is None else environ
    explicit = env.get('BDS_CV_PYTHON')
    target = Path(explicit).expanduser() if explicit else Path(root)/'.venv_cv_cu128/bin/python'
    if explicit or target.exists():
        if not target.is_file():
            raise FileNotFoundError(f'CV Python not found: {target}')
        if not explicit:
            marker = target.parent.parent/'bds_cv_ready.json'
            if not marker.is_file():
                raise RuntimeError('CV environment setup is incomplete. Run bash setup_cv_env.sh first.')
            ready = json.loads(marker.read_text(encoding='utf-8'))
            if not ready.get('actual_cv_cuda_verified') or ready.get('cuda') != '12.8':
                raise RuntimeError('CV environment verification is missing. Run bash setup_cv_env.sh.')
        # Do not resolve the Python symlink: it belongs to this venv, even if it points to a shared interpreter.
        return str(target.absolute())
    return fallback or sys.executable


def worker_env(python, environ=None):
    env = dict(os.environ if environ is None else environ)
    env.pop('PYTHONHOME', None)
    env.pop('PYTHONPATH', None)
    env['PYTHONNOUSERSITE'] = '1'
    prefix = Path(python).absolute().parent.parent
    env['VIRTUAL_ENV'] = str(prefix)
    env['PATH'] = str(Path(python).absolute().parent) + os.pathsep + env.get('PATH', '')
    # Prefer the CV environment's libraries; preserve other paths used by the GPU driver.
    libraries = sorted(prefix.glob('lib/python*/site-packages/nvidia/*/lib'))
    libraries += sorted(prefix.glob('lib/python*/site-packages/torch/lib'))
    if libraries:
        env['LD_LIBRARY_PATH'] = os.pathsep.join([str(p) for p in libraries] + ([env['LD_LIBRARY_PATH']] if env.get('LD_LIBRARY_PATH') else []))
    return env


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=['snapshot', 'compare', 'verify', 'launch'])
    parser.add_argument('--output', type=Path)
    parser.add_argument('--before', type=Path)
    parser.add_argument('--python', dest='python_path')
    # Child command arguments belong only after a -- separator.
    raw = sys.argv[1:]
    if '--' in raw:
        i = raw.index('--'); command_args = raw[i+1:]; raw = raw[:i]
    else:
        command_args = []
    args = parser.parse_args(raw)
    if args.command == 'snapshot':
        save(args.output, snapshot())
    elif args.command == 'compare':
        previous = json.loads(args.before.read_text(encoding='utf-8'))
        current = snapshot()
        if previous != current:
            raise RuntimeError('The original Qwen environment changed during CV setup. Inspect the package snapshot.')
        print('기존 Qwen 가상환경 패키지 변경 없음', flush=True)
    elif args.command == 'launch':
        if not args.python_path or not command_args:
            parser.error('launch requires --python and -- script arguments')
        subprocess.run([args.python_path] + command_args, env=worker_env(args.python_path), check=True)
    elif args.command == 'verify':
        import numpy as np
        import torch
        import torchvision
        if torch.version.cuda != '12.8' or not torch.cuda.is_available():
            raise RuntimeError(f'Expected isolated CUDA12.8 PyTorch; got {torch.__version__}, CUDA={torch.version.cuda}')
        boxes = torch.tensor([[0., 0., 10., 10.], [0., 0., 10., 10.], [30., 30., 40., 40.]], device='cuda')
        keep = torchvision.ops.nms(boxes, torch.tensor([.9, .8, .7], device='cuda'), .5)
        if keep.cpu().tolist() != [0, 2]:
            raise RuntimeError('torchvision CUDA NMS failed')
        sys.path.insert(0, str(HERE/'cv'))
        from cv_engine import PitcherCVEngine
        # Use the same frozen detector and pose engine as production. Already downloaded weights are reused.
        engine = PitcherCVEngine(HERE/'work/cv_models')
        engine.step(np.zeros((640, 640, 3), dtype=np.uint8), 0, 0.)
        xy, score = engine.pose(np.zeros((256, 192, 3), dtype=np.uint8), bboxes=[[0, 0, 192, 256]])
        providers = engine.pose.session.get_providers()
        if 'CUDAExecutionProvider' not in providers or np.asarray(xy).shape[-2:] != (26, 2):
            raise RuntimeError('Actual RTMPose CUDA inference failed')
        if not np.isfinite(xy).all() or not np.isfinite(score).all():
            raise RuntimeError('Nonfinite synthetic RTMPose output')
        torch.cuda.synchronize()
        report = dict(actual_cv_cuda_verified=True, cuda=torch.version.cuda, torch=torch.__version__,
                      torchvision=torchvision.__version__, onnxruntime=metadata.version('onnxruntime-gpu'),
                      providers=providers, pitcher_and_object_detectors_executed=True, pose_forward_executed=True,
                      human_pose_accuracy_test=False, environment=snapshot())
        save(args.output, report)
        print('별도 CV 환경 GPU 추론 확인 완료', flush=True)


if __name__ == '__main__':
    main()
