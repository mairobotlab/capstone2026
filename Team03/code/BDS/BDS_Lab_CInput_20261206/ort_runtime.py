"""Pin ORT to the existing PyTorch CUDA ABI and verify an actual RTMPose CUDA session.

Reference: https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html
This does not change the observation engine, cached measurements or model weights.
"""
import argparse
import importlib.metadata as metadata
import json
from pathlib import Path


def pinned_requirement(cuda, cudnn):
    if not cuda or cudnn is None or cudnn // 10000 != 9:
        raise RuntimeError(f'Expected an existing CUDA PyTorch with cuDNN 9; CUDA={cuda}, cuDNN={cudnn}. No packages changed.')
    major, minor = map(int, cuda.split('.')[:2])
    if major == 12:
        version = '1.22.0' if minor >= 8 else '1.20.1'
    elif major == 13:
        version = '1.27.0'
    else:
        raise RuntimeError(f'Unsupported existing PyTorch CUDA {cuda}. No packages changed.')
    return 'onnxruntime-gpu==' + version


def protected_versions():
    result = {}
    for dist in metadata.distributions():
        name = dist.metadata['Name'].lower().replace('_', '-')
        if name in {'torch', 'torchvision', 'torchaudio', 'triton', 'bitsandbytes'} or name.startswith('nvidia-'):
            result[name] = dist.version
    return result


def dump(path, obj):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=2), encoding='utf-8')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=['plan', 'check'])
    parser.add_argument('--report-dir', type=Path, default=Path('work/runtime_repair'))
    args = parser.parse_args()
    import torch
    if not torch.cuda.is_available():
        raise RuntimeError('PyTorch CUDA is not available. Stop before changing ONNX Runtime.')
    # Importing torch preloads its CUDA/cuDNN runtime before ORT creates a session.
    cuda, cudnn = torch.version.cuda, torch.backends.cudnn.version()
    requirement = pinned_requirement(cuda, cudnn)
    if args.command == 'plan':
        # Prove the existing torch can execute on CUDA before touching ORT.
        x = torch.ones((2, 2), device='cuda')
        assert torch.allclose(x @ x, torch.full_like(x, 2))
        torch.cuda.synchronize()
        versions = protected_versions()
        dump(args.report_dir / 'before.json', dict(torch=torch.__version__, cuda=cuda, cudnn=cudnn,
             requirement=requirement, protected_versions=versions))
        (args.report_dir / 'protected_constraints.txt').write_text(
            ''.join(f'{name}=={version}\n' for name, version in sorted(versions.items())), encoding='utf-8')
        # stdout is consumed by repair_ort_cuda.sh as one package specifier.
        print(requirement)
        return

    before = json.loads((args.report_dir / 'before.json').read_text(encoding='utf-8'))
    if protected_versions() != before['protected_versions']:
        raise RuntimeError('Protected PyTorch/NVIDIA package versions changed; inspect before.json.')
    import onnxruntime as ort
    import numpy as np
    from rtmlib import RTMPose, BodyWithFeet
    expected = requirement.split('==', 1)[1]
    if ort.__version__ != expected:
        raise RuntimeError(f'ORT module version {ort.__version__} != expected {expected}; possible overlapping packages.')
    if hasattr(ort, 'preload_dlls'):
        ort.preload_dlls()
    print('PyTorch:', torch.__version__, '/ CUDA:', cuda, '/ cuDNN:', cudnn, flush=True)
    print('ONNX Runtime:', ort.__version__, flush=True)
    spec = BodyWithFeet.MODE['balanced']
    pose = RTMPose(spec['pose'], model_input_size=tuple(spec['pose_input_size']), backend='onnxruntime', device='cuda')
    providers = pose.session.get_providers()
    if 'CUDAExecutionProvider' not in providers:
        raise RuntimeError('Actual RTMPose session fell back to CPU. Check the CUDA library error above.')
    w, h = map(int, spec['pose_input_size'])
    keypoints, scores = pose(np.zeros((h, w, 3), dtype=np.uint8), bboxes=[[0, 0, w, h]])
    if np.asarray(keypoints).shape[-2:] != (26, 2) or not np.isfinite(keypoints).all() or not np.isfinite(scores).all():
        raise RuntimeError('RTMPose returned an unexpected result on the synthetic inference test.')
    torch.cuda.synchronize()
    report = dict(torch=torch.__version__, cuda=cuda, cudnn=cudnn, onnxruntime=ort.__version__,
                  providers=providers, actual_pose_inference_completed=True, human_pose_accuracy_test=False,
                  keypoints_shape=list(np.asarray(keypoints).shape), protected_packages_unchanged=True)
    dump(args.report_dir / 'ort_cuda_check.json', report)
    print('RTMPose CUDA 실제 추론 확인 완료', flush=True)


if __name__ == '__main__':
    main()
