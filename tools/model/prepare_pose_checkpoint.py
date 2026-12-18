#!/usr/bin/env python3
"""将港科训练 checkpoint 导出为保留原网络参数的推理 checkpoint。

仅需离线准备时运行：解释器需要 torch、Ultralytics、NumPy 2 和
albumentations==2.0.8。运行定位节点不需要这些训练增强对象。
"""
import argparse
import hashlib
from pathlib import Path
import pickletools
import zipfile


def prepare(source, destination):
    import torch

    source = Path(source).expanduser().resolve()
    destination = Path(destination).expanduser().resolve()
    if source == destination or destination.exists():
        raise ValueError('输出必须是不存在的新文件，禁止覆盖原权重或已有副本')
    source_hash = hashlib.sha256(source.read_bytes()).hexdigest()
    checkpoint = torch.load(source, map_location='cpu', weights_only=False)
    model = checkpoint.get('ema') or checkpoint.get('model')
    if not isinstance(model, torch.nn.Module):
        raise ValueError('源文件没有可用的 Ultralytics 网络')
    if model.names != {0: 'pillar', 1: 'exchange'}:
        raise ValueError('源模型类别与科技核心模型不匹配')
    if tuple(model.model[-1].kpt_shape) != (12, 3):
        raise ValueError('源模型不是预期的 12 点 pose 模型')
    expected = {key: value.detach().clone() for key, value in model.state_dict().items()}
    # args 含训练时的增强与随机数状态，推理仅保留任务和输入尺寸。
    args = {'task': 'pose', 'imgsz': 640}
    model.args = args.copy()
    if hasattr(model, 'criterion'):
        delattr(model, 'criterion')  # 训练损失对象的 hyp 也保存了增强及随机数状态。
    output = {'model': model, 'train_args': args,
              'source_sha256': source_hash,
              'source_model': 'hkustenterprize/RM26_engineer_exchange_model/yolopose/v11.02/best.pt',
              'license': 'AGPL-3.0'}
    destination.parent.mkdir(parents=True, exist_ok=True)
    torch.save(output, destination)
    restored = torch.load(destination, map_location='cpu', weights_only=False)['model']
    actual = restored.state_dict()
    if expected.keys() != actual.keys() or any(
            not torch.equal(value, actual[key]) for key, value in expected.items()):
        destination.unlink()
        raise ValueError('导出后网络参数或 buffer 改变，已删除本次生成的副本')
    with zipfile.ZipFile(destination) as archive:
        data = archive.read(next(n for n in archive.namelist() if n.endswith('/data.pkl')))
    references = [str(arg) for op, arg, _ in pickletools.genops(data) if op.name == 'GLOBAL']
    if any('albumentations' in ref or 'numpy.random' in ref for ref in references):
        destination.unlink()
        raise ValueError('导出文件仍含训练增强／随机数对象，已删除本次生成的副本')
    print(f'已生成 {destination}；{len(expected)} 个参数／buffer 逐项一致。')
    print(f'源 SHA-256: {source_hash}')
    print(f'推理副本 SHA-256: {hashlib.sha256(destination.read_bytes()).hexdigest()}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source')
    parser.add_argument('destination')
    args = parser.parse_args()
    prepare(args.source, args.destination)
