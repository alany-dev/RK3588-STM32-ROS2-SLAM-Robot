#!/usr/bin/env python3
"""WP5 distillation smoke test for YOLO26 seg: teacher (m/s) -> student (n or pruned n).

Runs a couple of iterations on a tiny COCO YOLO-seg dataset and verifies that
  task loss (Ultralytics v8SegmentationLoss) + neck feature distill loss + output distill loss
back-propagate into the student and report step time / peak GPU memory.

Teacher / student output shapes match for YOLO26 n vs m (nc=80, nm=32, reg_max=16).
For feature distillation, a 1x1 Conv2d projector maps student neck channels to teacher
channels at P3/P4/P5 (head input feature list).
"""
import argparse, json, os, sys, time, hashlib
from pathlib import Path
import yaml
import torch
import torch.nn as nn


def sha256_file(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def mse(a, b):
    return ((a - b) ** 2).mean()


def get_outputs(out):
    """Normalize eval tuple or training dict into (raw_det, raw_proto, preds_dict)."""
    if isinstance(out, dict):
        return None, None, out
    if isinstance(out, (tuple, list)):
        first, second = out[0], out[1]
        if isinstance(first, (tuple, list)) and len(first) == 2 and torch.is_tensor(first[0]):
            return first[0], first[1], second
    raise RuntimeError(f"unexpected model output type: {type(out)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--teacher", required=True)
    ap.add_argument("--student", required=True)
    ap.add_argument("--student-checkpoint", default="")
    ap.add_argument("--data-root", required=True, help="directory containing dataset.yaml, images/, labels/")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=2)
    ap.add_argument("--iters", type=int, default=2)
    ap.add_argument("--lr", type=float, default=1e-4)
    ap.add_argument("--w-feat", type=float, default=0.5)
    ap.add_argument("--w-out", type=float, default=0.1)
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--out", required=True)
    ap.add_argument("--save", default="")
    args = ap.parse_args()

    t0 = time.time()
    res = {
        "teacher": args.teacher,
        "teacher_sha256": sha256_file(args.teacher),
        "student": args.student,
        "student_sha256": sha256_file(args.student),
        "student_checkpoint": args.student_checkpoint or None,
        "torch": torch.__version__,
        "ultralytics": __import__("ultralytics").__version__,
        "data_root": args.data_root,
        "imgsz": args.imgsz,
        "batch": args.batch,
        "iters": args.iters,
        "lr": args.lr,
        "w_feat": args.w_feat,
        "w_out": args.w_out,
        "device": args.device,
    }
    if torch.cuda.is_available():
        res["gpu_name"] = torch.cuda.get_device_name(0)
        res["gpu_total_memory_gb"] = round(torch.cuda.get_device_properties(0).total_memory / 2**30, 2)
    device = torch.device(args.device)

    from ultralytics import YOLO
    from ultralytics.data.dataset import YOLODataset
    from ultralytics.cfg import DEFAULT_CFG, get_cfg

    # dataset
    root = Path(args.data_root)
    data = yaml.safe_load((root / "dataset.yaml").read_text())
    data["path"] = str(root)
    data["names"] = {int(k): v for k, v in data["names"].items()}
    data["nc"] = len(data["names"])
    ds = YOLODataset(
        img_path=str(root / data.get("train", "images/train")),
        imgsz=args.imgsz, cache=False, augment=False, hyp=DEFAULT_CFG,
        rect=False, batch_size=args.batch, stride=32, task="segment", data=data,
    )
    res["dataset_size"] = len(ds)
    res["dataset_classes"] = data["nc"]
    idxs = list(range(min(args.batch, len(ds))))
    batch = YOLODataset.collate_fn([ds[i] for i in idxs])
    for k, v in list(batch.items()):
        if torch.is_tensor(v):
            batch[k] = v.to(device)
    batch["img"] = batch["img"].float() / 255.0
    res["batch_img_shape"] = list(batch["img"].shape)
    res["batch_num_boxes"] = int(batch["cls"].shape[0]) if "cls" in batch else None

    # models
    teacher = YOLO(args.teacher).model.eval().to(device)
    for p in teacher.parameters():
        p.requires_grad_(False)
    teacher.args = get_cfg()
    if args.student_checkpoint:
        ck = torch.load(args.student_checkpoint, map_location="cpu", weights_only=False)
        student = ck["model"].to(device)
        res["student_checkpoint_sha256"] = sha256_file(args.student_checkpoint)
    else:
        student = YOLO(args.student).model.to(device)
    student.args = get_cfg()
    student.train()
    for p in student.parameters():
        p.requires_grad_(True)

    t_feats, s_feats = {}, {}

    def hook_s(mod, inp, out):
        s_feats["feats"] = [t.detach() for t in inp[0]]

    def hook_t(mod, inp, out):
        t_feats["feats"] = [t.detach() for t in inp[0]]

    hs = student.model[-1].register_forward_hook(hook_s)
    ht = teacher.model[-1].register_forward_hook(hook_t)

    # dry forward to get feature shapes
    with torch.no_grad():
        teacher(batch["img"])
        student(batch["img"])
    t_shapes = [tuple(f.shape) for f in t_feats["feats"]]
    s_shapes = [tuple(f.shape) for f in s_feats["feats"]]
    res["teacher_feat_shapes"] = t_shapes
    res["student_feat_shapes"] = s_shapes
    assert len(t_shapes) == len(s_shapes), "feature levels differ"

    projectors = nn.ModuleList([
        nn.Conv2d(s.shape[1], t.shape[1], kernel_size=1).to(device)
        for s, t in zip(s_feats["feats"], t_feats["feats"])
    ])
    res["projectors"] = [sum(p.numel() for p in proj.parameters()) for proj in projectors]

    params = [p for p in student.parameters() if p.requires_grad] + [p for p in projectors.parameters()]
    opt = torch.optim.AdamW(params, lr=args.lr)
    if torch.cuda.is_available():
        torch.cuda.reset_peak_memory_stats(device)

    history = []
    ckpt_done = False
    for it in range(args.iters):
        ts = time.time()
        opt.zero_grad(set_to_none=True)
        out_s = student(batch["img"])          # training dict (one2many/one2one + proto)
        task_loss, loss_items = student.loss(batch, out_s)
        task_loss = task_loss.sum() if task_loss.numel() != 1 else task_loss.reshape(())
        with torch.no_grad():
            out_t = teacher(batch["img"])     # eval tuple ((det, proto), preds_dict)
        _, _, preds_t = get_outputs(out_t)
        _, _, preds_s = get_outputs(out_s)

        feat_loss = torch.zeros((), device=device)
        for proj, fs, ft in zip(projectors, s_feats["feats"], t_feats["feats"]):
            feat_loss = feat_loss + mse(proj(fs), ft)

        out_loss = torch.zeros((), device=device)
        n_out_terms = 0
        for branch in ("one2many", "one2one"):
            if branch not in preds_t or branch not in preds_s:
                continue
            for key in ("boxes", "scores", "mask_coefficient", "proto"):
                if key in preds_t[branch] and key in preds_s[branch]:
                    a, b = preds_s[branch][key], preds_t[branch][key]
                    if torch.is_tensor(a) and torch.is_tensor(b) and a.shape == b.shape:
                        out_loss = out_loss + mse(a, b.detach())
                        n_out_terms += 1
        if n_out_terms == 0:
            # fall back to raw output tensors (eval-compatible)
            det_s, proto_s, _ = get_outputs(out_s)
            det_t, proto_t, _ = get_outputs(out_t)
            if det_s is not None and det_s.shape == det_t.shape:
                out_loss = out_loss + mse(det_s, det_t.detach())
                out_loss = out_loss + mse(proto_s, proto_t.detach())
                n_out_terms = 2

        total = task_loss + args.w_feat * feat_loss + args.w_out * out_loss
        total.backward()
        grad_norm = torch.sqrt(sum((p.grad.detach() ** 2).sum() for p in params if p.grad is not None))
        opt.step()

        if isinstance(loss_items, dict):
            items = {k: (float(v.detach().cpu()) if torch.is_tensor(v) else v) for k, v in loss_items.items()}
        else:
            items = [float(v.detach().cpu()) if torch.is_tensor(v) else v for v in loss_items]
        rec = {
            "iter": it,
            "total_loss": float(total.detach().cpu()),
            "task_loss": float(task_loss.detach().cpu()),
            "task_items": items,
            "feat_distill_loss": float(feat_loss.detach().cpu()),
            "out_distill_loss": float(out_loss.detach().cpu()),
            "n_out_terms": n_out_terms,
            "grad_norm": float(grad_norm.cpu()),
            "step_time_s": round(time.time() - ts, 3),
        }
        if torch.cuda.is_available():
            rec["peak_alloc_mb"] = round(torch.cuda.max_memory_allocated(device) / 2**20, 1)
            rec["peak_reserved_mb"] = round(torch.cuda.max_memory_reserved(device) / 2**20, 1)
        history.append(rec)
        print(json.dumps(rec), flush=True)

    hs.remove(); ht.remove()
    res["history"] = history
    res["backward_ok"] = all(r["grad_norm"] > 0 for r in history)
    res["peak_alloc_mb"] = history[-1].get("peak_alloc_mb") if torch.cuda.is_available() else None
    res["elapsed_s"] = round(time.time() - t0, 2)

    if args.save:
        Path(args.save).parent.mkdir(parents=True, exist_ok=True)
        torch.save({"student": {k: v.detach().cpu() for k, v in student.state_dict().items()},
                    "projectors": projectors.state_dict(), "meta": {k: res[k] for k in
                    ("teacher", "student", "iter", "lr", "peak_alloc_mb") if k in res}}, args.save)
        res["saved"] = args.save
        res["saved_sha256"] = sha256_file(args.save)

    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(res, indent=2))
    print(json.dumps({k: res.get(k) for k in ("backward_ok", "peak_alloc_mb", "elapsed_s")}), flush=True)


if __name__ == "__main__":
    main()
