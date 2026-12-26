#!/usr/bin/env python3
"""WP5 structured-pruning smoke test for YOLO26 seg / depth using Torch-Pruning DepGraph.

Findings / constraints encoded here (see README.md):
  * Torch-Pruning 1.6.0/1.6.1 BasePruner.get_all_groups() stalls indefinitely when tracing
    PSABlock attention roots (attn.qkv.conv / attn.pe.conv) in YOLO26 C2PSA / C3k2(attn).
  * Its dependency groups also do not repair the qkv/pe input channels of PSABlock when
    pruning the upstream branch channels (e.g. C2PSA.cv1), so attention blocks must be
    excluded as root pruning candidates (kept structurally intact).
  * We therefore drive DepGraph groups manually: for every safe Conv2d root (outside the
    task head and outside C2PSA / C3k2-attn submodules) rank output channels by L2 weight
    magnitude, pick a multiple of round_to (default 16), build the DepGraph pruning group
    and prune it. Head OUTPUT channels are never pruned as roots, preserving Segment26 /
    Depth output contract; head input convs follow upstream pruning via DepGraph groups.

Outputs JSON with parameter counts, channel alignment, contract before/after and per-layer log.
"""
import argparse, json, math, os, sys, time, hashlib, traceback
from pathlib import Path
import torch

EXCLUDE_NAME_FRAGMENTS = ("model.10.", "model.22.m.")  # C2PSA and C3k2(attn) PSABlock internals


def contract(x, depth=0):
    if depth > 10:
        return "DEEP"
    if torch.is_tensor(x):
        return {"T": list(x.shape), "dtype": str(x.dtype)}
    if isinstance(x, dict):
        return {str(k): contract(v, depth + 1) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [contract(v, depth + 1) for v in x]
    return type(x).__name__


def flatten_tensors(x, out):
    if torch.is_tensor(x):
        out.append(x)
    elif isinstance(x, dict):
        for v in x.values():
            flatten_tensors(v, out)
    elif isinstance(x, (list, tuple)):
        for v in x:
            flatten_tensors(v, out)
    return out


def count_params(m):
    return {
        "total": sum(p.numel() for p in m.parameters()),
        "trainable": sum(p.numel() for p in m.parameters() if p.requires_grad),
    }


def channel_stats(m):
    chans = [int(mod.out_channels) for mod in m.modules() if isinstance(mod, torch.nn.Conv2d)]
    g = 0
    for c in chans:
        g = math.gcd(g, c)
    return {
        "n_conv2d": len(chans),
        "out_channel_gcd": g,
        "mult_of_16": sum(c % 16 == 0 for c in chans),
        "mult_of_8": sum(c % 8 == 0 for c in chans),
        "min_out": min(chans) if chans else None,
        "max_out": max(chans) if chans else None,
    }


def sha256_file(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--ratio", type=float, default=0.10)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--round-to", type=int, default=16)
    ap.add_argument("--min-channels", type=int, default=128)
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--out", required=True)
    ap.add_argument("--save", default="")
    ap.add_argument("--validate-each", action="store_true")
    ap.add_argument("--root-scope", default="safe", choices=["safe", "plain"],
                    help="safe: all Conv roots outside head/C2PSA/C3k2-attn; plain: only top-level Conv + SPPF convs")
    args = ap.parse_args()

    t0 = time.time()
    from ultralytics import YOLO
    import torch_pruning as tp

    res = {
        "model_path": args.model,
        "model_sha256": sha256_file(args.model),
        "torch": torch.__version__,
        "torch_pruning": getattr(tp, "__version__", "unknown"),
        "ultralytics": __import__("ultralytics").__version__,
        "ratio_target": args.ratio,
        "imgsz": args.imgsz,
        "round_to": args.round_to,
        "min_channels": args.min_channels,
        "device": args.device,
        "method": "DepGraph.manual_groups (exclude head roots + C2PSA/C3k2-attn roots)",
        "root_scope": args.root_scope,
        "excluded_name_fragments": list(EXCLUDE_NAME_FRAGMENTS),
    }

    yolo = YOLO(args.model)
    model = yolo.model.to(args.device).eval()
    head = model.model[-1]
    res["task"] = getattr(yolo, "task", None)
    res["head_class"] = type(head).__name__
    res["nc"] = int(getattr(head, "nc", 0))
    res["nm"] = int(getattr(head, "nm", 0)) if hasattr(head, "nm") else None
    res["npr"] = int(getattr(head, "npr", 0)) if hasattr(head, "npr") else None
    res["params_before"] = count_params(model)
    res["channel_stats_before"] = channel_stats(model)

    example = torch.randn(1, 3, args.imgsz, args.imgsz, device=args.device)
    model.eval()
    with torch.no_grad():
        out_before = model(example)
    res["contract_before"] = contract(out_before)
    res["outputs_finite_before"] = all(bool(torch.isfinite(t).all()) for t in flatten_tensors(out_before, []))

    # DepGraph tracing needs autograd; Ultralytics loads weights with requires_grad=False.
    for p in model.parameters():
        p.requires_grad_(True)

    forward_fn = lambda m, x: flatten_tensors(m(x), [])
    dg = tp.DependencyGraph().build_dependency(model, example, forward_fn=forward_fn, verbose=False)
    res["depgraph_nodes"] = len(dg.module2node)

    head_mods = set(m for m in head.modules() if isinstance(m, (torch.nn.Conv2d, torch.nn.Linear)))
    all_conv_names = {}
    base_pruner = dg.get_pruner_of_module
    candidates = []
    for mod in list(dg.module2node.keys()):
        if not isinstance(mod, torch.nn.Conv2d):
            continue
        name = dg._module2name.get(mod, "")
        all_conv_names[mod] = name
        if mod in head_mods:
            continue
        if any(frag in name for frag in EXCLUDE_NAME_FRAGMENTS):
            continue
        if args.root_scope == "plain":
            top = name.split(".")
            if not ((len(top) == 3 and top[2] == "conv") or (len(top) == 4 and top[1] == "9" and top[2] in ("cv1", "cv2"))):
                continue
        pr = base_pruner(mod)
        ch = pr.get_out_channels(mod) if pr else None
        if ch is None or ch < args.min_channels:
            continue
        candidates.append((name, mod, ch))

    # deterministic order: deeper/earlier neck? process sorted by name for reproducibility
    candidates.sort(key=lambda x: x[0])
    res["candidates"] = [{"name": n, "out_channels": c} for n, _, c in candidates]

    cur_channels = {mod: pr.get_out_channels(mod) if (pr := base_pruner(mod)) else None
                    for _, mod, _ in candidates}
    log = []
    touched = set()
    pruned_total_ch = 0

    for name, mod, ch0 in candidates:
        rec = {"name": name, "out_channels_before": ch0}
        try:
            ch == None
            pr = base_pruner(mod)
            ch = pr.get_out_channels(mod)
            if ch is None or ch != ch0:
                rec["skipped"] = f"channel count changed by earlier group ({ch0}->{ch})"
                log.append(rec)
                continue
            if mod in touched:
                rec["skipped"] = "already pruned via earlier residual group"
                log.append(rec)
                continue
            if ch < args.round_to * 2:
                rec["skipped"] = "channels below 2*round_to"
                log.append(rec)
                continue
            keep = int(round(ch * (1.0 - args.ratio) / args.round_to)) * args.round_to
            keep = max(args.round_to, min(ch - args.round_to, keep))
            n_prune = ch - keep
            if n_prune <= 0:
                rec["skipped"] = "computed keep == channels"
                log.append(rec)
                continue
            with torch.no_grad():
                w = mod.weight.detach().float()
                imp = w.pow(2).sum(dim=tuple(range(1, w.ndim)))
                idxs = torch.topk(imp, k=n_prune, largest=False).indices.cpu().tolist()
            group = dg.get_pruning_group(mod, pr.prune_out_channels, idxs)
            # record which modules this group prunes out-channels on (for de-dup)
            out_targets = [dg._module2name.get(dep.target.module, type(dep.target.module).__name__)
                           for dep, _ in group if dg.is_out_channel_pruning_fn(dep.handler)]
            in_targets = [dg._module2name.get(dep.target.module, type(dep.target.module).__name__)
                          for dep, _ in group if dg.is_in_channel_pruning_fn(dep.handler)]
            if args.validate_each:
                pass
            group.prune()
            for dep, _ in group:
                if dg.is_out_channel_pruning_fn(dep.handler):
                    touched.add(dep.target.module)
            rec.update({"pruned_channels": n_prune, "kept_channels": keep,
                        "group_size": len(group), "out_targets": out_targets[:12],
                        "n_in_targets": len(in_targets)})
            pruned_total_ch += n_prune
        except Exception as e:
            rec["error"] = f"{type(e).__name__}: {e}"
        log.append(rec)

    res["layer_log"] = log
    res["total_out_channels_pruned"] = pruned_total_ch

    model.eval()
    with torch.no_grad():
        try:
            out_after = model(example)
            res["forward_after_ok"] = True
            res["contract_after"] = contract(out_after)
            flat = flatten_tensors(out_after, [])
            res["outputs_finite_after"] = all(bool(torch.isfinite(t).all()) for t in flat)
            res["n_output_tensors"] = len(flat)
        except Exception as e:
            res["forward_after_ok"] = False
            res["forward_error"] = f"{type(e).__name__}: {e}"
            res["forward_traceback"] = traceback.format_exc()[-3000:]
            res["contract_after"] = None
            res["outputs_finite_after"] = False
    res["contract_equal"] = res.get("contract_before") == res.get("contract_after")
    res["params_after"] = count_params(model)
    res["param_reduction_pct"] = round(100.0 * (1.0 - res["params_after"]["total"] /
                                                max(1, res["params_before"]["total"])), 3)
    res["channel_stats_after"] = channel_stats(model)
    res["head_params_after"] = sum(p.numel() for p in head.parameters())

    if args.save and res.get("forward_after_ok"):
        Path(args.save).parent.mkdir(parents=True, exist_ok=True)
        torch.save({"model": model.cpu(), "meta": {k: res[k] for k in
                    ("task", "head_class", "ratio_target", "params_before", "params_after")}},
                   args.save)
        res["saved"] = args.save
        res["saved_sha256"] = sha256_file(args.save)

    res["elapsed_s"] = round(time.time() - t0, 2)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(res, indent=2))
    summary = {k: res.get(k) for k in ("task", "head_class", "ratio_target", "depgraph_nodes",
                                       "params_before", "params_after", "param_reduction_pct",
                                       "total_out_channels_pruned", "forward_after_ok",
                                       "contract_equal", "outputs_finite_after", "elapsed_s")}
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == "__main__":
    main()
