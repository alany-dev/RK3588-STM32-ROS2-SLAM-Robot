"""Quantization-config driven RKNN build for the YOLO26 depth models (RK3588).

Builds one RKNN model per JSON config so that FP16 / plain INT8 / auto_hybrid / manual
hybrid-precision (hybrid_quantization_step1 -> keep the per-tensor ranges, override dtypes
-> step2) runs through a single code path and stays comparable.

Config fields (all optional except `name`):
  source           onnx | pt | rknn   (default onnx)
  source_path      path to the source model
  imgsz            input size, default 768
  mode             fp16 | int8        (default int8)
  calib            calibration image list; int8 only
  mean_values      default [[0,0,0]]
  std_values       default [[255,255,255]]
  quantized_algorithm   normal | kl_divergence | mmse   (default normal)
  quantized_method      channel | layer        (default channel)
  quantized_dtype       w8a8 | w8a16 | w16a16i | w16a16i_dfp | w4a16  (default w8a8)
  auto_hybrid           true -> build(auto_hybrid=True) with cos threshold below
  auto_hybrid_cos_thresh   default 0.98
  hybrid_cfg        path to a hybrid_quantization_step1 cfg; non-empty means manual hybrid.
                    Put it next to the `.model` / `.data` that step1 wrote into the same
                    directory (hybrid-init copies all three there). step2 rewrites the cfg
                    in place, so give each build its own copy.
  quantize_override  {tensor name or "re:<regex>": "int8"|"int16"|"float16"} written into
                    `custom_quantize_layers` before step2. 2.3.2 loads the cfg with ruamel
                    in strict duplicate-key mode, so the override block has to go last.
  optimization_level   default 3
  single_core_mode     bool, default false
  sparse_infer         bool, default false
  model_pruning        bool, default false

Examples:
  # baseline FP16 / auto_hybrid INT8 reproduction (ticket 01)
  python3 rknn_quant_config.py build --config cfg_fp16.json
  python3 rknn_quant_config.py build --config cfg_int8_autohybrid_0999.json
  # manual hybrid: dump the default cfg first, then rewrite and rebuild from it
  python3 rknn_quant_config.py hybrid-init --config cfg_int8_mmse.json --cfg-out /tmp/h.json
  python3 rknn_quant_config.py build --config cfg_hybrid_top8.json
"""
import argparse
import json
import re
import shutil
import sys
import time
from importlib import metadata
from pathlib import Path

REQUIRED_TOOLKIT = ("2.3.2", "2.5")


def pkg_version(name):
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return None


def check_toolkit():
    from packaging.version import Version

    version = pkg_version("rknn-toolkit2")
    if version is None or not (Version(REQUIRED_TOOLKIT[0]) <= Version(version) < Version(REQUIRED_TOOLKIT[1])):
        raise SystemExit(f"rknn-toolkit2 {REQUIRED_TOOLKIT[0]}..<{REQUIRED_TOOLKIT[1]} required, found {version}")
    return version


def export_onnx_from_pt(weights, imgsz):
    """Ultralytics export, only used when a config points at a .pt."""
    from ultralytics import YOLO

    model = YOLO(str(weights))
    return Path(model.export(format="onnx", imgsz=imgsz, opset=19, simplify=True))


def load_config(path):
    cfg = json.loads(Path(path).read_text(encoding="utf-8"))
    if "name" not in cfg:
        raise SystemExit("config needs a `name`")
    cfg.setdefault("source", "onnx")
    cfg.setdefault("imgsz", 768)
    cfg.setdefault("mode", "int8")
    cfg.setdefault("mean_values", [[0, 0, 0]])
    cfg.setdefault("std_values", [[255, 255, 255]])
    cfg.setdefault("quantized_algorithm", "normal")
    cfg.setdefault("quantized_method", "channel")
    cfg.setdefault("quantized_dtype", "w8a8")
    cfg.setdefault("auto_hybrid", False)
    cfg.setdefault("auto_hybrid_cos_thresh", 0.98)
    cfg.setdefault("optimization_level", 3)
    cfg.setdefault("single_core_mode", False)
    cfg.setdefault("sparse_infer", False)
    cfg.setdefault("model_pruning", False)
    cfg.setdefault("quantize_override", {})
    cfg.setdefault("hybrid_cfg", "")
    return cfg


def new_toolkit(cfg):
    from rknn.api import RKNN

    rk = RKNN(verbose=False)
    kwargs = dict(
        mean_values=cfg["mean_values"],
        std_values=cfg["std_values"],
        target_platform="rk3588",
        optimization_level=cfg["optimization_level"],
        single_core_mode=cfg["single_core_mode"],
    )
    if cfg["mode"] == "int8":
        kwargs.update(
            quantized_dtype=cfg["quantized_dtype"],
            quantized_algorithm=cfg["quantized_algorithm"],
            quantized_method=cfg["quantized_method"],
        )
        if cfg["auto_hybrid"]:
            kwargs["auto_hybrid_cos_thresh"] = cfg["auto_hybrid_cos_thresh"]
    if cfg["sparse_infer"]:
        kwargs["sparse_infer"] = True
    if cfg["model_pruning"]:
        kwargs["model_pruning"] = True
    ret = rk.config(**kwargs)
    if ret != 0:
        raise SystemExit(f"rknn.config failed: {ret} ({kwargs})")
    return rk


def load_source(rk, cfg):
    source = cfg["source"]
    path = Path(cfg["source_path"]).expanduser().resolve()
    if not path.is_file():
        raise SystemExit(f"missing source model: {path}")
    if source == "pt":
        path = export_onnx_from_pt(path, cfg["imgsz"])
        source = "onnx"
    if source == "rknn":
        ret = rk.load_rknn(str(path))
    elif source == "onnx":
        ret = rk.load_onnx(model=str(path))
    else:
        raise SystemExit(f"unknown source: {source}")
    if ret != 0:
        raise SystemExit(f"rknn.load_{source} failed: {ret} ({path})")
    return path


MANUAL_HYBRID_NOTE = (
    "manual hybrid step2 loads step1's `.model` itself; do NOT load_onnx first. "
    "With an ONNX loaded, step2 runs quant_optimizer over the wrong graph and dies with "
    "KeyError: '<tensor>' (or _pickle.UnpicklingError)."
)

CUSTOM_QUANT_HEADER = "custom_quantize_layers:\n"
EMPTY_CUSTOM_QUANT_HEADER = "custom_quantize_layers: {}"


def apply_override(cfg_path, override):
    """Force selected tensors to a dtype via top-level `custom_quantize_layers`.

    step1's cfg carries the full per-tensor `quantize_parameters` table (ranges, dtype,
    scale...). step2 wants that table unchanged plus a `custom_quantize_layers` mapping of
    tensor -> dtype; the default file ships it empty as `custom_quantize_layers: {}` on
    line 1. Only that empty block is replaced: dropping the table fails with
    `TypeError: 'NoneType' object is not iterable` in apply_hybrid_cfg, and appending a
    second `custom_quantize_layers` key raises ruamel's DuplicateKeyError.

    `override` maps a tensor name (exact) or a regex `re:<pattern>` to the wanted dtype.
    Returns (num_tensors_matched, matched_names). An unmatched pattern is an error so a
    silent no-op cannot masquerade as a hybrid build.
    """
    text = Path(cfg_path).read_text(encoding="utf-8")
    names = re.findall(r"^    (/[^\s:]+):", text, re.M)
    chosen, unmatched = {}, []
    for key, dtype in override.items():
        if dtype not in ("int8", "int16", "float16"):
            raise SystemExit(f"override dtype must be int8/int16/float16, got {dtype!r}")
        hits = [n for n in names if (re.search(key[3:], n) if key.startswith("re:") else n == key)]
        if not hits:
            unmatched.append(key)
        for n in hits:
            chosen[n] = dtype
    if unmatched:
        raise SystemExit(f"quantize_override matched no tensor: {unmatched}")
    if EMPTY_CUSTOM_QUANT_HEADER not in text:
        raise SystemExit(
            f"{cfg_path}: expected the step1 header `{EMPTY_CUSTOM_QUANT_HEADER}`; "
            "re-run hybrid-init to get an untouched cfg"
        )
    body = CUSTOM_QUANT_HEADER + "".join(
        f"    {n}: {d}\n" for n, d in sorted(chosen.items())
    )
    Path(cfg_path).write_text(text.replace(EMPTY_CUSTOM_QUANT_HEADER, body, 1), encoding="utf-8")
    return len(chosen), sorted(chosen)


def build(cfg_path):
    toolkit = check_toolkit()
    cfg = load_config(cfg_path)
    out_dir = Path(cfg.get("out_dir", "/tmp/rknn-quant")).expanduser()
    out_dir.mkdir(parents=True, exist_ok=True)
    started = time.time()
    rk = new_toolkit(cfg)
    source_used = "" if cfg["hybrid_cfg"] else load_source(rk, cfg)

    info = {
        "name": cfg["name"],
        "config": str(Path(cfg_path).resolve()),
        "source": str(source_used),
        "imgsz": cfg["imgsz"],
        "mode": cfg["mode"],
        "quantized_algorithm": cfg["quantized_algorithm"],
        "quantized_method": cfg["quantized_method"],
        "quantized_dtype": cfg["quantized_dtype"],
        "auto_hybrid": cfg["auto_hybrid"],
        "auto_hybrid_cos_thresh": cfg["auto_hybrid_cos_thresh"],
        "hybrid_cfg": cfg["hybrid_cfg"],
        "environment": {"rknn_toolkit2": toolkit, "ultralytics": pkg_version("ultralytics"),
                        "torch": pkg_version("torch")},
    }

    if cfg["mode"] == "fp16":
        ret = rk.build(do_quantization=False)
        info["quantization"] = "fp16"
    elif cfg["hybrid_cfg"]:
        cfg_file = Path(cfg["hybrid_cfg"]).expanduser().resolve()
        if not cfg_file.is_file():
            raise SystemExit(f"missing hybrid cfg: {cfg_file}")
        info["hybrid_cfg_sha_before"] = _file_signature(cfg_file)
        if cfg["quantize_override"]:
            n, names = apply_override(cfg_file, cfg["quantize_override"])
            info["override_matched"] = n
            info["override_names"] = names
        info["hybrid_cfg_sha_after"] = _file_signature(cfg_file)
        model_path, data_path = hybrid_artifacts(cfg_file)
        info.update(hybrid_model=model_path, hybrid_data=data_path)
        info["note"] = MANUAL_HYBRID_NOTE
        ret = rk.hybrid_quantization_step2(model_input=model_path,
                                           data_input=data_path,
                                           model_quantization_cfg=str(cfg_file))
        info["quantization"] = "hybrid_manual"
    else:
        dataset = cfg.get("calib", "")
        if not dataset:
            raise SystemExit("int8 build needs `calib`")
        content = Path(dataset).read_text(encoding="utf-8")
        info["calib_images"] = sum(1 for line in content.splitlines() if line.strip())
        info["calib_list"] = str(Path(dataset).resolve())
        info["calib_signature"] = content.strip().splitlines()[0] if content.strip() else ""
        ret = rk.build(do_quantization=True, dataset=str(dataset),
                       auto_hybrid=cfg["auto_hybrid"], rknn_batch_size=1)
        info["quantization"] = "auto_hybrid" if cfg["auto_hybrid"] else "ptq"
    if ret != 0:
        raise SystemExit(f"rknn build failed: {ret}")

    target = out_dir / f"{cfg['name']}.rknn"
    ret = rk.export_rknn(str(target))
    if ret != 0:
        raise SystemExit(f"rknn.export_rknn failed: {ret}")
    info.update(rknn=str(target), rknn_bytes=target.stat().st_size,
                build_seconds=round(time.time() - started, 1))
    manifest = out_dir / f"{cfg['name']}.json"
    manifest.write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(info, ensure_ascii=False, indent=2))
    return info


def hybrid_artifacts(cfg_file):
    """step2 needs the `.model` / `.data` pair that step1 wrote next to its cfg.

    They are matched on the model stem: step1 names both after the source model
    (`yolo26m-depth.model`), so the sibling `<cfg stem>.model` is only a fallback.
    """
    folder = Path(cfg_file).parent
    stem = Path(cfg_file).name.replace(".quantization.cfg", "")
    models = sorted(folder.glob("*.model"))
    datas = sorted(folder.glob("*.data"))
    if not models:
        raise SystemExit(f"no step1 `.model` next to {cfg_file}; rerun hybrid-init in that directory")
    models = [m for m in models if m.stem == stem] or models
    datas = [d for d in datas if d.stem == models[0].stem] or datas
    return str(models[0]), str(datas[0])


def hybrid_init(cfg_path, cfg_out):
    """Run hybrid_quantization_step1 and keep the generated cfg at `cfg_out`."""
    toolkit = check_toolkit()
    cfg = load_config(cfg_path)
    dataset = cfg.get("calib", "")
    if not dataset:
        raise SystemExit("hybrid-init needs `calib`")
    rk = new_toolkit(cfg)
    source_used = load_source(rk, cfg)
    work = Path(cfg.get("out_dir", "/tmp/rknn-quant")).expanduser()
    work.mkdir(parents=True, exist_ok=True)
    ret = rk.hybrid_quantization_step1(dataset=str(dataset), rknn_batch_size=1)
    if ret != 0:
        raise SystemExit(f"hybrid_quantization_step1 failed: {ret}")
    produced = sorted(work.rglob("*.quantization.cfg")) + sorted(Path.cwd().glob("*.quantization.cfg"))
    if not produced:
        raise SystemExit("step1 produced no *.quantization.cfg")
    target = Path(cfg_out).expanduser().resolve()
    target.parent.mkdir(parents=True, exist_ok=True)
    for suffix in (".model", ".data"):
        side = produced[0].parent / (produced[0].name.replace(".quantization.cfg", "") + suffix)
        if side.is_file():
            shutil.copy2(side, target.parent / (target.name.replace(".quantization.cfg", "") + suffix))
    shutil.copy2(produced[0], target)
    print(json.dumps({"toolkit": toolkit, "source": str(source_used), "cfg": str(target),
                      "quantization_cfg": target.read_text(encoding="utf-8")[:400]},
                     ensure_ascii=False, indent=2))


def dump_cfg(cfg_file, out):
    """Print the parsed layer/quantize list of a hybrid cfg."""
    text = Path(cfg_file).expanduser().read_text(encoding="utf-8")
    layers = []
    current = {}
    for line in text.splitlines():
        m = re.match(r"^(\s*)-?\s*(\w+):\s*(.*)$", line)
        if not m:
            continue
        key, value = m.group(2), m.group(3).strip()
        if key == "name" and current:
            layers.append(current)
            current = {}
        current[key] = value
    if current:
        layers.append(current)
    rows = [{"name": l.get("name"), "quantize": l.get("quantize"), "dtype": l.get("dtype"),
             "type": l.get("type")} for l in layers if l.get("name")]
    payload = json.dumps(rows, ensure_ascii=False, indent=2)
    if out:
        Path(out).expanduser().write_text(payload + "\n", encoding="utf-8")
    print(json.dumps({"layers": len(rows), "out": out,
                      "quantized": sum(1 for r in rows if str(r.get("quantize")) == "1")},
                     ensure_ascii=False))


def _file_signature(path):
    from hashlib import sha256

    return sha256(Path(path).read_bytes()).hexdigest()[:16]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p_build = sub.add_parser("build")
    p_build.add_argument("--config", required=True)
    p_init = sub.add_parser("hybrid-init")
    p_init.add_argument("--config", required=True)
    p_init.add_argument("--cfg-out", required=True)
    p_info = sub.add_parser("cfgdump")
    p_info.add_argument("--cfg", required=True)
    p_info.add_argument("--out", default="")
    args = ap.parse_args()
    if args.cmd == "build":
        build(args.config)
    elif args.cmd == "hybrid-init":
        hybrid_init(args.config, args.cfg_out)
    else:
        dump_cfg(args.cfg, args.out)


if __name__ == "__main__":
    sys.exit(main())
