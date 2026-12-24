#!/usr/bin/env python3
"""Build a tiny YOLO-segmentation dataset from COCO val subset (smoke test only)."""
import argparse, json, random
from pathlib import Path

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--coco-json", required=True)
    ap.add_argument("--images-dir", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--n", type=int, default=16)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--split", default="train")
    args = ap.parse_args()

    data = json.load(open(args.coco_json))
    out = Path(args.out_dir)
    img_out = out / "images" / args.split
    lbl_out = out / "labels" / args.split
    img_out.mkdir(parents=True, exist_ok=True)
    lbl_out.mkdir(parents=True, exist_ok=True)

    cats = sorted(data["categories"], key=lambda c: c["id"])
    cat2cls = {c["id"]: i for i, c in enumerate(cats)}
    imgs = sorted(data["images"], key=lambda x: x["id"])
    rng = random.Random(args.seed)
    # prefer images that have at least one non-crowd annotation
    anns_by_img = {}
    for a in data["annotations"]:
        anns_by_img.setdefault(a["image_id"], []).append(a)
    cand = [im for im in imgs if anns_by_img.get(im["id"])]
    rng.shuffle(cand)
    picked = cand[: args.n]
    ids = {im["id"] for im in picked}
    n_ann = 0
    for im in picked:
        src = Path(args.images_dir) / im["file_name"]
        dst = img_out / im["file_name"]
        if not dst.exists():
            dst.symlink_to(src.resolve()) if False else dst.write_bytes(src.read_bytes())
        W, H = im["width"], im["height"]
        lines = []
        for a in anns_by_img.get(im["id"], []):
            if a.get("iscrowd", 0) or not a.get("segmentation"):
                continue
            seg = a["segmentation"]
            if isinstance(seg, dict):
                continue  # skip RLE
            cls = cat2cls[a["category_id"]]
            for poly in seg:
                if len(poly) < 6:
                    continue
                pts = []
                for i in range(0, len(poly) - 1, 2):
                    x = min(max(poly[i] / W, 0.0), 1.0)
                    y = min(max(poly[i + 1] / H, 0.0), 1.0)
                    pts.append(f"{x:.6f} {y:.6f}")
                lines.append(f"{cls} " + " ".join(pts))
                n_ann += 1
        (lbl_out / (Path(im["file_name"]).stem + ".txt")).write_text("\n".join(lines) + ("\n" if lines else ""))
    yaml = out / "dataset.yaml"
    yaml.write_text(
        f"path: {out}\n"
        f"train: images/train\n"
        f"val: images/train\n"
        f"names:\n" + "".join(f"  {i}: {c['name']}\n" for i, c in enumerate(cats))
    )
    print(json.dumps({"out": str(out), "images": len(picked), "polygons": n_ann, "yaml": str(yaml)}))

if __name__ == "__main__":
    main()
