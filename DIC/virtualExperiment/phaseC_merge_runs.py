# -*- coding: utf-8 -*-
"""
Phase C - merge the runs of the first version and of version 2 into one data set with five textures (paper).

  S  = speckle   (version 2; identical to the first version)
  C1 = DSC_0012  (version 2: one window on each of five beams, blue LED)
  C2 = DSC_0083  (version 2: five separate windows of one cylinder photo, room light)
  C3 = beam_nat  (first version "DSC_0083": five overlapping windows of one beam photo, room light)
  C4 = beam_led  (first version "DSC_0012": five overlapping windows of one beam photo, blue LED)

For both generators (results_cam* = camera model, results* = spline generator) the block CSVs are merged, the texture
key is renamed in texture, run_id and pair_id, and the raw point fields (raw/block<k>/<pair_id>.npz) are linked
(hard link, copy if linking is not possible) under the new names. The reference images of the camera model are
copied to camera_images_all/b<k>/<texture>_r<rep>_ref.npy (for phaseC_texture_metrics.py).

Usage (plain Python, numpy not needed):  python phaseC_merge_runs.py [ROOT]      (default F:/DIC/phaseC_2026)
Then, for the analysis (see analysis/README.md):
  python analysis/py/phaseC_distribution.py ROOT/results_cam_all ROOT/analysis/output_cam_all/data
  set PHASEC_TEXTURES=speckle,DSC_0012,DSC_0083,beam_nat,beam_led
  python analysis/py/phaseC_texture_metrics.py ROOT IMG_DIR ROOT/analysis/output_cam_all/data ROOT/camera_images_all
  R: PHASEC_SUFFIX = "_all" (default) -> 99_run_all.R for PHASEC_RUN "cam" and "plugin", 09, 11
"""
import csv
import json
import os
import shutil
import sys

ROOT = sys.argv[1] if len(sys.argv) > 1 else r"F:/DIC/phaseC_2026"
OUT_SUFFIX = "_all"
# (version suffix of the source folders, {texture key in the source: texture key in the merged data})
SOURCES = [("_v2", {"speckle": "speckle", "DSC_0012": "DSC_0012", "DSC_0083": "DSC_0083"}),
           ("", {"DSC_0083": "beam_nat", "DSC_0012": "beam_led"})]


def rename(s, block, old, new):
    return s.replace("b%d_%s_r" % (block, old), "b%d_%s_r" % (block, new))


def link(src, dst):
    if os.path.exists(dst):
        return
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def merge_results(prefix):
    out = os.path.join(ROOT, prefix + OUT_SUFFIX)
    info = {"sources": []}
    for block in (1, 2):
        rows, header, n_raw, missing = [], None, 0, 0
        os.makedirs(os.path.join(out, "raw", "block%d" % block), exist_ok=True)
        for suffix, mapping in SOURCES:
            src = os.path.join(ROOT, prefix + suffix)
            with open(os.path.join(src, "block%d.csv" % block), newline="") as f:
                rd = csv.DictReader(f)
                header = header or rd.fieldnames
                pairs = set()
                for r in rd:
                    old = r["texture"]
                    if old not in mapping:
                        continue
                    new = mapping[old]
                    pairs.add((r["pair_id"], rename(r["pair_id"], block, old, new)))
                    r["texture"] = new
                    r["run_id"] = rename(r["run_id"], block, old, new)
                    r["pair_id"] = rename(r["pair_id"], block, old, new)
                    rows.append(r)
            for pid_old, pid_new in sorted(pairs):
                s = os.path.join(src, "raw", "block%d" % block, pid_old + ".npz")
                if os.path.exists(s):
                    link(s, os.path.join(out, "raw", "block%d" % block, pid_new + ".npz"))
                    n_raw += 1
                else:
                    missing += 1
            info["sources"].append({"block": block, "folder": prefix + suffix, "mapping": mapping})
        ids = [r["run_id"] for r in rows]
        assert len(ids) == len(set(ids)), "duplicate run ids"
        with open(os.path.join(out, "block%d.csv" % block), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=header, extrasaction="ignore")
            w.writeheader()
            for r in rows:
                w.writerow({k: r.get(k, "") for k in header})
        print("%s block %d: %d runs, %d raw files linked, %d raw files missing" % (prefix + OUT_SUFFIX, block, len(rows), n_raw, missing))
    with open(os.path.join(out, "merge_info.json"), "w") as f:
        json.dump(info, f, indent=1)


def merge_camera_images():
    out = os.path.join(ROOT, "camera_images" + OUT_SUFFIX)
    n = 0
    for suffix, mapping in SOURCES:
        src = os.path.join(ROOT, "camera_images" + suffix)
        for block in (1, 2):
            os.makedirs(os.path.join(out, "b%d" % block), exist_ok=True)
            for old, new in mapping.items():
                for rep in range(5):
                    s = os.path.join(src, "b%d" % block, "%s_r%d_ref.npy" % (old, rep))
                    if os.path.exists(s):
                        link(s, os.path.join(out, "b%d" % block, "%s_r%d_ref.npy" % (new, rep)))
                        n += 1
    print("camera_images%s: %d reference images" % (OUT_SUFFIX, n))


if __name__ == "__main__":
    merge_results("results_cam")
    merge_results("results")
    merge_camera_images()
