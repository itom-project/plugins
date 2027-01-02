# -*- coding: utf-8 -*-
"""
Phase C - virtual DIC experiment (run inside itom with the 2026 DIC plugin).

Two blocks, each a full factorial design with 5 replicates (independent texture realisations and noise):

  Block 1 - rigid sub-pixel shift (interpolation bias):
      texture (speckle, DSC_0012, DSC_0083) x replicate (5) x noise sigma (0, 2) x shift s (0 .. 0.5 px in x)
      | approach (SS quadratic, FF Q4) x interpolation (bilinear, B3, B5, B7) x cell size (17, 33)
      optimizer LM, criterion ZNSSD                                                 -> 180 image pairs, 2,880 runs
  Block 2 - deformation:
      texture (3) x replicate (5) x load case (UT, PB, DC) x load level (max |grad u| 0.005, 0.02) x noise (0, 2)
      | approach (SS affine, SS quadratic, FF Q4) x interpolation (bilinear, B3, B5) x optimizer (LM, GN)
        x criterion (ZNSSD, SSD) x cell size (17, 33, 65)                           -> 180 image pairs, 19,440 runs

Factors left of "|" define an image pair (whole plot); all DIC configurations right of "|" are applied to the same
pair (split plot) - the analysis must include the image pair as a random effect.

Evaluation: SS subsets and FF cells tile the same centred ROI (about 330 x 330 px) with subset size = cell size;
errors are evaluated at the cell centres for both approaches. SS: subset centre (integer pixel). FF: centre of the Q4
element = mean of its four nodes, both for the displacement and for the position. The FF nodes lie on the first pixel of
each cell, so the element centre is half a pixel away from the SS subset centre (fixed 5 Dec 2026: the first version
compared the FF centre values with the reference at the SS centres -> bias = 0.5 px x displacement gradient; repaired
for the existing results with phaseC_fix_ff_centres.py). FF node errors are reported in addition. Reference = exact Lagrangian displacement from DICGenImages
(displacementOnly). Responses are aggregated per run (one row per run in results/block<k>.csv); measured
displacements are kept in results/raw/block<k>/<pair>.npz for later analyses (error maps, strains).

The driver is resumable: runs already in the CSV are skipped. Set PILOT = True for a timing run on a small subset
(the pilot runs belong to the full design and are reused).

Usage in itom: open this file in the itom script editor, set BLOCK / PILOT below and run it.

Versions (VERSION below): "" = first version (DSC_0012 and DSC_0083 = windows of one beam photo each, later C4 and
C3 of the paper), "_v2" = independent concrete regions (phaseC_textures_v2.py; DSC_0012 = C1, five beams under blue
LED, DSC_0083 = C2, cylinder under room light), "_v2_lp" = aliasing test (block 1, camera generator). The paper uses
all runs of "" and "_v2" merged by phaseC_merge_runs.py (five textures S, C1-C4).
"""
import os
import csv
import time
import json
import zlib
import warnings
import datetime
import subprocess
import numpy as np

try:
    from itom import dataObject, filter, loadIDC
except ImportError:     # allows importing the design functions outside itom
    dataObject = filter = loadIDC = None

# ------------------------------------------------------------------------------------------------ settings
BLOCK = 2                   # 1: rigid sub-pixel shift, 2: deformation
PILOT = False                # True: replicate 0, speckle texture, noise 2 only -> timing estimate
ROOT = r"F:\DIC\phaseC_2026"
IMG_DIR = r"F:\DIC\Statistics\Images_Beam"
PLUGIN_REPO = r"C:\itom\itomProject\plugins"
# Image formation:
#   "camera": physical camera model aligned with the DIC Challenge 2.0 (continuous scene, area integration over the
#             pixel, 8-bit quantisation, heteroscedastic noise); noise-free images are pre-computed by
#             phaseC_camera_images.py into CAM_DIR; results go to results_cam/
#   "plugin": DICGenImages of the 2026 plugin (septic B-spline scene, float images, additive Gaussian noise) - the
#             first Phase C run; results in results/
GENERATOR = "camera"
VERSION = "_v2"             # "_v2": independent concrete regions (phaseC_textures_v2.py); "" = first version;
                            # "_v2_lp": aliasing test - same regions, scene low-passed at the pixel Nyquist frequency
                            #           (run block 1 with the camera generator only)
CAM_DIR = os.path.join(ROOT, "camera_images" + VERSION)
CAM_NOISE_A, CAM_NOISE_B = 1.0, 0.029   # camera noise: variance (noise/2)^2 * (A + B * I) -> sigma 2.08 at grey 115
                                        # for noise = 2 (as measured in the Challenge star images); 0 = quantisation only

N = 512                     # image size (px)
ROI = 330                   # nominal ROI width (px), centred
REPLICATES = 5
NOISE = [0.0, 2.0]          # Gaussian noise sigma in grey values, independent in reference and deformed image
TEXTURES = ["speckle", "DSC_0012", "DSC_0083"]   # in version 2 the keys stand for C1 (beams, blue LED) and C2
                                                  # (cylinder, room light), see phaseC_textures_v2.py
REAL_GAIN = 0.05            # common gain for the 14-bit beam photos (keeps their natural contrast difference)
REAL_MAX_OFFSET = 400       # random 512 px crop of the 1024 px photo, offsets 0..400 (DSC_0012 has an edge at the
                            # bottom right corner)
MAXITER, THRESHOLD = 100, 1e-4
E_MOD = 0.15                # generator default E (kN/mm^2)
TR = 200.0                  # generator default tr (mm) -> scale N / TR px/mm

INTERP = {"BL": 0, "B3": 1, "B5": 2, "B7": 3}
LOADS = {"UT": 1, "PB": 2, "DC": 4}

DESIGN = {
    1: dict(pair=dict(texture=TEXTURES, rep=list(range(REPLICATES)), noise=NOISE,
                      shift=[0.0, 0.1, 0.2, 0.3, 0.4, 0.5]),
            config=dict(approach=["SS2", "FF"], interp=["BL", "B3", "B5", "B7"], optimizer=["LM"],
                        criterion=["ZNSSD"], size=[17, 33])),
    2: dict(pair=dict(texture=TEXTURES, rep=list(range(REPLICATES)), load=["UT", "PB", "DC"],
                      level=[0.005, 0.02], noise=NOISE),
            config=dict(approach=["SS1", "SS2", "FF"], interp=["BL", "B3", "B5"], optimizer=["LM", "GN"],
                        criterion=["ZNSSD", "SSD"], size=[17, 33, 65])),
}

RESULT_FIELDS = ["run_id", "pair_id", "block", "texture", "rep", "noise", "shift", "load", "level",
                 "approach", "interp", "optimizer", "criterion", "size", "n_pts",
                 "bias_x", "bias_y", "sd_x", "sd_y", "rmse", "med_abs", "p95_abs", "max_abs",
                 "frac_gt_0p1", "frac_gt_0p5", "frac_nan", "conv_frac", "iter_mean", "time_s",
                 "node_med_abs", "node_p95_abs", "gen_warnings", "error"]


# ------------------------------------------------------------------------------------------------ design
def _product(d):
    keys = list(d.keys())
    out = [{}]
    for k in keys:
        out = [dict(o, **{k: v}) for o in out for v in d[k]]
    return out


def pair_id(block, p):
    if block == 1:
        return "b1_%s_r%d_n%g_s%.2f" % (p["texture"], p["rep"], p["noise"], p["shift"])
    return "b2_%s_r%d_%s_l%g_n%g" % (p["texture"], p["rep"], p["load"], p["level"], p["noise"])


def run_id(pid, c):
    return "%s__%s_%s_%s_%s_t%d" % (pid, c["approach"], c["interp"], c["optimizer"], c["criterion"], c["size"])


def design(block, pilot=False):
    """List of (pair dict, [config dicts]) of a block."""
    pairs = _product(DESIGN[block]["pair"])
    if pilot:
        pairs = [p for p in pairs if p["rep"] == 0 and p["texture"] == "speckle" and p["noise"] == NOISE[-1]]
    configs = _product(DESIGN[block]["config"])
    return [(p, configs) for p in pairs]


def seed(text):
    return zlib.crc32(text.encode()) & 0x7fffffff or 1


# ------------------------------------------------------------------------------------------------ images
def speckle(rng, n=N, sigma=1.0, density=0.06):
    """Synthetic speckle: random dots filtered with a Gaussian (std sigma px), grey values 20..220."""
    f = (rng.random((n, n)) < density).astype(float)
    k = np.fft.fftfreq(n)
    KX, KY = np.meshgrid(k, k)
    im = np.real(np.fft.ifft2(np.fft.fft2(f) * np.exp(-2 * (np.pi * sigma) ** 2 * (KX ** 2 + KY ** 2))))
    return (20 + 200 * (im - im.min()) / (im.max() - im.min())).astype(np.float32)


_photos = {}


def photo(name):
    if name not in _photos:
        d = loadIDC(os.path.join(IMG_DIR, name + "_rec.idc"))
        _photos[name] = np.array(list(d.values())[0], dtype=np.float64)
    return _photos[name]


def reference_image(block, texture, rep):
    """Noise-free reference image; the texture realisation depends on (block, texture, replicate) only, so all load
    cases / shifts of one replicate share the same texture (replicate = block in the statistical sense)."""
    rng = np.random.default_rng(seed("tex_%d_%s_%d" % (block, texture, rep)))
    if texture == "speckle":
        return speckle(rng)
    if VERSION:
        import sys
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import phaseC_textures_v2 as tv2
        return tv2.ref_image(texture, rep, lowpass=VERSION.endswith("_lp"))
    ox, oy = rng.integers(0, REAL_MAX_OFFSET + 1, size=2)
    return (REAL_GAIN * photo(texture)[oy:oy + N, ox:ox + N]).astype(np.float32)


# ------------------------------------------------------------------------------------------------ geometry
def grid(size):
    """Cell / subset centres tiling the centred ROI (integer pixel positions, odd size)."""
    n = int(round(ROI / size))
    start = N // 2 - (n * size) // 2
    c = start + np.arange(n) * size + size // 2
    CX, CY = np.meshgrid(c, c)
    return n, np.c_[CX.ravel(), CY.ravel()].astype(np.float64)


def gen_kwargs(load, level, cache={}):
    """Generator keywords so that the max. absolute displacement gradient in the ROI equals 'level'.
    All load cases are linear in the load parameter: calibrated numerically with a unit load."""
    key = (load, level)
    if key in cache:
        return cache[key]
    pname = {"UT": "T", "PB": "M", "DC": "Pc"}[load]
    unit = {pname: 1.0}
    h = ROI / 2.0
    g = np.arange(N / 2 - h, N / 2 + h + 1e-9, 2.0)
    GX, GY = np.meshgrid(g, g)
    pts = np.c_[GX.ravel(), GY.ravel()]
    u = truth(pts, LOADS[load], [0.0], unit).reshape(len(g), len(g), 2)
    grads = [np.gradient(u[:, :, k], 2.0, axis=a) for k in range(2) for a in range(2)]
    gmax = max(np.abs(gr).max() for gr in grads)
    cache[key] = {pname: float(level / gmax)}
    return cache[key]


def truth(pts, typ, coeffs, kw):
    out = dataObject()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        filter("DICGenImages", dataObject(np.ascontiguousarray(pts, dtype=np.float64)), out, typ,
               dataObject(np.array(coeffs, dtype=np.float32)), displacementOnly=1, refSizeX=N, refSizeY=N, **kw)
    return np.array(out, dtype=np.float64)


# ------------------------------------------------------------------------------------------------ one image pair
def camera_sensor(img, noise, sd):
    """Heteroscedastic Gaussian noise and 8-bit quantisation (camera-model run)."""
    out = img.astype(np.float64)
    if noise > 0:
        var = (noise / 2.0) ** 2 * (CAM_NOISE_A + CAM_NOISE_B * np.clip(out, 0, None))
        out = out + np.random.default_rng(sd).normal(size=out.shape) * np.sqrt(var)
    return np.clip(np.round(out), 0, 255)


def field_tag(block, p):
    return "s%.2f" % p["shift"] if block == 1 else "%s_l%g" % (p["load"], p["level"])


def make_pair_camera(block, p):
    pid = pair_id(block, p)
    base = os.path.join(CAM_DIR, "b%d" % block, "%s_r%d" % (p["texture"], p["rep"]))
    ref_clean = np.load(base + "_ref.npy")
    def_clean = np.load(base + "_" + field_tag(block, p) + ".npy")
    if block == 1:
        typ, coeffs, kw = 0, [p["shift"], 0.0], {}
    else:
        typ, coeffs, kw = LOADS[p["load"]], [0.0], dict(gen_kwargs(p["load"], p["level"]))
        # the images were rendered with the load parameter of the same calibration (Python re-implementation of
        # the generator's forward field) - check that both agree
        man = _manifest()
        key = "%s_l%g" % (p["load"], p["level"])
        if key in man.get("loads", {}):
            for k, v in man["loads"][key].items():
                if abs(v - kw[k]) > 1e-6 * abs(kw[k]):
                    raise RuntimeError("load parameter mismatch %s: %g (images) vs %g (driver)" % (key, v, kw[k]))
    ref = camera_sensor(ref_clean, p["noise"], seed("ref_" + pid))
    dfm = camera_sensor(def_clean, p["noise"], seed("def_" + pid))
    return pid, dataObject(ref.astype(np.float32)), dataObject(dfm.astype(np.float32)), (typ, coeffs, kw), 0


_man_cache = {}


def _manifest():
    if "m" not in _man_cache:
        path = os.path.join(CAM_DIR, "manifest.json")
        _man_cache["m"] = json.load(open(path)) if os.path.exists(path) else {}
    return _man_cache["m"]


def make_pair(block, p):
    if GENERATOR == "camera":
        return make_pair_camera(block, p)
    pid = pair_id(block, p)
    ref = reference_image(block, p["texture"], p["rep"])
    if block == 1:
        typ, coeffs, kw = 0, [p["shift"], 0.0], {}
    else:
        typ, coeffs, kw = LOADS[p["load"]], [0.0], dict(gen_kwargs(p["load"], p["level"]))
    deformed = dataObject()
    with warnings.catch_warnings(record=True) as w:
        warnings.simplefilter("always")
        filter("DICGenImages", dataObject(ref), deformed, typ, dataObject(np.array(coeffs, dtype=np.float32)),
               noiseSigma=p["noise"], noiseSeed=seed("def_" + pid), **kw)
    nwarn = len(w)
    ref_noisy = ref.astype(np.float64)
    if p["noise"] > 0:
        ref_noisy = ref_noisy + np.random.default_rng(seed("ref_" + pid)).normal(0.0, p["noise"], ref.shape)
    return pid, dataObject(ref_noisy.astype(np.float32)), deformed, (typ, coeffs, kw), nwarn


def stats(e, status=None):
    ok = np.isfinite(e).all(axis=1)
    r = dict(n_pts=len(e), frac_nan=1.0 - ok.mean())
    e = e[ok]
    if len(e) == 0:
        return r
    a = np.hypot(e[:, 0], e[:, 1])
    r.update(bias_x=e[:, 0].mean(), bias_y=e[:, 1].mean(), sd_x=e[:, 0].std(ddof=1) if len(e) > 1 else 0.0,
             sd_y=e[:, 1].std(ddof=1) if len(e) > 1 else 0.0, rmse=np.sqrt(np.mean(a ** 2)), med_abs=np.median(a),
             p95_abs=np.percentile(a, 95), max_abs=a.max(), frac_gt_0p1=np.mean(a > 0.1), frac_gt_0p5=np.mean(a > 0.5))
    return r


def run_config(ref, deformed, gen, c):
    """Runs one DIC configuration; returns (measured displacement at the cell centres, centres, extra dict)."""
    typ, coeffs, kw = gen
    n, centres = grid(c["size"])
    opts = dict(maxIter=MAXITER, threshold=THRESHOLD, initialGuessType=4, interpolAlgo=INTERP[c["interp"]],
                optimizer=0 if c["optimizer"] == "LM" else 1, criterion=0 if c["criterion"] == "ZNSSD" else 1)
    coeff, cc, status = dataObject(), dataObject(), dataObject()
    sizes = np.full((len(centres), 2), c["size"], dtype=np.float64)
    cells = dataObject(np.ascontiguousarray(np.c_[centres, sizes]))
    extra = {}
    if c["approach"].startswith("SS"):
        t0 = time.perf_counter()
        filter("DICDisplacement", ref, deformed, cells, coeff, cc, status=status,
               shapeOrder=int(c["approach"][2]), **opts)
        extra["time_s"] = time.perf_counter() - t0
        u = np.array(coeff, dtype=np.float64)[:, :2]
        st = np.array(status).ravel()
        extra["conv_frac"] = np.mean(st > 0)
        extra["iter_mean"] = np.mean(np.abs(st))
        return u, centres, extra
    t0 = time.perf_counter()
    filter("DICDisplacementFF", ref, deformed, cells, coeff, cc, status=status, cellType=0, **opts)
    extra["time_s"] = time.perf_counter() - t0
    res = np.array(coeff, dtype=np.float64)           # one row per node: x, y, u, v
    st = int(np.array(status).ravel()[0])
    extra["conv_frac"] = 1.0 if st > 0 else 0.0
    extra["iter_mean"] = abs(st)
    uc, centres_ff = ff_cell_centres(res, n)
    extra["nodes"] = res
    return uc, centres_ff, extra


def ff_cell_centres(res, n):
    """FF result (one row per node: x, y, u, v) -> Q4 value and position at the element centres (mean of the four
    nodes), ordered like grid(): row-major, y outer."""
    xs, ys = np.unique(np.round(res[:, 0], 3)), np.unique(np.round(res[:, 1], 3))
    if len(xs) != n + 1 or len(ys) != n + 1 or len(res) != (n + 1) ** 2:
        raise RuntimeError("unexpected FF node layout (%d nodes, %d x %d)" % (len(res), len(xs), len(ys)))
    U = np.full((n + 1, n + 1, 2), np.nan)
    U[np.searchsorted(ys, np.round(res[:, 1], 3)), np.searchsorted(xs, np.round(res[:, 0], 3))] = res[:, 2:4]
    uc = 0.25 * (U[:-1, :-1] + U[:-1, 1:] + U[1:, :-1] + U[1:, 1:])      # Q4 at the element centre
    cx, cy = 0.5 * (xs[:-1] + xs[1:]), 0.5 * (ys[:-1] + ys[1:])
    CX, CY = np.meshgrid(cx, cy)
    return uc.reshape(-1, 2), np.c_[CX.ravel(), CY.ravel()]


# ------------------------------------------------------------------------------------------------ driver
def git_version():
    try:
        h = subprocess.check_output(["git", "-C", PLUGIN_REPO, "rev-parse", "--short", "HEAD"], text=True).strip()
        dirty = subprocess.check_output(["git", "-C", PLUGIN_REPO, "status", "--porcelain", "DIC"], text=True).strip()
        return h + ("-dirty" if dirty else "")
    except Exception as ex:
        return "unknown (%s)" % ex


def fmt(v):
    if v is None:
        return ""
    if isinstance(v, float):
        return "%.6g" % v
    return str(v)


def main(block=BLOCK, pilot=PILOT):
    out_dir = os.path.join(ROOT, ("results_cam" if GENERATOR == "camera" else "results") + VERSION)
    raw_dir = os.path.join(out_dir, "raw", "block%d" % block)
    os.makedirs(raw_dir, exist_ok=True)
    csv_path = os.path.join(out_dir, "block%d.csv" % block)
    done = set()
    if os.path.exists(csv_path):
        with open(csv_path, newline="") as f:
            done = {r["run_id"] for r in csv.DictReader(f)}
    with open(os.path.join(out_dir, "sessions.jsonl"), "a") as f:
        f.write(json.dumps(dict(start=datetime.datetime.now().isoformat(), block=block, pilot=pilot,
                                plugin=git_version(), numpy=np.__version__, generator=GENERATOR,
                                omp=os.environ.get("OMP_NUM_THREADS", "default"), N=N, ROI=ROI, version=VERSION,
                                maxIter=MAXITER, threshold=THRESHOLD)) + "\n")

    todo = design(block, pilot)
    total = sum(len(cs) for _, cs in todo)
    remaining = sum(1 for p, cs in todo for c in cs if run_id(pair_id(block, p), c) not in done)
    print("Phase C block %d%s: %d runs in %d image pairs, %d to do" % (block, " (pilot)" if pilot else "", total,
                                                                         len(todo), remaining))
    new_file = not os.path.exists(csv_path)
    fcsv = open(csv_path, "a", newline="")
    writer = csv.DictWriter(fcsv, fieldnames=RESULT_FIELDS)
    if new_file:
        writer.writeheader()
    t_start, n_done = time.perf_counter(), 0
    try:
        for p, configs in todo:
            pid = pair_id(block, p)
            missing = [c for c in configs if run_id(pid, c) not in done]
            if not missing:
                continue
            pid, ref, deformed, gen, nwarn = make_pair(block, p)
            npz_path = os.path.join(raw_dir, pid + ".npz")
            raw = dict(np.load(npz_path)) if os.path.exists(npz_path) else {}
            truths = {}
            for c in missing:
                rid = run_id(pid, c)
                row = dict(run_id=rid, pair_id=pid, block=block, gen_warnings=nwarn, **p, **c)
                try:
                    u, centres, extra = run_config(ref, deformed, gen, c)
                    tag = ("ptsFF__t%d" if c["approach"] == "FF" else "pts__t%d") % c["size"]
                    if tag not in truths:
                        truths[tag] = truth(centres, *gen)
                    row.update(stats(u - truths[tag]))
                    row.update({k: v for k, v in extra.items() if k != "nodes"})
                    raw["u__" + rid] = u.astype(np.float32)
                    raw[tag] = centres.astype(np.float32)
                    raw[tag.replace("pts", "truth")] = truths[tag].astype(np.float32)
                    if "nodes" in extra:
                        nodes = extra["nodes"]
                        en = nodes[:, 2:4] - truth(nodes[:, :2], *gen)
                        an = np.hypot(en[:, 0], en[:, 1])
                        an = an[np.isfinite(an)]
                        row.update(node_med_abs=np.median(an), node_p95_abs=np.percentile(an, 95))
                        raw["nodes__" + rid] = nodes.astype(np.float32)
                except Exception as ex:
                    row["error"] = str(ex).replace("\n", " ")[:300]
                writer.writerow({k: fmt(row.get(k)) for k in RESULT_FIELDS})
                n_done += 1
            fcsv.flush()
            np.savez_compressed(npz_path, **raw)
            el = time.perf_counter() - t_start
            print("  %-34s %4d/%d runs  %.0f s elapsed, ETA %.1f h%s" % (pid, n_done, remaining, el,
                  el / n_done * (remaining - n_done) / 3600.0, ("  (%d generator warnings)" % nwarn) if nwarn else ""))
    finally:
        fcsv.close()
    el = time.perf_counter() - t_start
    if n_done:
        print("done: %d runs in %.1f min (%.2f s/run)" % (n_done, el / 60.0, el / n_done))
        if pilot:
            full = sum(len(cs) for _, cs in design(block, False))
            print("estimate for the full block %d (%d runs): %.1f h" % (block, full, el / n_done * full / 3600.0))


if __name__ == "__main__":
    main()
