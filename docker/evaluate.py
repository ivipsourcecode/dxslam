"""Association list, ATE and pass criterion (docker/criterion.txt) for the TUM RGB-D runs.

evaluate.py associate <sequence folder> <output file>
evaluate.py table <data folder>
"""
import pathlib
import sys

import numpy as np

# paper Table II: ORB-SLAM2, DXSLAM, accepted DXSLAM median [m]
PAPER = {
    "walking_xyz": (0.7521, 0.3088, 2 * 0.3088),
    "walking_static": (0.3900, 0.0167, 0.0267),
    "walking_halfsphere": (0.4863, 0.0759, 2 * 0.0759),
    "sitting_static": (0.0087, 0.0068, 0.0168),
    "sitting_halfsphere": (0.0208, 0.0153, 0.0253),
}
MAX_DT = 0.02
MIN_COVERAGE = 0.9


def rows(path):
    lines = pathlib.Path(path).read_text().splitlines()
    return [x.split() for x in lines if x.strip() and not x.startswith("#")]


def match(first, second):
    """One-to-one matches, closest pairs first (the rule of TUM's associate.py)."""
    second = np.asarray(second)
    pairs = []
    for i, t in enumerate(first):
        for j in np.flatnonzero(np.abs(second - t) < MAX_DT):
            pairs.append((abs(second[j] - t), i, j))
    used_i, used_j, out = set(), set(), []
    for _, i, j in sorted(pairs):
        if i not in used_i and j not in used_j:
            used_i.add(i)
            used_j.add(j)
            out.append((i, j))
    return sorted(out)


def associate(folder, output):
    rgb = rows(pathlib.Path(folder) / "rgb.txt")
    depth = rows(pathlib.Path(folder) / "depth.txt")
    pairs = match([float(r[0]) for r in rgb], [float(d[0]) for d in depth])
    text = "".join(" ".join(rgb[i] + depth[j]) + "\n" for i, j in pairs)
    pathlib.Path(output).write_text(text)
    print("[demo] {}: {} rgb, {} depth, {} pairs".format(folder, len(rgb), len(depth), len(pairs)))


def ate(estimate_file, truth):
    """RMSE of positions after a rigid alignment without scale."""
    est = np.array([[float(v) for v in r] for r in rows(estimate_file)])
    if len(est) < 3:
        return float("nan"), len(est)
    pairs = match(est[:, 0], truth[:, 0])
    p = est[[i for i, _ in pairs], 1:4]
    q = truth[[j for _, j in pairs], 1:4]
    pc, qc = p - p.mean(0), q - q.mean(0)
    u, _, vt = np.linalg.svd(pc.T.dot(qc))
    d = np.diag([1, 1, np.sign(np.linalg.det(vt.T.dot(u.T)))])
    rot = vt.T.dot(d).dot(u.T)
    return float(np.sqrt(((pc.dot(rot.T) - qc) ** 2).sum(1).mean())), len(est)


def table(data):
    data = pathlib.Path(data)
    median = {}
    for system in sorted(p.name for p in (data / "runs").iterdir() if p.is_dir()):
        for seq in PAPER:
            folders = sorted((data / "runs" / system / seq).glob("[0-9]*"))
            if not folders:
                continue
            frames = len(rows(data / "runs" / (seq + ".assoc")))
            truth = np.array([[float(v) for v in r] for r in rows(data / "tum" / seq / "groundtruth.txt")])
            strict, loose, share = [], [], []
            for folder in folders:
                code = (folder / "exit").read_text().strip() if (folder / "exit").exists() else "?"
                full, kf, n, nkf = float("nan"), float("nan"), 0, 0
                if (folder / "CameraTrajectory.txt").exists():
                    full, n = ate(folder / "CameraTrajectory.txt", truth)
                if (folder / "KeyFrameTrajectory.txt").exists():
                    kf, nkf = ate(folder / "KeyFrameTrajectory.txt", truth)
                valid = code == "0" and n >= MIN_COVERAGE * frames
                strict.append(full if valid else float("inf"))
                loose.append(full if np.isfinite(full) else float("inf"))
                share.append(100.0 * n / frames)
                print("{:12s} {:19s} run {:>2s} exit {} tracked {:4d}/{:4d} ({:5.1f} %) ATE {:.4f} m, {:3d} KF, KF ATE {:.4f} m{}".format(
                    system, seq, folder.name, code, n, frames, 100.0 * n / frames, full, nkf, kf,
                    "" if valid else "  INVALID"))
            median[system, seq] = float(np.median(strict))
            print("{:12s} {:19s} MEDIAN {:.4f} m, range {:.4f}-{:.4f}, valid {}/{}".format(
                system, seq, median[system, seq], min(strict), max(strict),
                int(np.isfinite(strict).sum()), len(strict)))
            print("{:12s} {:19s} for information, without the 90 % rule: median {:.4f} m over {:.0f}-{:.0f} % of the frames".format(
                system, seq, float(np.median(loose)), min(share), max(share)))
    cells = order = 0
    print("\n{:19s} {:>9s} {:>9s} | {:>9s} {:>9s} {:>9s}".format(
        "median ATE [m]", "ORB ours", "paper", "DX ours", "paper", "limit"))
    for seq, (orb_paper, dx_paper, limit) in PAPER.items():
        dx = median.get(("dxslam", seq), float("nan"))
        orb = median.get(("orbslam2", seq), float("nan"))
        cells += dx <= limit
        order += seq.startswith("walking") and dx < orb
        print("{:19s} {:9.4f} {:9.4f} | {:9.4f} {:9.4f} {:9.4f} {}".format(
            seq, orb, orb_paper, dx, dx_paper, limit, "ok" if dx <= limit else "NOT REPRODUCED"))
    print("[demo] criterion 1, at least 4/5 cells: {}".format("PASS" if cells >= 4 else "FAIL"))
    print("[demo] criterion 2, ordering in 3/3 walking sequences: {}".format("PASS" if order == 3 else "FAIL"))
    passed = cells >= 4 and order == 3
    print("[demo] cells reproduced {}/5, DXSLAM below ORB-SLAM2 in {}/3 walking sequences".format(cells, order))
    print("[demo] RESULT: {}".format("PASS" if passed else "FAIL"))


if __name__ == "__main__":
    if sys.argv[1] == "associate":
        associate(sys.argv[2], sys.argv[3])
    else:
        table(sys.argv[2])
