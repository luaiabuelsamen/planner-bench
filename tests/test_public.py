"""What a public repository must not carry, and what its documents must keep true."""
import re
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
BINARY = {".png", ".pdf", ".svg", ".npz", ".stl", ".pkl", ".ico"}


def tracked():
    r = subprocess.run(["git", "ls-files"], cwd=ROOT, capture_output=True, text=True)
    if r.returncode:
        pytest.skip("not a git checkout")
    return [ROOT / f for f in r.stdout.splitlines() if (ROOT / f).is_file()]


def text_files():
    for f in tracked():
        if f.suffix.lower() in BINARY or f == Path(__file__).resolve():
            continue
        try:
            yield f, f.read_text()
        except UnicodeDecodeError:
            continue


def test_no_tracked_file_contains_an_absolute_home_path():
    bad = [str(f.relative_to(ROOT)) for f, s in text_files() if "/home/" in s]
    assert not bad, f"absolute paths under /home in: {bad} (results: python scripts/run/relative_paths.py)"


# where the author's name is authorship, not working-log wording: the copyright line, the citation and the package metadata
AUTHORSHIP = {"LICENSE", "CITATION.cff", "pyproject.toml"}


def test_no_tracked_file_carries_working_log_wording():
    words = ["Luai", "another session", "the request said", "the brief", "policy check"]
    bad = {}
    for f, s in text_files():
        hit = [w for w in words if re.search(r"\b" + re.escape(w) + r"\b", s, re.I if w != "Luai" else 0)
               and not (w == "Luai" and str(f.relative_to(ROOT)) in AUTHORSHIP)]
        if hit:
            bad[str(f.relative_to(ROOT))] = hit
    assert not bad, bad


def test_every_relative_link_in_the_readme_and_docs_resolves():
    bad = []
    for f in [ROOT / "README.md", ROOT / "CHANGELOG.md", *sorted((ROOT / "docs").rglob("*.md"))]:
        s = re.sub(r"```.*?```", "", f.read_text(), flags=re.S)
        for target in re.findall(r"\]\(([^)\s]+)\)", s):
            if re.match(r"[a-z]+://|mailto:|#", target):
                continue
            p = (f.parent / target.split("#")[0]).resolve()
            if not p.exists():
                bad.append(f"{f.relative_to(ROOT)}: {target}")
    assert not bad, bad


def test_the_readme_example_uses_the_seed_count_of_the_results():
    import json
    seeds = set()
    for f in sorted((ROOT / "results").glob("*.json")):
        d = json.loads(f.read_text())
        if isinstance(d, dict) and d.get("tier") == "full":
            seeds |= {p.get("seeds") for k, p in d["planners"].items() if p.get("seeded")}
    if not seeds:
        pytest.skip("no full-set results")
    m = re.search(r"planner-bench bench [^\n]*--sets full[^\n]*", (ROOT / "README.md").read_text())
    assert m, "the README shows the command that produced the figures"
    assert f"--seeds {max(seeds)}" in m.group(0), (m.group(0), seeds)


def test_counts_in_the_readme_and_roadmap_follow_the_planners_file():
    from planner_bench import entries
    c = entries.counts()
    want = f"{c['planner_entries']} planner entries"
    for doc in ("README.md", "docs/ROADMAP.md"):
        s = (ROOT / doc).read_text()
        for n, what in re.findall(r"(\d+) (planner entries|planners|baselines)\b", s):
            ok = {"planner entries": c["planner_entries"], "planners": c["planners"], "baselines": c["baselines"]}[what]
            assert int(n) == ok, f"{doc}: '{n} {what}', the planners file has {ok}"
    assert want in (ROOT / "README.md").read_text()


def test_limitations_are_written_for_a_reader_and_the_working_log_is_gone():
    """docs/results/limitations.md is the reader's list of limitations and open decisions: impersonal, no working-log words."""
    s = (ROOT / "docs" / "results" / "limitations.md").read_text()
    for w in (r"\bI\b", r"\bI'", r"\bmy\b", r"\bjobs?\b", r"\bowner\b", r"\bsessions?\b", r"\bwe\b"):
        assert not re.search(w, s), w
    assert "## Open decisions" in s
    assert not (ROOT / "docs" / "dev" / "STATUS.md").exists()


def test_the_package_licence_names_the_third_party_files():
    # Until 2026-11-26 this test required the licence field to name the NVIDIA-licensed (non-commercial) UR5e sphere
    # files. They were removed (docs/record/decisions.md, decision 1); the field must now point to NOTICE and the provenance
    # table, and name no NVIDIA licence.
    s = (ROOT / "pyproject.toml").read_text()
    lic = re.search(r'^license = \{text = "([^"]*)"\}', s, re.M)
    assert lic and "NOTICE" in lic.group(1) and "LICENSES.md" in lic.group(1) and "NVIDIA" not in lic.group(1)


# The NVIDIA licence header of cuRobo v0.7's files, as its configs and sources carry it. Documentation may quote it
# (docs/record/decisions.md and docs/LICENSES.md do, to say why files were removed); no other tracked file may contain it.
NVIDIA_MARKERS = ("NVIDIA CORPORATION", "without an express license agreement from NVIDIA",
                  "NVIDIA CORPORATION, its affiliates and licensors retain all intellectual")
QUOTING_DOCS = {"docs/record/decisions.md", "docs/LICENSES.md", "tests/test_public.py"}


def test_no_tracked_file_carries_the_nvidia_licence_header():
    import subprocess
    files = subprocess.run(["git", "ls-files"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split()
    bad = []
    for f in files:
        if f in QUOTING_DOCS or not (ROOT / f).is_file():
            continue
        try:
            t = (ROOT / f).read_text(errors="ignore")
        except OSError:
            continue
        if any(m in t for m in NVIDIA_MARKERS):
            bad.append(f)
    assert not bad, f"tracked files with NVIDIA's licence header: {bad}"


def test_no_nvidia_licence_file_ships():
    assert not list((ROOT / "licenses").glob("*NVIDIA*")) and not list((ROOT / "licenses").glob("*nvidia*"))


def test_the_citation_version_is_the_package_version():
    v = re.search(r'^version = "([^"]+)"', (ROOT / "pyproject.toml").read_text(), re.M).group(1)
    assert re.search(rf"^version: {re.escape(v)}$", (ROOT / "CITATION.cff").read_text(), re.M)


def test_one_test_workflow():
    names = [re.search(r"^name: (.+)$", f.read_text(), re.M).group(1) for f in sorted((ROOT / ".github" / "workflows").glob("*.yml"))]
    assert len(names) == len(set(names)), names
