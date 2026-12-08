#!/usr/bin/env python3
"""Floor check for an exercises notebook (format of 01_imu_measurement_model_exercises.ipynb).

    python3 docs/exercises/check_exercises.py <notebook.ipynb> [...]

Exit 1 if any notebook fails. A floor, not a standard: passing does not make the homework good.
Checks: executed with no error output; >= 25 questions; every question has a folded solution; [code]/[compute]/[what if]
questions an attempt cell; all but pure [explain]/[derive]/[prove]/[by hand] a "# Solution to Qn" code cell that printed something; >= 5 [code] questions whose attempt cell
is starter code (def/class + TODO); >= 3 [derive]/[prove]; >= 3 [by hand]/[compute]; a mini-project; an intro
with "How to use it" and "Symbols, in words".
"""
import json, re, sys

def check(path):
    nb = json.load(open(path)); cells = nb["cells"]; bad = []
    src = lambda c: "".join(c["source"])
    intro = src(cells[0]) if cells else ""
    for need in ("How to use it", "Symbols, in words"):
        if need not in intro: bad.append(f"intro lacks '{need}'")
    for c in cells:
        if c["cell_type"] == "code" and any(o.get("output_type") == "error" for o in c.get("outputs", [])):
            bad.append("a code cell raised: " + src(c).splitlines()[0][:60])
    qs = [(i, src(c)) for i, c in enumerate(cells) if c["cell_type"] == "markdown" and re.match(r"### Q\d+\.", src(c))]
    if len(qs) < 25: bad.append(f"only {len(qs)} questions (need >= 25)")
    tags = " ".join(s.splitlines()[0] for _, s in qs)
    code_starter = 0
    for k, (i, s) in enumerate(qs):
        q = re.match(r"### (Q\d+)", s).group(1)
        end = qs[k + 1][0] if k + 1 < len(qs) else len(cells)
        block = cells[i + 1:end]
        att = [c for c in block if c["cell_type"] == "code" and src(c).lstrip().startswith(f"# Your attempt at {q}")]
        sol_md = [c for c in block if c["cell_type"] == "markdown" and "<summary>Solution</summary>" in src(c)]
        sol = [c for c in block if c["cell_type"] == "code" and src(c).lstrip().startswith(f"# Solution to {q}")]
        head = s.splitlines()[0]
        if not att and re.search(r"\[(code|compute|what if)\]", head): bad.append(f"{q}: no attempt cell")
        if not sol_md: bad.append(f"{q}: no folded solution")
        only_words = set(re.findall(r"\[([a-z ]+)\]", head)) <= {"explain", "derive", "prove", "by hand"}
        if not sol and not only_words: bad.append(f"{q}: no solution code cell")
        elif sol and not sol[0].get("outputs"): bad.append(f"{q}: solution cell printed nothing")
        if "[code]" in s.splitlines()[0] and att and re.search(r"\b(def|class)\b", src(att[0])) and "TODO" in src(att[0]):
            code_starter += 1
    if code_starter < 5: bad.append(f"only {code_starter} [code] questions with starter code (def/class + TODO), need >= 5")
    if len(re.findall(r"\[(derive|prove)\]", tags)) < 3: bad.append("fewer than 3 [derive]/[prove]")
    if len(re.findall(r"\[(by hand|compute)\]", tags)) < 3: bad.append("fewer than 3 [by hand]/[compute]")
    if not re.search(r"(?i)mini-project", " ".join(src(c) for c in cells if c["cell_type"] == "markdown")): bad.append("no mini-project")
    return len(qs), bad

fail = 0
for p in sys.argv[1:]:
    n, bad = check(p)
    print(("FAIL " if bad else "ok   ") + f"{p}: {n} questions" + ("".join(f"\n   - {b}" for b in bad[:12])))
    fail |= bool(bad)
sys.exit(fail)
