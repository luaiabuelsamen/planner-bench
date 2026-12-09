"""Run codes in words, for the reader-facing pages (README.md, docs/results/, docs/figs/README.md).

docs/record/runs.md names every planning run, track run, gate rule and diagnostic by a code (R9, T8, G4, D3, ...);
docs/record/glossary.md links each code to its entry. The results files keep the codes as they were stored; the
pages a reader starts from say what each one is instead, through plain().
"""
from __future__ import annotations

import re

RULES = {"G1": "the stated-tolerance rule", "G2": "the position rule", "G3": "the rest-to-rest rule", "G4": "the current rule"}
RUNS = {"R9": "the full run of 2026-11-24", "R10": "the five-repeat run of 2026-11-25", "R11": "the UR5e run of 2026-11-26",
        "R11s": "the UR5e acceleration sensitivity run", "R12": "the planning run of 2026-12-02", "R13": "the planning run of 2026-12-06"}
TRACKS = {"T1": "the torque track's first run", "T2": "the Cartesian track's run", "T3": "the controller track's run",
          "T4": "the cycle track's first run", "T4b": "the cycle track's re-run on an idle board",
          "T5": "the scene-error track's first run", "T6": "the tracks' UR5e re-run", "T7": "the tracks' re-run under the rest-to-rest rule",
          "T8": "the tracks' re-run under the current rule"}
OTHER = {"D3": "the cuRobo interpolation diagnostic", "D4": "the OMPL overhead diagnostic",
         "S2": "the foam sphere-model check", "S3": "the base-sphere check"}
POSSESSIVE = {**{k: v for k, v in RUNS.items()}, **TRACKS}

_SPECIFIC = [   # phrases first, so the words read as prose; then single codes
    (r"\bG2 kept tenth\b", "the position-rule re-planning's kept tenth"),
    (r"\b(R1[0-3]|R9)(?:'s)? kept tenth\b", lambda m: _possessive(m.group(1)) + " kept tenth"),
    (r"\bG([34]) re-judge\b", lambda m: ("the rest-to-rest" if m.group(1) == "3" else "the current-rule") + " re-judge"),
    (r"\bthe gate's current rule \(G4\)", "the gate's current rule"),
    (r"\bcurrent gate rule \(G4\)", "current gate rule"),
    (r"\bcurrent rule \(G4[,;] ", "current rule ("),
    (r"\bcurrent rule, G4\b", "current rule"),
    (r"\brule G([1-4])\b", lambda m: RULES["G" + m.group(1)]),
    (r"\bG3 records,? (?:which )?G4 judges identically", "records judged under the rest-to-rest rule, which the current rule judges identically"),
    (r"\bG3 records\b", "records judged under the rest-to-rest rule"),
    (r"\(T1 to T5\)", "(the first run of each track)"),
    (r"\b(T[0-9]b?) and its amendment ([0-9]+)", lambda m: TRACKS[m.group(1)] + " and its registered amendment"),
    (r"\b(T[0-9]b?) amendment ([0-9]+)", lambda m: "a registered amendment to " + TRACKS[m.group(1)]),
    (r"\brun (T[0-9]b?)\b", lambda m: TRACKS[m.group(1)]),
    (r"\brun (D[34])\b", lambda m: OTHER[m.group(1)]),
    (r"\b(R1[0-3]s?|R9|T[0-9]b?)'s\b", lambda m: _possessive(m.group(1))),
    (r"\bG([1-4])'s\b", lambda m: RULES["G" + m.group(1)] + "'s"),
    (r"\b(D[34]|S[23])'s\b", lambda m: OTHER[m.group(1)] + "'s"),
]
_SINGLE = r"\b(R1[0-3]s?|R9|T[0-9]b?|G[1-4]|D[34]|S[23])\b"
_RX = [(re.compile(p), r) for p, r in _SPECIFIC]
_RX1 = re.compile(_SINGLE)


def _possessive(code):
    return POSSESSIVE[code] + "'s"


def word(code):
    return {**RULES, **RUNS, **TRACKS, **OTHER}[code]


_START = re.compile(r"(?:^|[.!?]\s+|\n\s*(?:[-*]\s+)?)$")


def _at_start(m, s):
    """s with a capital first letter where the matched code began a sentence, line or bold run."""
    return s[:1].upper() + s[1:] if _START.search(m.string[max(0, m.start() - 8):m.start()]) or m.start() == 0 else s


def plain(text: str) -> str:
    """The text with every run, track, rule and diagnostic code replaced by what it is."""
    for rx, r in _RX:
        text = rx.sub(lambda m, r=r: _at_start(m, r(m) if callable(r) else m.expand(r)), text)
    return _RX1.sub(lambda m: _at_start(m, word(m.group(1))), text)
