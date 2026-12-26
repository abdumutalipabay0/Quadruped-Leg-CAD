"""Rebuild STEP, STL, drawings, renders and report.json: python build.py"""
import os
from common.build import build
from design import META, design

if __name__ == "__main__":
    r = build(META, design, os.path.dirname(os.path.abspath(__file__)))
    print(f"{len(r['parts'])} unique printed parts, {r['poses_checked']} poses, {len(r['problems'])} problems")
    for p in r["problems"]:
        print("   ", p)
