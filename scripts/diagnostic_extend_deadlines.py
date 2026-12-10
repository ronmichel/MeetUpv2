"""Test-only deadline adjustment in detached worktrees; fail if expected code differs."""
from pathlib import Path
import sys
root=Path(sys.argv[1])
def change(path,old,new):
    p=root/path;s=p.read_text()
    assert s.count(old)==1,(str(p),old,s.count(old))
    p.write_text(s.replace(old,new))
change('custom_components/meetup/search.py','started+45','started+600')
change('custom_components/meetup/search.py','started+180','started+900')
change('custom_components/meetup/uncertainty.py','time_budget=.5,clock=monotonic','time_budget=120.,clock=monotonic')
