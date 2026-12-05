"""Report exact collected legacy/V2 tests; never infer equivalence from counts."""
import ast
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def results(path):
    root=ET.parse(path).getroot()
    counts={k:0 for k in ('passed','failed','error','skipped')}
    for case in root.iter('testcase'):
        outcome=next((k for k in ('failure','error','skipped') if case.find(k) is not None),'passed')
        counts['failed' if outcome=='failure' else outcome]+=1
    return counts


def main():
    old,legacy,modern=map(Path,sys.argv[1:])
    modules={}
    for path in sorted((old/'tests').glob('test_*.py')):
        tree=ast.parse(path.read_text())
        modules[path.name]=sum(isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) and n.name.startswith('test_') for n in ast.walk(tree))
    # Exact collected identities, including parametrized cases, retained
    # independently of the replay subset. Not a claim of 1:1 port coverage.
    inventory={}
    for name,file in (('legacy',legacy),('v2',modern)):
        inventory[name]=[{'class':c.get('classname'),'name':c.get('name'),
                          'outcome':next((k for k in ('failure','error','skipped') if c.find(k) is not None),'passed')}
                         for c in ET.parse(file).getroot().iter('testcase')]
    legacy.with_name('legacy-test-inventory.json').write_text(json.dumps(inventory,indent=2)+'\n')
    print('LEGACY_INVENTORY',json.dumps(modules,sort_keys=True))
    print('SUITE_COMPARISON',json.dumps(dict(legacy=results(legacy),modern=results(modern),legacy_modules=len(modules),legacy_definitions=sum(modules.values()))))


if __name__=='__main__':main()
