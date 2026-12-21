import re, sys
import numpy as np
from collections import defaultdict
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from steplib import Step, axis_placement, parse_point

def decode(s):
    s = re.sub(r'\\X2\\([0-9A-Fa-f]*)\\X0\\', lambda m: bytes.fromhex(m.group(1)).decode('utf-16-be'), s)
    return re.sub(r'\\X\\([0-9A-Fa-f]{2})', lambda m: chr(int(m.group(1), 16)), s)

s = Step(r'D:\文件\设计\dog\狐狸\双舵机髋部.STEP')
print('rep_pd pairs:')
rep_pd = {}
for i, b in s.ent.items():
    if b.startswith('SHAPE_DEFINITION_REPRESENTATION'):
        refs = s.refs(i)
        print('  ', i, refs, s.ent.get(refs[0], '')[:60])
        for pd in s.refs(refs[0]):
            if s.ent.get(pd, '').startswith('PRODUCT_DEFINITION '):
                rep_pd[refs[1]] = pd
print('rep_pd:', rep_pd)
