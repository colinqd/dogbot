import sys, re, math
import numpy as np
sys.path.insert(0, r'D:\MyProg\DOGBOT\analysis')
from steplib import *

s = Step(r'D:\文件\设计\dog\狐狸\双舵机髋部.STEP')
print('entities:', len(s.ent))

pds = [i for i, b in s.ent.items() if b.startswith('PRODUCT_DEFINITION ')]
print('\nPRODUCT_DEFINITIONs:', len(pds))
for pd in sorted(pds):
    print(' ', pd, product_name(s, pd), '-> reps', representation_of_pd(s, pd))

print('\nNAUO:')
for i, b in s.ent.items():
    if b.startswith('NEXT_ASSEMBLY_USAGE_OCCURRENCE'):
        refs = s.refs(i)
        print(' ', i, refs, product_name(s, refs[0]), '->', product_name(s, refs[1]))

print('\nITEM_DEFINED_TRANSFORMATION:')
for i, b in s.ent.items():
    if b.startswith('ITEM_DEFINED_TRANSFORMATION'):
        refs = s.refs(i)
        M = transform_of_relationship(s, i)
        print(' ', i, refs)
        print(np.round(M, 3))

print('\nREPRESENTATION_RELATIONSHIP with transformation:')
for i, b in s.ent.items():
    if b.startswith('(REPRESENTATION_RELATIONSHIP') or b.startswith('REPRESENTATION_RELATIONSHIP_WITH'):
        pass
for i, b in s.ent.items():
    if 'REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION' in b or (b.startswith('(') and 'REPRESENTATION_RELATIONSHIP' in b):
        refs = s.refs(i)
        print(' ', i, refs, '|', b[:200].replace('\n', ' '))
