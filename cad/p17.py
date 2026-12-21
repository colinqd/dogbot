p = r'D:\MyProg\DOGBOT\cad\gen_shin6.py'
t = open(p, encoding='utf-8').read()
old_start = t.find("best = None")
old_end = t.find("if best is None:")
new = '''best = None
nn = np.array([-u[1], u[0]])
for r in (4.5, 4.0, 3.5):
    for off in np.arange(-9, 9.1, 0.5):
        for span in (30.0, 26.0, 22.0):
            for c0 in np.arange(0.15, 0.85, 0.02):
                mid = F + u * (Lfg * c0) + nn * off
                a = mid - u * (span / 2); b = mid + u * (span / 2)
                if (clearance(a) < r + 2.0 or clearance(b) < r + 2.0 or clearance(mid) < r + 2.0):
                    continue
                if min(np.linalg.norm(a - F), np.linalg.norm(a - G),
                       np.linalg.norm(b - F), np.linalg.norm(b - G)) < r + 7:
                    continue
                best = (r, a, b)
                break
            if best:
                break
        if best:
            break
    if best:
        break
'''
t = t[:old_start] + new + t[old_end:]
open(p, 'w', encoding='utf-8').write(t)
print('ok')
