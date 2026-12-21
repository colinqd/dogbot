p = r'D:\MyProg\DOGBOT\analysis\slot_guide.py'
t = open(p, encoding='utf-8').read()
t = t.replace("""CENTER = to_local(28.2, -94.8)""",
"""A_W = np.array([19.43, -88.22]); B_W = np.array([37.02, -101.44])
CENTER = to_local((A_W[0] + B_W[0]) / 2, (A_W[1] + B_W[1]) / 2)""")
t = t.replace("""SLOT_W = 8.0
SLOT_L = 24.0""", """SLOT_W = 9.0
SLOT_L = float(np.linalg.norm(B_W - A_W))""")
t = t.replace("'   槽方向与 F–G 连线一致（%.2f°）' % ang,", "'   槽方向与 F–G 连线一致（%.2f°）' % ang,")
t = t.replace("② 画一个【直槽口】：中心 (%.2f, %.2f)，长 24，宽 8' % (CENTER[0], CENTER[1])",
              "② 画一个【直槽口】：中心 (%.2f, %.2f)，长 %.1f，宽 9 (R4.5)' % (CENTER[0], CENTER[1], SLOT_L)")
t = t.replace("dr.text((float((p1[0] + p2[0]) / 2 - 22), float((p1[1] + p2[1]) / 2 - 26)), '24'",
              "dr.text((float((p1[0] + p2[0]) / 2 - 26), float((p1[1] + p2[1]) / 2 - 26)), '%.1f' % SLOT_L")
t = t.replace("'宽 8 (R4)'", "'宽 9 (R4.5)'")
t = t.replace("'④ 保存 → 体积 14,048 → 约 10,700 mm³（13.3 g）'",
              "'④ 保存 → 体积 14,048 → 约 %.0f mm³（%.1f g）' % (14048 - math.pi * (4.5**2) * 12 - 9 * SLOT_L * 12, (14048 - math.pi * 20.25 * 12 - 9 * SLOT_L * 12) / 1000 * 1.24)")
open(p, 'w', encoding='utf-8').write(t)
print('ok')
