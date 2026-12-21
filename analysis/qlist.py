import numpy as np, math
C = np.array([-47.21,-12.82])
for Q in [(-24,-72),(-22,-71),(-23,-73),(-25,-73),(-22,-74),(-26,-74)]:
    Q=np.array(Q,float)
    L=np.linalg.norm(C-Q)
    # approximate clearance = earlier centerline value minus half-width; recompute centerline here is skipped
    print(Q, 'L=%.2f'%L)
