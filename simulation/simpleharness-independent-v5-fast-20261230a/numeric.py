import math,numpy as np
def verify(t,skill):
    # Only the pinned originals and catalog functions can reach this point.
    ns={'math':math,'np':np}
    exec(compile(skill.helpers,'<pure geometry>','exec'),ns)
    pairs=[([1,0],[0,1]),([0,1],[-1,0])]
    shaft=([0,0,0],[0,0,2],[1,0,1])
    tests={'nut_axial_position':[(shaft,1)],'axial_residual':[(shaft,[1,0,0])],
        'signed_axial_turn':[(([0,0,1],[1,0,0],[0,1,0]),90),(([0,0,-1],[1,0,0],[0,1,0]),-90)],
        'axial_progress':[(shaft+([0,0,1],[0,0,3],[1,0,2.0015]),.0015)],
        'heading_increment_deg':[(pairs[0],90),(([1,0],[0,-1]),-90)],
        'shared_turn':[(pairs[0]+pairs[1],(90,0)),(pairs[0]+([1,0],[0,-1]),(0,180))],
        'stack_offset':[(([0,0],[2,3],[0,1]),(3,-2))],
        'footprint_margin':[(([[0,0],[0,1]],[0,0],[0,1],[3,2]),2),(([[3,1]],[0,0],[1,0],[2,2]),-1)]}
    for name,*_ in skill.functions:
        for args,expected in tests[name]:
            np.testing.assert_allclose(ns[name](*args),expected,atol=1e-9)
        for which in [0,1]:
            args=[np.array(x,dtype=float) for x in tests[name][0][0]]
            args[which].flat[0]=float('nan')
            try:ns[name](*args)
            except ValueError:pass
            else:raise ValueError('accepted nonfinite input '+name)
